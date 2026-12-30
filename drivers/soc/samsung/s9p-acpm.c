// SPDX-License-Identifier: GPL-2.0
/*
 * Based on SheroAbi's galaxy-s9plus-mainline-linux (src/soc/s9p-acpm.c,
 * commit 7bf3313, GPL-2.0), with Exynos 9810 board scoping and firmware-table
 * validation for starlte. The Galaxy S9 has the same S2MPS18 behind the APM,
 * and the same touch rails (LDO35 tsp_io, LDO43
 * tsp_avdd in its stock device tree), which TWRP's kernel leaves off.
 *
 * ACPM (APM firmware) mailbox access for the Exynos 9810.
 *
 * The S2MPS18 main PMIC hangs off the APM's "speedy" bus, so the AP reaches
 * its registers only by asking the APM firmware: a 4-word command goes into a
 * shared-SRAM ring queue, the mailbox at 0x14100000 raises the APM's
 * interrupt, the answer comes back in the mirror queue. This is the vendor
 * kernel's acpm_ipc.c / acpm_mfd.c (Samsung 4.9) protocol, reduced to what
 * this port needs: channel 2, the MFD channel, functions read/write/update
 * on the PMIC block. The sequence numbers follow the vendor layout. The
 * userspace bring-up tool uses the same channel format but must not access
 * these queues concurrently with this driver.
 *
 * Users of this module: s9p-cpufreq (BUCK2/BUCK3) and s9p-g3d (BUCK6).
 *
 * Channel 0 is the APM's DVFS plugin, reached the same way: stock's
 * exynos_acpm_set_rate() (cal-if/acpm_dvfs.c) sends { domain | seq << 16,
 * rate in kHz, FREQ_REQ, 0 } and waits for the reply. The CPU clusters and
 * the GPU are switched by the AP itself in this port, so the channel only
 * serves the domains that only the APM can switch: "cam", the camera
 * receivers' ISPPRE bus, as a clock the two CSIS receivers look up by name,
 * and "aud", the A-Box's Calliope DSP clock, which the A-Box driver sets for
 * the DSP's gear requests. Both channels share s9p_acpm_lock, so the AP
 * never has more than one ACPM transaction in flight.
 */
#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/samsung/s9p-acpm.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#define MBOX_PHYS		0x14100000
#define SRAM_PHYS		0x02039000
#define SRAM_SIZE		0x30000
/* The first three SRAM pages fault on access; everything this driver
 * needs lies above 0x3000, so the mapping starts there. */
#define SRAM_MAP_OFF		0x3000
#define INITDATA		0x7f00

#define INTGR0			0x08
#define INTCR1			0x20
#define INTSR1			0x28
#define SEQ_SHIFT		16

#define MFD_CHANNEL		2
#define ACPM_TYPE_PMIC		1

#define DVFS_CHANNEL		0
#define DVFS_FREQ_REQ		0	/* stock's acpm_dvfs.h */

#define FUNC_READ		0
#define FUNC_WRITE		1
#define FUNC_UPDATE		2

/* struct acpm_framework, u32 field indices */
#define FW_IPC_CHANNELS		2	/* ipc_channels */
#define FW_IPC_AP_MAX		6	/* ipc_ap_max */

/*
 * struct ipc_channel: id, field, owner, type, then channel_info
 * { rx_rear, rx_front, rx_base, rx_indr_buf, rx_indr_buf_base,
 *   rx_indr_buf_size, tx_rear, tx_front, tx_base, q_len, q_elem_size,
 *   credit, mbox_addr }, ap_poll. Every rear/front/base word is the SRAM
 * offset of the pointer or ring, not the pointer itself.
 *
 * The rx_/tx_ names are the APM's: the AP TRANSMITS into the APM's rx ring
 * (fields 4..6, on this device the ring at 0x82f0) and RECEIVES from the
 * APM's tx ring (fields 10..12, the ring at 0x8290). Measured: the APM
 * consumes commands from 0x82f0 and only from there. An earlier revision
 * had the two swapped -- its commands landed in the reply ring, the ring
 * filled up after four of them, and the APM, spinning on its own copy of
 * the front index, never answered anything again until the next reboot
 * (every BUCK write timed out, so both clusters stayed at their lowest
 * step and the touch rails were never cycled).
 */
#define CH_SIZE			(18 * 4)
#define CH_ID			0
#define CH_TX_REAR		4	/* AP -> APM ring (named rx_ on the APM) */
#define CH_TX_FRONT		5
#define CH_TX_BASE		6
#define CH_RX_REAR		10	/* APM -> AP ring (named tx_ on the APM) */
#define CH_RX_FRONT		11
#define CH_RX_BASE		12
#define CH_Q_LEN		13
#define CH_Q_ELEM_SIZE		14

/* the PMIC sits on a slow speedy bus behind the APM; the userspace tool
 * waits 500 ms per attempt and has never needed more */
#define REPLY_TIMEOUT_MS	600
#define XFER_RETRIES		3

static void __iomem *mbox;
static void __iomem *sram;	/* SRAM_PHYS + SRAM_MAP_OFF */

struct s9p_ch {
	u32 tx_rear, tx_front, tx_base;
	u32 rx_rear, rx_front, rx_base;
	u32 q_len, q_elem_size;
	u8 id;
};

static struct s9p_ch mfd_ch;
static struct s9p_ch dvfs_ch;		/* q_len 0: not found */
static DEFINE_MUTEX(s9p_acpm_lock);
static u32 seq = 1;
static bool acpm_ready;

static inline u32 sram_read(u32 off)
{
	return readl_relaxed(sram + (off - SRAM_MAP_OFF));
}

static inline void sram_write(u32 off, u32 v)
{
	writel_relaxed(v, sram + (off - SRAM_MAP_OFF));
}

static bool s9p_sram_range_valid(u32 off, u32 len)
{
	return off >= SRAM_MAP_OFF && off <= SRAM_SIZE &&
	       len <= SRAM_SIZE - off;
}

static int s9p_find_channel(u8 id, struct s9p_ch *ch)
{
	u32 fw_ipc_channels, ap_max, table;
	u32 ring_size, i;

	if (!s9p_sram_range_valid(INITDATA + FW_IPC_CHANNELS * 4,
				  sizeof(u32)) ||
	    !s9p_sram_range_valid(INITDATA + FW_IPC_AP_MAX * 4,
				  sizeof(u32)))
		return -ERANGE;

	fw_ipc_channels = sram_read(INITDATA + FW_IPC_CHANNELS * 4);
	ap_max = sram_read(INITDATA + FW_IPC_AP_MAX * 4);
	table = fw_ipc_channels;

	if (!ap_max || ap_max > 64 || (table & 3) ||
	    !s9p_sram_range_valid(table, ap_max * CH_SIZE))
		return -ERANGE;

	for (i = 0; i < ap_max; i++) {
		u32 base = table + i * CH_SIZE;

		if ((sram_read(base + CH_ID * 4) & 0xff) != id)
			continue;

		ch->id = id;
		ch->tx_rear = sram_read(base + CH_TX_REAR * 4);
		ch->tx_front = sram_read(base + CH_TX_FRONT * 4);
		ch->tx_base = sram_read(base + CH_TX_BASE * 4);
		ch->rx_rear = sram_read(base + CH_RX_REAR * 4);
		ch->rx_front = sram_read(base + CH_RX_FRONT * 4);
		ch->rx_base = sram_read(base + CH_RX_BASE * 4);
		ch->q_len = sram_read(base + CH_Q_LEN * 4);
		ch->q_elem_size = sram_read(base + CH_Q_ELEM_SIZE * 4);

		if (ch->q_len < 2 || ch->q_len > 256 ||
		    ch->q_elem_size < 16 || (ch->q_elem_size & 3) ||
		    ch->q_elem_size >
			(SRAM_SIZE - SRAM_MAP_OFF) / ch->q_len)
			return -EINVAL;

		ring_size = ch->q_len * ch->q_elem_size;
		if ((ch->tx_rear & 3) || (ch->tx_front & 3) ||
		    (ch->rx_rear & 3) || (ch->rx_front & 3) ||
		    (ch->tx_base & 3) || (ch->rx_base & 3) ||
		    !s9p_sram_range_valid(ch->tx_rear, sizeof(u32)) ||
		    !s9p_sram_range_valid(ch->tx_front, sizeof(u32)) ||
		    !s9p_sram_range_valid(ch->rx_rear, sizeof(u32)) ||
		    !s9p_sram_range_valid(ch->rx_front, sizeof(u32)) ||
		    !s9p_sram_range_valid(ch->tx_base, ring_size) ||
		    !s9p_sram_range_valid(ch->rx_base, ring_size))
			return -ERANGE;

		if (sram_read(ch->tx_rear) >= ch->q_len ||
		    sram_read(ch->tx_front) >= ch->q_len ||
		    sram_read(ch->rx_rear) >= ch->q_len ||
		    sram_read(ch->rx_front) >= ch->q_len)
			return -EINVAL;

		return 0;
	}
	return -ENODEV;
}

/*
 * Consume every entry of the reply ring and acknowledge the mailbox.
 * Transactions are serialized by s9p_acpm_lock. Anything in the ring that
 * is not the reply being waited for is a late reply to a timed-out kernel
 * transaction. This driver assumes exclusive ownership of the channels; the
 * userspace bring-up utility must not access them concurrently. A reply ring
 * that fills up wedges the APM for the rest of the boot, so it is never left
 * non-empty.
 */
static int s9p_consume_rx(const struct s9p_ch *ch, u32 want_seq, u32 *out,
			  bool *found)
{
	u32 front = sram_read(ch->rx_front);
	u32 rear = sram_read(ch->rx_rear);
	u32 i, k;

	if (front >= ch->q_len || rear >= ch->q_len)
		return -EIO;

	for (i = rear; i != front; i = (i + 1) % ch->q_len) {
		u32 w0 = sram_read(ch->rx_base + ch->q_elem_size * i);

		if (out && found && ((w0 >> SEQ_SHIFT) & 0x3f) == want_seq) {
			for (k = 0; k < 4; k++)
				out[k] = sram_read(ch->rx_base +
						   ch->q_elem_size * i + 4 * k);
			*found = true;
		}
	}
	if (rear != front)
		sram_write(ch->rx_rear, front);
	/* Publish the consumed ring entries before acknowledging the APM. */
	wmb();
	writel_relaxed(1 << ch->id, mbox + INTCR1);
	return 0;
}

static int s9p_send(const struct s9p_ch *ch, const u32 *cmd)
{
	u32 rear, front, nxt, i;
	ktime_t t0 = ktime_get();

	front = sram_read(ch->tx_front);
	if (front >= ch->q_len)
		return -EIO;
	nxt = (front + 1) % ch->q_len;
	for (;;) {
		rear = sram_read(ch->tx_rear);
		if (rear >= ch->q_len)
			return -EIO;
		if (nxt != rear)
			break;
		if (ktime_ms_delta(ktime_get(), t0) > 20)
			return -EBUSY;	/* the APM is not draining commands */
		usleep_range(50, 100);
	}
	for (i = 0; i < 4; i++)
		sram_write(ch->tx_base + ch->q_elem_size * front + 4 * i,
			   cmd[i]);
	/* the ring words must be visible before the front index moves and
	 * the APM is told about it */
	wmb();
	sram_write(ch->tx_front, nxt);
	wmb();
	writel_relaxed((1 << ch->id) << 16, mbox + INTGR0);
	return 0;
}

static int s9p_receive(const struct s9p_ch *ch, u32 want_seq, u32 *out,
		       unsigned int timeout_ms)
{
	ktime_t t0 = ktime_get();
	bool found = false;

	while (ktime_ms_delta(ktime_get(), t0) < timeout_ms) {
		u32 rear = sram_read(ch->rx_rear);
		u32 front = sram_read(ch->rx_front);
		bool pending = readl_relaxed(mbox + INTSR1) & (1 << ch->id);
		int ret;

		if (rear >= ch->q_len || front >= ch->q_len)
			return -EIO;

		/* a reply that landed between a previous ring read and the
		 * interrupt acknowledge has no interrupt left: look at the
		 * ring itself as well */
		if (!pending && rear == front) {
			usleep_range(50, 100);
			continue;
		}
		ret = s9p_consume_rx(ch, want_seq, out, &found);
		if (ret)
			return ret;
		if (found)
			return 0;
	}
	return -ETIMEDOUT;
}

/*
 * Every transaction counted, by kind and by caller (the MFD calls) or by
 * domain (the DVFS requests), for the bring-up: read-only, in the "xfers"
 * parameter. Updated under s9p_acpm_lock.
 */
#define XFER_CALLERS	16
#define XFER_DOMAINS	16
static struct {
	const void *caller;
	char kind;
	u32 n, failed;
} xfer_by_caller[XFER_CALLERS];
static u32 xfer_dvfs[XFER_DOMAINS], xfer_dvfs_failed[XFER_DOMAINS];
static u32 xfer_other;

static void s9p_acpm_count(char kind, const void *caller, int ret)
{
	unsigned int i;

	for (i = 0; i < XFER_CALLERS; i++) {
		if (!xfer_by_caller[i].caller) {
			xfer_by_caller[i].caller = caller;
			xfer_by_caller[i].kind = kind;
		}
		if (xfer_by_caller[i].caller == caller &&
		    xfer_by_caller[i].kind == kind) {
			xfer_by_caller[i].n++;
			if (ret)
				xfer_by_caller[i].failed++;
			return;
		}
	}
	xfer_other++;
}

static int xfers_get(char *buf, const struct kernel_param *kp)
{
	unsigned int i;
	int len = 0;

	mutex_lock(&s9p_acpm_lock);
	for (i = 0; i < XFER_CALLERS && xfer_by_caller[i].caller; i++)
		len += sysfs_emit_at(buf, len, "%c %pS %u (%u failed)\n",
				     xfer_by_caller[i].kind,
				     xfer_by_caller[i].caller,
				     xfer_by_caller[i].n,
				     xfer_by_caller[i].failed);
	for (i = 0; i < XFER_DOMAINS; i++)
		if (xfer_dvfs[i])
			len += sysfs_emit_at(buf, len, "D domain %u %u (%u failed)\n",
					     i, xfer_dvfs[i], xfer_dvfs_failed[i]);
	if (xfer_other)
		len += sysfs_emit_at(buf, len, "other callers %u\n", xfer_other);
	mutex_unlock(&s9p_acpm_lock);
	return len;
}

static const struct kernel_param_ops xfers_ops = {
	.get = xfers_get,
};
module_param_cb(xfers, &xfers_ops, NULL, 0444);
MODULE_PARM_DESC(xfers, "the APM transactions so far: R/W/U (PMIC read/write/update) by caller, D (DVFS) by domain");

static int s9p_acpm_mfd_xfer(u8 func, u8 reg, u8 val, u8 mask, u8 *retval,
			     char kind, const void *caller)
{
	u32 cmd[4], reply[4];
	int ret = -ENODEV, retry;

	if (!mbox)
		return -ENODEV;

	mutex_lock(&s9p_acpm_lock);
	cmd[0] = ((ACPM_TYPE_PMIC & 0xf) << 8) | (reg & 0xff);
	cmd[1] = (func & 0xff) | ((val & 0xff) << 8) | ((mask & 0xff) << 16);
	cmd[2] = 0;
	cmd[3] = 0;

	for (retry = 0; retry < XFER_RETRIES; retry++) {
		bool stale = false;

		/* never send into a ring with stale replies queued */
		ret = s9p_consume_rx(&mfd_ch, 0, NULL, &stale);
		if (ret)
			break;

		seq = seq % 63 + 1;
		cmd[0] &= ~(0x3f << SEQ_SHIFT);
		cmd[0] |= (seq & 0x3f) << SEQ_SHIFT;
		ret = s9p_send(&mfd_ch, cmd);
		if (ret) {
			usleep_range(1000, 2000);
			continue;
		}
		ret = s9p_receive(&mfd_ch, seq, reply, REPLY_TIMEOUT_MS);
		if (ret == 0)
			break;
	}
	s9p_acpm_count(kind, caller, ret);
	mutex_unlock(&s9p_acpm_lock);
	if (ret)
		return ret;

	WRITE_ONCE(acpm_ready, true);
	if (retval && func == FUNC_READ)
		*retval = (reply[1] >> 8) & 0xff;
	return (reply[1] >> 24) & 0xff;	/* firmware return code, 0 = ok */
}

int s9p_acpm_pmic_write(u8 reg, u8 val)
{
	return s9p_acpm_mfd_xfer(FUNC_WRITE, reg, val, 0, NULL, 'W',
				 __builtin_return_address(0));
}
EXPORT_SYMBOL_GPL(s9p_acpm_pmic_write);

int s9p_acpm_pmic_update(u8 reg, u8 val, u8 mask)
{
	return s9p_acpm_mfd_xfer(FUNC_UPDATE, reg, val, mask, NULL, 'U',
				 __builtin_return_address(0));
}
EXPORT_SYMBOL_GPL(s9p_acpm_pmic_update);

int s9p_acpm_pmic_read(u8 reg, u8 *val)
{
	return s9p_acpm_mfd_xfer(FUNC_READ, reg, 0, 0, val, 'R',
				 __builtin_return_address(0));
}
EXPORT_SYMBOL_GPL(s9p_acpm_pmic_read);

bool s9p_acpm_is_ready(void)
{
	return READ_ONCE(acpm_ready);
}
EXPORT_SYMBOL_GPL(s9p_acpm_is_ready);

/*
 * One FREQ_REQ on the DVFS channel, tried once: a request that timed out
 * may still have been carried out, and the caller keeps its old rate.
 * Done, for stock's acpm_ipc_send_data(), is the reply with the request's
 * sequence number; stock reads nothing else from it. On this APM the
 * reply's second word repeats the kHz asked for: the first reply, and any
 * that does not, is logged in full.
 */
static int s9p_acpm_dvfs_req(u32 domain, u32 khz)
{
	static bool logged;
	u32 cmd[4], reply[4] = { 0 };
	bool stale = false;
	int ret;

	if (!mbox || !dvfs_ch.q_len)
		return -ENODEV;

	mutex_lock(&s9p_acpm_lock);
	ret = s9p_consume_rx(&dvfs_ch, 0, NULL, &stale);
	if (!ret) {
		seq = seq % 63 + 1;
		cmd[0] = (domain & 0xffff) | ((seq & 0x3f) << SEQ_SHIFT);
		cmd[1] = khz;
		cmd[2] = DVFS_FREQ_REQ;
		cmd[3] = 0;
		ret = s9p_send(&dvfs_ch, cmd);
		if (!ret)
			ret = s9p_receive(&dvfs_ch, seq, reply,
					  REPLY_TIMEOUT_MS);
	}
	if (domain < XFER_DOMAINS) {
		xfer_dvfs[domain]++;
		if (ret)
			xfer_dvfs_failed[domain]++;
	} else {
		xfer_other++;
	}
	mutex_unlock(&s9p_acpm_lock);

	if (!ret && (!logged || reply[1] != khz)) {
		pr_info("s9p-acpm: DVFS domain %u %u kHz: done, reply %08x %08x %08x %08x\n",
			domain, khz, reply[0], reply[1], reply[2], reply[3]);
		logged = true;
	} else {
		pr_debug("s9p-acpm: DVFS domain %u %u kHz: %d, reply %08x %08x\n",
			 domain, khz, ret, reply[0], reply[1]);
	}
	return ret;
}

/*
 * The DVFS domains as clocks. A domain's rate is the "rate" of one of its
 * levels in the APM's fvmap, in kHz times 1000: a level's name rather than
 * a frequency, as in stock's cal_dfs_set_rate(). The levels are read from
 * the phone's own fvmap at boot, and a request is rounded up to one of
 * them, so nothing outside that table is ever sent.
 *
 * The fvmap (stock's cal-if/fvmap.h): 24-byte headers, one per domain in
 * acpm_dvfs_id order; header byte 0 the domain, byte 1 the number of
 * levels, byte 2 the number of members, the u16 at 18 the offset of the
 * members' CMU_TOP register offsets, the u16 at 20 the offset of the
 * levels' { kHz, uV } pairs, highest first.
 */
#define APM_PLUGIN_SIZE		48
#define APM_FVMAP_OFFSET	0x6700
#define FV_HEADER_SIZE		24
#define FV_MAX_LEVELS		16
#define FV_MAX_MEMBERS		16

struct s9p_dvfs_clk {
	struct clk_hw hw;
	u32 domain;
	unsigned int n_levels;
	u32 khz[FV_MAX_LEVELS];		/* lowest first */
	unsigned long rate;		/* 0 until the first request */
};

#define to_dvfs_clk(_hw) container_of(_hw, struct s9p_dvfs_clk, hw)

static unsigned long s9p_dvfs_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	return to_dvfs_clk(hw)->rate;
}

static int s9p_dvfs_determine_rate(struct clk_hw *hw,
				   struct clk_rate_request *req)
{
	struct s9p_dvfs_clk *d = to_dvfs_clk(hw);
	unsigned int i;

	for (i = 0; i < d->n_levels - 1; i++)
		if ((unsigned long)d->khz[i] * 1000 >= req->rate)
			break;
	req->rate = (unsigned long)d->khz[i] * 1000;
	return 0;
}

static int s9p_dvfs_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct s9p_dvfs_clk *d = to_dvfs_clk(hw);
	unsigned int i;
	int ret;

	for (i = 0; i < d->n_levels; i++)
		if ((unsigned long)d->khz[i] * 1000 == rate)
			break;
	if (i == d->n_levels)
		return -EINVAL;
	ret = s9p_acpm_dvfs_req(d->domain, d->khz[i]);
	if (ret) {
		pr_err("s9p-acpm: %s to %u kHz: %d\n", clk_hw_get_name(hw),
		       d->khz[i], ret);
		return ret;
	}
	d->rate = rate;
	return 0;
}

static const struct clk_ops s9p_dvfs_clk_ops = {
	.recalc_rate = s9p_dvfs_recalc_rate,
	.determine_rate = s9p_dvfs_determine_rate,
	.set_rate = s9p_dvfs_set_rate,
};

/* the fvmap's base, from the DVFS plugin's entry in the APM plugin list */
static int s9p_find_fvmap(u32 *fvmap)
{
	/* acpm_framework: plugins, num_plugins */
	u32 plugins = sram_read(INITDATA);
	u32 n = sram_read(INITDATA + 4);
	u32 i, k;

	if (!n)
		return -ENOENT;
	if (n > 16 || (plugins & 3) ||
	    !s9p_sram_range_valid(plugins, n * APM_PLUGIN_SIZE))
		return -ERANGE;
	for (i = 0; i < n; i++) {
		u32 p = plugins + i * APM_PLUGIN_SIZE, base, name;
		char fw[24];

		base = sram_read(p + 4) & ~1u;
		name = sram_read(p + 44);
		if (!s9p_sram_range_valid(name, sizeof(fw)))
			continue;
		for (k = 0; k < sizeof(fw) - 1; k++) {
			u32 off = name + k;

			fw[k] = sram_read(off & ~3u) >> ((off & 3) * 8);
			if (!fw[k])
				break;
		}
		fw[k] = 0;
		if (strstr(fw, "DVFS")) {
			if ((base & 3) ||
			    !s9p_sram_range_valid(base,
						 APM_FVMAP_OFFSET +
						 16 * FV_HEADER_SIZE))
				return -ERANGE;
			*fvmap = base + APM_FVMAP_OFFSET;
			return 0;
		}
	}
	return -ENOENT;
}

/*
 * The domains offered, by their index in stock's acpm_dvfs_id
 * (cal-if/exynos9810/acpm_dvfs_exynos9810.h), each only once its fvmap
 * entry looks like the one meant:
 *
 * "cam" (dvfs_cam, 7) switches the ISPPRE bus, which the CSIS receivers'
 * DMA runs on: its members must include CMU_TOP's ISPPRE bus mux (0x1094).
 *
 * "aud" (dvfs_aud, 9; stock DT devfreq_aud dfs_id 0xb040009) is the clock
 * of the A-Box's Calliope DSP, which the APM sets and the CMU_AUD dividers
 * do not show: its top level must be stock's 1180000 kHz (devfreq_aud
 * freq_info, and the first of the A-Box's pm_qos_aud levels 1180000,
 * 800000, 590000, 394000). Its members are logged. It is looked up by its
 * connection id alone, "dvfs_aud": clkdev keeps a device name to 23
 * characters (clkdev.c MAX_DEV_ID) and quietly makes a longer one's lookup
 * one that never matches, and the A-Box is "17c50000.audio-controller".
 */
#define DVFS_DOM_CAM		7
#define DVFS_DOM_AUD		9
#define CMU_TOP_MUX_ISPPRE_BUS	0x1094
#define DVFS_AUD_TOP_KHZ	1180000

struct s9p_dvfs_desc {
	u32 domain;
	const char *name, *con_id;
	const char * const *users;	/* none: any device, by con_id */
	unsigned int n_users;
	u16 member;			/* a register that has to be a member */
	u32 top_khz;			/* the highest level it has to have */
};

static const char * const s9p_dvfs_cam_users[] = {
	"16230000.csis", "16240000.csis", "16250000.csis", "16260000.csis",
};

static const struct s9p_dvfs_desc s9p_dvfs_domains[] = {
	{
		.domain = DVFS_DOM_CAM, .name = "dvfs_cam", .con_id = "cam",
		.users = s9p_dvfs_cam_users,
		.n_users = ARRAY_SIZE(s9p_dvfs_cam_users),
		.member = CMU_TOP_MUX_ISPPRE_BUS,
	}, {
		/* for exynos9810-abox */
		.domain = DVFS_DOM_AUD, .name = "dvfs_aud", .con_id = "dvfs_aud",
		.top_khz = DVFS_AUD_TOP_KHZ,
	},
};

static int s9p_dvfs_register(u32 fvmap, const struct s9p_dvfs_desc *desc)
{
	u32 h, w0, w4, w5;
	unsigned int nlv, nmem, omem, orv, i;
	struct clk_init_data init = {
		.name = desc->name,
		.ops = &s9p_dvfs_clk_ops,
	};
	struct s9p_dvfs_clk *d;
	bool member = !desc->member;
	int ret;

	if (!s9p_sram_range_valid(fvmap,
				  (desc->domain + 1) * FV_HEADER_SIZE))
		return -ERANGE;
	h = fvmap + desc->domain * FV_HEADER_SIZE;
	w0 = sram_read(h);
	w4 = sram_read(h + 16);
	w5 = sram_read(h + 20);
	nlv = (w0 >> 8) & 0xff;
	nmem = (w0 >> 16) & 0xff;
	omem = w4 >> 16;
	orv = w5 & 0xffff;
	if ((w0 & 0xff) != desc->domain || nlv < 2 || nlv > FV_MAX_LEVELS ||
	    !nmem || nmem > FV_MAX_MEMBERS || (orv & 3) || (omem & 1) ||
	    !s9p_sram_range_valid(fvmap + orv, 8 * nlv) ||
	    !s9p_sram_range_valid(fvmap + omem, 2 * nmem + 4))
		return -EINVAL;
	for (i = 0; i < nmem; i++) {
		u32 off = fvmap + omem + 2 * i;
		u16 m = sram_read(off & ~3u) >> ((off & 2) * 8);

		if (m == desc->member)
			member = true;
		if (!desc->member)
			pr_info("s9p-acpm: %s member %u: %#06x\n", desc->name,
				i, m);
	}
	if (!member)
		return -ENODEV;
	if (desc->top_khz && sram_read(fvmap + orv) != desc->top_khz)
		return -ENODEV;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->domain = desc->domain;
	d->n_levels = nlv;
	/* the fvmap lists the levels highest first */
	for (i = 0; i < nlv; i++) {
		u32 khz = sram_read(fvmap + orv + 8 * i);
		u32 uv = sram_read(fvmap + orv + 8 * i + 4);

		if (!khz || khz > 2000000 || (i && khz >= d->khz[nlv - i])) {
			kfree(d);
			return -EINVAL;
		}
		d->khz[nlv - 1 - i] = khz;
		pr_info("s9p-acpm: %s level %u: %u kHz at %u uV\n",
			desc->name, i, khz, uv);
	}

	d->hw.init = &init;
	ret = clk_hw_register(NULL, &d->hw);
	if (ret) {
		kfree(d);
		return ret;
	}
	if (!desc->n_users)
		return clk_hw_register_clkdev(&d->hw, desc->con_id, NULL);
	for (i = 0; i < desc->n_users; i++) {
		ret = clk_hw_register_clkdev(&d->hw, desc->con_id,
					     desc->users[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static void s9p_dvfs_init(void)
{
	unsigned int i;
	u32 fvmap;
	int ret;

	ret = s9p_find_channel(DVFS_CHANNEL, &dvfs_ch);
	if (ret || dvfs_ch.q_len < 2 || dvfs_ch.q_len > 64 ||
	    dvfs_ch.q_elem_size < 16) {
		pr_info("s9p-acpm: no usable DVFS channel %d\n", DVFS_CHANNEL);
		dvfs_ch.q_len = 0;
		return;
	}
	ret = s9p_find_fvmap(&fvmap);
	if (ret) {
		pr_info("s9p-acpm: no fvmap: %d\n", ret);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(s9p_dvfs_domains); i++) {
		ret = s9p_dvfs_register(fvmap, &s9p_dvfs_domains[i]);
		if (ret)
			pr_info("s9p-acpm: no %s clock: %d\n",
				s9p_dvfs_domains[i].name, ret);
	}
	pr_info("s9p-acpm: DVFS channel %d: q_len=%u elem=%u, fvmap@%08x\n",
		DVFS_CHANNEL, dvfs_ch.q_len, dvfs_ch.q_elem_size, fvmap);
}

/*
 * Touch LDOs (LDO35 tsp_io, LDO43 tsp_avdd) of the S2MPS18. The previous
 * kernel power-cycles both rails at handover, and the controller stays
 * dead until it sees a power-on reset -- so the touch controller's I2C
 * probe would time out for ever unless the rails are cycled and the
 * driver probed again afterwards.
 *
 * Sequence (the validated userspace s9p-touch-power one): rails off for
 * two seconds, rails on, then the controller needs a few seconds before
 * it acknowledges its address -- so the reprobe is retried every two
 * seconds for a while, and if the controller still does not bind, the
 * whole cycle is repeated (three times at most). A driver that is already
 * bound is the proof the rails are fine, nothing is touched then.
 */
#define S2MPS18_L35CTRL		0x6c
#define S2MPS18_L43CTRL		0x74
#define LDO_ON_MODE		0xc0
#define TOUCH_LDO_OFF_MS	2000
#define TOUCH_APM_TRIES		30	/* one per second until the APM answers */
#define TOUCH_PROBES_PER_CYCLE	12	/* every 2 s: 24 s per LDO cycle */
#define TOUCH_MAX_CYCLES	3

static void s9p_touch_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(s9p_touch_dwork, s9p_touch_work);

static int s9p_touch_ldos_enable(void)
{
	int ret35, ret43;

	/* Always try both rails: a previous PMIC timeout may have been late. */
	ret35 = s9p_acpm_pmic_update(S2MPS18_L35CTRL, LDO_ON_MODE,
				    LDO_ON_MODE);
	ret43 = s9p_acpm_pmic_update(S2MPS18_L43CTRL, LDO_ON_MODE,
				    LDO_ON_MODE);
	if (ret35 || ret43) {
		pr_err("s9p-acpm: restoring touch LDOs failed (L35=%d L43=%d)\n",
		       ret35, ret43);
		return ret35 ? ret35 : ret43;
	}

	return 0;
}

static int s9p_touch_ldo_power_cycle(void)
{
	u8 v = 0;
	int ret, restore_ret;

	ret = s9p_acpm_pmic_update(S2MPS18_L35CTRL, 0, LDO_ON_MODE);
	if (ret)
		goto restore;
	ret = s9p_acpm_pmic_update(S2MPS18_L43CTRL, 0, LDO_ON_MODE);
	if (ret)
		goto restore;

	msleep(TOUCH_LDO_OFF_MS);

	ret = s9p_touch_ldos_enable();
	if (ret)
		return ret;

	if (!s9p_acpm_pmic_read(S2MPS18_L35CTRL, &v))
		pr_info("s9p-acpm: touch LDOs power-cycled (L35=%02x)\n", v);
	else
		pr_info("s9p-acpm: touch LDOs power-cycled\n");

	return 0;

restore:
	/* A timed-out write may still have reached the PMIC; turn both back on. */
	restore_ret = s9p_touch_ldos_enable();
	if (restore_ret)
		pr_err("s9p-acpm: touch rails may remain off after error %d\n",
		       ret);

	return ret;
}

static int s9p_touch_match(struct device *dev, const void *data)
{
	return dev->of_node &&
	       of_device_is_compatible(dev->of_node, "samsung,s6sy761");
}

static void s9p_touch_work(struct work_struct *work)
{
	static unsigned int apm_tries, cycles, probes;
	struct device *dev;
	unsigned long next = 2 * HZ;
	int ret;

	dev = bus_find_device(&i2c_bus_type, NULL, NULL, s9p_touch_match);
	if (dev && dev->driver) {
		pr_info("s9p-acpm: touch controller alive after %u LDO cycle(s)\n",
			cycles);
		goto out;
	}

	if (cycles == 0 || probes >= TOUCH_PROBES_PER_CYCLE) {
		if (cycles >= TOUCH_MAX_CYCLES) {
			pr_err("s9p-acpm: touch controller never bound, giving up\n");
			goto out;
		}
		ret = s9p_touch_ldo_power_cycle();
		if (ret) {
			/* the APM is not up yet, or busy: once a second */
			if (++apm_tries >= TOUCH_APM_TRIES) {
				pr_err("s9p-acpm: touch LDO cycle gave up (%d)\n",
				       ret);
				goto out;
			}
			next = HZ;
			goto again;
		}
		cycles++;
		probes = 0;
		/* the controller needs a moment after power-on */
		next = HZ;
		goto again;
	}

	probes++;
	if (dev) {
		ret = device_reprobe(dev);
		if (ret)
			pr_info("s9p-acpm: touch reprobe %u: %d\n", probes, ret);
	}

again:
	schedule_delayed_work(&s9p_touch_dwork, next);
out:
	if (dev)
		put_device(dev);
}

static int __init s9p_acpm_init(void)
{
	int ret;

	if (!of_machine_is_compatible("samsung,starlte"))
		return 0;

	mbox = ioremap(MBOX_PHYS, 0x1000);
	if (!mbox)
		return -ENOMEM;
	sram = ioremap(SRAM_PHYS + SRAM_MAP_OFF, SRAM_SIZE - SRAM_MAP_OFF);
	if (!sram) {
		iounmap(mbox);
		mbox = NULL;
		return -ENOMEM;
	}

	ret = s9p_find_channel(MFD_CHANNEL, &mfd_ch);
	if (ret || mfd_ch.q_len < 2 || mfd_ch.q_elem_size < 16) {
		pr_err("s9p-acpm: no usable MFD channel %d in APM table\n",
		       MFD_CHANNEL);
		iounmap(sram);
		iounmap(mbox);
		mbox = NULL;
		return ret ? ret : -ENODEV;
	}

	pr_info("s9p-acpm: MFD channel %d: q_len=%u elem=%u commands@%08x replies@%08x\n",
		MFD_CHANNEL, mfd_ch.q_len, mfd_ch.q_elem_size,
		mfd_ch.tx_base, mfd_ch.rx_base);

	s9p_dvfs_init();

	schedule_delayed_work(&s9p_touch_dwork, 2 * HZ);
	return 0;
}
subsys_initcall(s9p_acpm_init);

MODULE_DESCRIPTION("ACPM MFD (S2MPS18) mailbox access for Exynos 9810");
MODULE_LICENSE("GPL v2");
