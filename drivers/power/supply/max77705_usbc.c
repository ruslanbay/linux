// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Maxim MAX77705 USB Type-C / USB PD controller: the power a sink is offered.
 *
 * The MAX77705's USB-C block sits at its own I2C address (0x25) and runs the
 * Type-C state machine and the USB PD policy engine in firmware. The host
 * reads its status registers and talks to that firmware through opcodes: the
 * opcode and its data are written from 0x21 on, a write to 0x41 runs a
 * command shorter than 32 bytes, and APCmdResI (UIC_INT bit 7) says that the
 * answer is waiting from 0x51 on.
 *
 * This driver reports what the attached source offers - a USB PD contract, a
 * Type-C Rp current or a BC1.2 port type - as a USB power supply, asks a PD
 * source for its best fixed PDO up to the sink limits of the connector node
 * (9 V and 15 W without one, as the stock kernel of the Galaxy S20 FE), and
 * sets the MAX77705 charger's input and charge current from it, with the
 * stock kernel's battery temperature limits on the charge current.
 *
 * The status registers are polled every 2 s when the device has no
 * interrupt; with one (the MAX77705 interrupt source USBC), every change is
 * handled at once and the battery temperature is checked every 30 s.
 *
 * The data role the firmware settles on goes to the USB controller's role
 * switch, found through the connector's port@0: host while we are the DFP (a
 * hub or dock that took the UFP role, or a device we source), device
 * otherwise.
 *
 * Boards whose stock limits differ from the S20 FE's name them in the device
 * tree: the charge current per input voltage, the BC1.2 input currents, the
 * battery temperature zones and the charger chip's own thermistor limit. A
 * board can also have the driver route D+/D- (the Galaxy S9, whose boot chain
 * leaves the switches open) as the stock kernel does.
 *
 * The driver also enters the DisplayPort alternate mode a dock or a USB-C to
 * HDMI adapter offers (dp_altmode, on by default), and passes its state
 * (configured, the pin assignment's lane count, HPD and IRQ_HPD) to the
 * DisplayPort controller's driver through a notifier
 * (<linux/usb/max77705-dp.h>).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>
#include <linux/usb/max77705-dp.h>
#include <linux/usb/pd.h>
#include <linux/usb/pd_vdo.h>
#include <linux/usb/role.h>
#include <linux/usb/typec_dp.h>
#include <linux/workqueue.h>

#define MAX77705_USBC_HW_REV		0x00
#define MAX77705_USBC_FW_REV		0x01
#define MAX77705_USBC_UIC_INT		0x02	/* 0x02-0x05 clear on read */
#define MAX77705_USBC_STATUS1		0x06	/* 0x06-0x0d: status block */
#define MAX77705_USBC_OPCODE_W		0x21
#define MAX77705_USBC_OPCODE_END	0x41
#define MAX77705_USBC_OPCODE_R		0x51
#define MAX77705_USBC_VDM_INT_M		0x11

#define UIC_INT_APCMDRESI		BIT(7)

/* PD_INT (0x04) and VDM_INT (0x05), stock max77705-irq.c:102-115 */
#define PD_INT_DP_ATTENTION		BIT(4)
#define PD_INT_DP_CONFIGURE		BIT(3)
#define PD_INT_DP_STATUS		BIT(2)
#define PD_INT_DP			(PD_INT_DP_ATTENTION | PD_INT_DP_CONFIGURE | PD_INT_DP_STATUS)
#define VDM_INT_DISCOVER_ID		BIT(0)
#define VDM_INT_DISCOVER_SVIDS		BIT(1)
#define VDM_INT_DISCOVER_MODES		BIT(2)
#define VDM_INT_ENTER_MODE		BIT(3)
#define VDM_INT_ALL			GENMASK(3, 0)
/* VDM_INT_M as stock leaves it once the alternate mode is started (usbc.c:1099-1103) */
#define VDM_INT_M_DP			0xf0

/* offsets in the status block read from 0x06 */
#define ST_BC		(0x08 - MAX77705_USBC_STATUS1)
#define ST_CC0		(0x0a - MAX77705_USBC_STATUS1)
#define ST_PD1		(0x0d - MAX77705_USBC_STATUS1)
#define ST_LEN		8

#define BC_VBUSDET			BIT(7)
#define BC_CHGTYP			GENMASK(1, 0)
#define CC0_ISTAT			GENMASK(5, 4)
#define CC0_STAT			GENMASK(2, 0)
#define PD1_PSRDY			BIT(4)
#define PD1_DFP				BIT(7)	/* our data role: DFP, else UFP */

enum { CHGTYP_NONE, CHGTYP_SDP, CHGTYP_CDP, CHGTYP_DCP };
enum { CCSTAT_NONE, CCSTAT_SINK, CCSTAT_SOURCE };
enum { CCI_NOT_UFP, CCI_DEFAULT, CCI_1_5A, CCI_3_0A };

#define OP_CONTROL1_WRITE		0x06
#define OP_CURRENT_SRCCAP		0x30
#define OP_SRCCAP_REQUEST		0x32
#define OP_SET_VDM_REQ			0x48
#define OP_GET_VDM_RESP			0x4b
#define OP_SET_ALTMODE			0x55
#define OP_DATA_MAX			32
#define MAX_SRC_PDOS			7

#define POLL_MS				2000
#define RECHECK_MS			500	/* after asking for a new PDO */
#define EVENT_MS			20	/* an event came in during an update */
#define TEMP_POLL_MS			30000
#define TEMP_WAIT_MS			60000	/* for the battery's thermal zone to register */
#define DP_FIND_MS			100	/* polled: while an alt mode exchange runs */
#define DP_EXCHANGE_MS			10000	/* ... for up to this long after its last step */

/*
 * SET_ALTERNATEMODE: Source_Capabilities (bit 0) and VDMs (bit 1). Without
 * it the firmware never completes a source attach for an Rd partner (an
 * adapter with no charger of its own), as on the Galaxy S10e.
 */
#define ALTMODE_SRC_VDM			0x03

/* GET_VDM_RESP selectors, stock max77705.h:589-596 */
#define VDM_ID_IDENTITY			0x01
#define VDM_ID_SVIDS			0x02
#define VDM_ID_MODES			0x03
#define VDM_ID_ENTER			0x04
#define VDM_ID_ATTENTION		0x06
#define VDM_ID_DP_STATUS		0x10
#define VDM_ID_DP_CONFIGURE		0x11

/*
 * A GET_VDM_RESP answer after the opcode: the selector, the PD message
 * header (2 bytes), the VDM header, then the VDOs.
 */
#define VDM_RESP_LEN			30
#define VDM_RESP_HDR			3
#define VDM_RESP_VDO			7

/*
 * SET_VDM_REQ data: the VDO count (bits 2:0) and stock's command type ACK
 * (1, bits 4:3), then the VDM header and the VDOs, little endian.
 */
#define VDM_REQ_BYTE(n)			((n) | (1 << 3))
#define VDM_HDR(svid, pos, cmd)		(((u32)(svid) << 16) | BIT(15) | ((pos) << 8) | (cmd))
#define VDM_REQ_IDENTITY		VDM_HDR(USB_SID_PD, 0, CMD_DISCOVER_IDENT)
#define VDM_REQ_ENTER_DP		VDM_HDR(USB_TYPEC_DP_SID, 1, CMD_ENTER_MODE)
#define VDM_REQ_DP_CONFIG		VDM_HDR(USB_TYPEC_DP_SID, 1, 0x11)
/* Configure: UFP_U as UFP_D, DP signalling; the pin assignment in bits 15:8 */
#define DP_CONF_UFP_D			(DP_CONF_UFP_U_AS_UFP_D | BIT(2))

/*
 * CONTROL1 (OP_CONTROL1_WRITE): COMP2SW (D+) [5:3], COMN1SW (D-) [2:0]; 001
 * to the AP's USB PHY, 111 open. The stock MUIC driver opens both for a
 * dedicated charger (its AFC block uses the lines) and connects them for
 * anything else.
 */
#define CONTROL1_COM_USB		0x09
#define CONTROL1_COM_OPEN		0x3f

#define MAX_TABLE_ZONES			8
#define NO_LIMIT_UA			0x7fffffff

/* the input current per BC1.2 port type when Rp asks for nothing more */
#define SDP_UA				500000
#define CDP_UA				1500000
#define DCP_UA				1800000

/* MAX77705 charger range */
#define CHGIN_MIN_UA			100000
#define CHGIN_MAX_UA			3200000
#define CHG_MIN_UA			100000

/*
 * Charge current: the stock kernel's per-input values (battery node of the
 * G780F device tree: 2100 mA from a 5 V adapter, 3150 mA from 9 V), never
 * more than 90 % of the input power can carry at 4.2 V.
 */
#define CC_5V_UA			2100000
#define CC_HV_UA			3150000
#define CC_BAT_UV			4200000

/*
 * Battery temperature zones (0.1 degC) with the stock limits: 437 mA below
 * 5 degC, 1048 mA below 15 degC, 1573 mA from 42 degC, and no charging below
 * 0 degC or from 50 degC. A zone is left 2 degC past its edge.
 */
enum { BAT_COLD, BAT_COOL2, BAT_COOL1, BAT_NORMAL, BAT_WARM, BAT_HOT };

static const struct {
	const char *name;
	int limit_ua;
} max77705_usbc_zones[] = {
	[BAT_COLD]	= { "below 0 degC, not charging", 0 },
	[BAT_COOL2]	= { "below 5 degC", 437000 },
	[BAT_COOL1]	= { "below 15 degC", 1048000 },
	[BAT_NORMAL]	= { "normal", INT_MAX },
	[BAT_WARM]	= { "42 degC or warmer", 1573000 },
	[BAT_HOT]	= { "50 degC or warmer, not charging", 0 },
};

struct max77705_usbc {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *charger;
	struct delayed_work work;
	struct mutex lock;		/* the chip's opcode channel, and this state */
	int irq;

	/* the sink's limits */
	unsigned int max_mv;
	unsigned int max_mw;

	/* what the source offers */
	bool online;
	enum power_supply_usb_type usb_type;
	unsigned int mv;		/* VBUS now */
	unsigned int max_ma;		/* the input current we may draw */
	unsigned int contract_mv;	/* highest fixed PDO we would take */
	u32 pdos[MAX_SRC_PDOS];
	unsigned int npdos;
	unsigned int sel;		/* 1-based PDO in the contract, 0 = none */
	bool requested;			/* asked for the best PDO in this attach */
	bool recheck;			/* the answer to that is due */
	bool event;			/* a status change not handled yet */
	struct fwnode_handle *conn;	/* the connector node, while the role switch is awaited */
	struct usb_role_switch *role_sw;
	unsigned long role_until;	/* jiffies: stop waiting for the role switch */
	enum usb_role role;		/* what the switch was given, USB_ROLE_NONE before */
	char why[48];
	u8 ccstat, pd1;			/* CCStat and PD_STATUS1 at the last update */

	/* DisplayPort alternate mode (dp_altmode) */
	bool dp_init;			/* SET_ALTERNATEMODE sent for this partner (and VDM_INT unmasked) */
	bool dp_said;			/* "alt mode on" logged once */
	bool dp_attached;		/* a partner at the last look */
	int dp_vdm_mask;		/* VDM_INT_M before setup, if setup changed it; else -1 */
	u8 dp_pd, dp_vdm;		/* PD_INT DP and VDM_INT bits not handled yet */
	unsigned long dp_until;		/* jiffies: polled fast up to here */
	bool dp_discover_sent;		/* Discover Identity asked for, as a DFP sink */
	bool dp_svid;			/* the partner lists the DisplayPort SVID */
	bool dp_entered;
	bool dp_configured;
	bool dp_hpd;
	u8 dp_pins;			/* the partner's UFP_D pin assignments, BIT(DP_PIN_ASSIGN_x) */
	u8 dp_pin;			/* the one asked for in Configure */

	/* the board's limits: the S20 FE's stock values unless the DT names them */
	int cc_5v_ua, cc_hv_ua;
	int sdp_ua, cdp_ua, dcp_ua;
	int bc12_cc_ua[4];		/* maxim,bc12-charge-current-microamp, 0: none */
	int src_cc_ua;			/* the source's own charge cap, 0: none */
	/* maxim,battery-temp-zones: zone i from edge[i] (0.1 degC) on, its limit */
	int nzones;
	int zone_limit[MAX_TABLE_ZONES];
	int zone_edge[MAX_TABLE_ZONES];
	int zone_hyst[MAX_TABLE_ZONES];
	/* maxim,charger-temp-limit: the charger chip's thermistor */
	int chg_hot_dc, chg_cool_dc, chg_hot_ilim_ua, chg_hot_cc_ua;
	bool chg_hot;

	/* D+/D- (maxim,usb-dpdm-switch) */
	bool dpdm_switch;
	u8 dpdm;			/* CONTROL1 as last written, 0 = unknown */

	/* what the charger was given */
	int zone;
	bool temp_warned;
	unsigned long probed;		/* jiffies */
	const char *temp_src;		/* where the temperature came from last */
	int ilim_ua, cc_ua;
	int saved_ilim_ua, saved_cc_ua;
};

static char *max77705_usbc_supplied_to[] = { "max77705-charger" };

static bool dp_altmode = true;
module_param(dp_altmode, bool, 0644);
MODULE_PARM_DESC(dp_altmode, "DisplayPort: enter the alt mode a dock or adapter offers");

/*
 * VDM_INT unmasked as stock does: needed with the interrupt. Polled, the
 * bits are read either way (if the MCU latches masked ones), and a masked
 * VDM_INT leaves the MAX77705's interrupt line alone.
 */
static bool dp_unmask_vdm;
module_param(dp_unmask_vdm, bool, 0644);
MODULE_PARM_DESC(dp_unmask_vdm, "DisplayPort: unmask VDM_INT even when polled (read at setup)");

static bool dp_four_lanes;
module_param(dp_four_lanes, bool, 0644);
MODULE_PARM_DESC(dp_four_lanes, "DisplayPort: pin C or E (4 lanes) before D (2 lanes and USB 3)");

static char *battery_zone = "battery-thermal";
module_param(battery_zone, charp, 0444);
MODULE_PARM_DESC(battery_zone, "thermal zone of the battery thermistor (else the battery's TEMP)");

static const struct regmap_config max77705_usbc_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x71,
};

/*
 * Reads and clears the four interrupt registers. APCmdResI only answers an
 * opcode; anything else is a status change, which the next update handles.
 */
static int max77705_usbc_read_ints(struct max77705_usbc *u, u8 *ints)
{
	int ret;

	lockdep_assert_held(&u->lock);
	ret = regmap_bulk_read(u->regmap, MAX77705_USBC_UIC_INT, ints, 4);
	if (ret)
		return ret;
	if ((ints[0] & ~UIC_INT_APCMDRESI) | ints[1] | ints[2] | ints[3])
		u->event = true;
	/* what the alternate mode waits for, kept until it has looked */
	u->dp_pd |= ints[2] & PD_INT_DP;
	u->dp_vdm |= ints[3] & VDM_INT_ALL;
	return 0;
}

/*
 * Runs one firmware opcode and reads its answer: resp[0] = the opcode,
 * resp[1..rlen] its data.
 */
static int max77705_usbc_opcode(struct max77705_usbc *u, u8 op, const u8 *data,
				unsigned int wlen, u8 *resp, unsigned int rlen)
{
	u8 buf[OP_DATA_MAX + 1], ints[4];
	int ret, i;

	lockdep_assert_held(&u->lock);
	if (wlen > OP_DATA_MAX || rlen > OP_DATA_MAX)
		return -EINVAL;

	/* drop stale flags: an old APCmdResI would end the wait at once */
	ret = max77705_usbc_read_ints(u, ints);
	if (ret)
		return ret;

	buf[0] = op;
	if (wlen)
		memcpy(&buf[1], data, wlen);
	ret = regmap_bulk_write(u->regmap, MAX77705_USBC_OPCODE_W, buf, wlen + 1);
	if (ret)
		return ret;
	if (wlen < OP_DATA_MAX) {
		ret = regmap_write(u->regmap, MAX77705_USBC_OPCODE_END, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < 100; i++) {
		msleep(10);
		ret = max77705_usbc_read_ints(u, ints);
		if (ret)
			return ret;
		if (ints[0] & UIC_INT_APCMDRESI)
			break;
	}
	if (i == 100) {
		dev_warn(u->dev, "opcode %#04x: no answer\n", op);
		return -ETIMEDOUT;
	}

	ret = regmap_bulk_read(u->regmap, MAX77705_USBC_OPCODE_R, resp, rlen + 1);
	if (ret)
		return ret;
	if (resp[0] != op) {
		dev_warn(u->dev, "opcode %#04x answered as %#04x\n", op, resp[0]);
		return -EIO;
	}
	return 0;
}

/*
 * D+/D- to the AP's USB PHY, or open for a dedicated charger, as the stock
 * MUIC driver sets them. Written again whenever VBUS comes back: the MCU may
 * have dropped the setting with it.
 */
static void max77705_usbc_dpdm(struct max77705_usbc *u, u8 val)
{
	u8 resp[2];
	int ret;

	if (!u->dpdm_switch || u->dpdm == val)
		return;
	ret = max77705_usbc_opcode(u, OP_CONTROL1_WRITE, &val, 1, resp, 1);
	if (ret) {
		dev_warn(u->dev, "D+/D- switch %#04x: %d\n", val, ret);
		return;
	}
	u->dpdm = val;
	dev_info(u->dev, "D+/D- %s\n", val == CONTROL1_COM_USB ? "to the AP" : "open");
}

/* What the source offers, once per attach (and again if it changes its offer) */
static void max77705_usbc_log_pdos(struct max77705_usbc *u)
{
	unsigned int i;

	for (i = 0; i < u->npdos; i++) {
		u32 pdo = u->pdos[i];

		if (pdo_type(pdo) == PDO_TYPE_FIXED)
			dev_info(u->dev, "source PDO %u: fixed %u mV %u mA\n", i + 1,
				 pdo_fixed_voltage(pdo), pdo_max_current(pdo));
		else if (pdo_type(pdo) == PDO_TYPE_APDO && pdo_apdo_type(pdo) == APDO_TYPE_PPS)
			dev_info(u->dev, "source PDO %u: PPS %u-%u mV %u mA\n", i + 1,
				 pdo_pps_apdo_min_voltage(pdo), pdo_pps_apdo_max_voltage(pdo),
				 pdo_pps_apdo_max_current(pdo));
		else
			dev_info(u->dev, "source PDO %u: %#010x\n", i + 1, pdo);
	}
}

/* Reads the source's PDOs and which one the contract is on. */
static int max77705_usbc_read_srccap(struct max77705_usbc *u)
{
	u8 resp[2 + 4 * MAX_SRC_PDOS];
	u32 old[MAX_SRC_PDOS];
	unsigned int i, nold = u->npdos;
	int ret;

	ret = max77705_usbc_opcode(u, OP_CURRENT_SRCCAP, NULL, 0, resp, sizeof(resp) - 1);
	if (ret)
		return ret;

	memcpy(old, u->pdos, sizeof(old));
	u->sel = (resp[1] >> 3) & 7;
	u->npdos = min_t(unsigned int, resp[1] & 7, MAX_SRC_PDOS);
	for (i = 0; i < u->npdos; i++)
		u->pdos[i] = get_unaligned_le32(&resp[2 + 4 * i]);
	if (u->sel > u->npdos)
		u->sel = 0;
	if (u->npdos != nold || memcmp(old, u->pdos, u->npdos * sizeof(u32)))
		max77705_usbc_log_pdos(u);
	return 0;
}

/* power difference below which two PDOs count as equal, as the S10e's driver */
#define PDO_MW_SLACK			100

/*
 * The fixed PDO with the most power we can take (capped at max_mw, at most
 * max_mv); of equal power the higher voltage, for less current in the cable.
 * Under a 15 W cap 5 V 3 A and 9 V 1.66 A are the same: within
 * PDO_MW_SLACK the higher voltage wins, as stock's does, instead of losing
 * it to rounding.
 */
static unsigned int max77705_usbc_best_pdo(struct max77705_usbc *u)
{
	unsigned int i, best = 0, best_mw = 0, best_mv = 0;
	/* stock's PD step while the charger thermistor is hot: 5 V only */
	unsigned int max_mv = u->chg_hot ? 5000 : u->max_mv;

	for (i = 0; i < u->npdos; i++) {
		u32 pdo = u->pdos[i];
		unsigned int mv, mw;

		if (pdo_type(pdo) != PDO_TYPE_FIXED)
			continue;
		mv = pdo_fixed_voltage(pdo);
		if (mv > max_mv)
			continue;
		mw = min(mv * pdo_max_current(pdo) / 1000, u->max_mw);
		if (mw > best_mw + PDO_MW_SLACK ||
		    (mw + PDO_MW_SLACK >= best_mw && mv > best_mv)) {
			best = i + 1;
			best_mw = max(mw, best_mw);
			best_mv = mv;
		}
	}
	return best;
}

static unsigned int max77705_usbc_pdo_ma(struct max77705_usbc *u, u32 pdo)
{
	unsigned int mv = pdo_fixed_voltage(pdo);

	return min(pdo_max_current(pdo), mv ? u->max_mw * 1000 / mv : 0);
}

static int max77705_usbc_charger_set(struct max77705_usbc *u,
				     enum power_supply_property psp, int ua)
{
	union power_supply_propval val = { .intval = ua };

	return power_supply_set_property(u->charger, psp, &val);
}

/* The battery the charger feeds: its temperature, in 0.1 degC. */
static int max77705_usbc_find_battery(struct power_supply *psy, void *data)
{
	struct power_supply **found = data;
	struct max77705_usbc *u = power_supply_get_drvdata(*found);
	size_t i;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;
	for (i = 0; i < psy->num_supplies; i++) {
		if (!strcmp(psy->supplied_from[i], u->charger->desc->name)) {
			*found = psy;
			return 1;
		}
	}
	return 0;
}

/*
 * The battery thermistor's thermal zone first: a fuel gauge without a
 * thermistor of its own (the MAX77705's) only reports what was last written
 * to its TEMP register, by the boot loader for all we know.
 */
static int max77705_usbc_battery_temp(struct max77705_usbc *u, int *temp)
{
	union power_supply_propval val;
	struct power_supply *bat = u->psy;
	struct thermal_zone_device *tz;
	const char *src;
	int ret, mc;

	tz = battery_zone && *battery_zone ? thermal_zone_get_zone_by_name(battery_zone) :
					     ERR_PTR(-ENODEV);
	if (!IS_ERR(tz) && !thermal_zone_get_temp(tz, &mc)) {
		*temp = mc / 100;
		src = battery_zone;
	} else {
		if (!power_supply_for_each_psy(&bat, max77705_usbc_find_battery) || bat == u->psy)
			return -ENODEV;
		ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &val);
		if (ret)
			return ret;
		*temp = val.intval;
		src = bat->desc->name;
	}
	if (src != u->temp_src) {
		dev_info(u->dev, "battery temperature from %s: %d.%d degC\n", src,
			 *temp / 10, abs(*temp % 10));
		u->temp_src = src;
	}
	return 0;
}

static int max77705_usbc_zone(int t, int prev)
{
	int z;

	if (t >= 500)
		z = BAT_HOT;
	else if (t >= 420)
		z = BAT_WARM;
	else if (t < 0)
		z = BAT_COLD;
	else if (t < 50)
		z = BAT_COOL2;
	else if (t < 150)
		z = BAT_COOL1;
	else
		z = BAT_NORMAL;

	/* hysteresis: a stricter zone is left only 2 degC past its edge */
	if (prev == BAT_HOT && z == BAT_WARM && t > 480)
		z = BAT_HOT;
	else if (prev == BAT_WARM && z == BAT_NORMAL && t > 400)
		z = BAT_WARM;
	else if (prev == BAT_COLD && z == BAT_COOL2 && t < 20)
		z = BAT_COLD;
	else if (prev == BAT_COOL2 && z == BAT_COOL1 && t < 70)
		z = BAT_COOL2;
	else if (prev == BAT_COOL1 && z == BAT_NORMAL && t < 170)
		z = BAT_COOL1;
	return z;
}

/*
 * maxim,battery-temp-zones: zone 0 below edge 1, zone i from edge i on. A zone
 * with a stricter limit is entered at its edge; a laxer one only hyst past it.
 */
static int max77705_usbc_table_zone(struct max77705_usbc *u, int t)
{
	int z = u->zone, n = u->nzones;

	if (z < 0 || z >= n) {
		for (z = 0; z + 1 < n && t >= u->zone_edge[z + 1]; z++)
			;
		return z;
	}
	while (z + 1 < n) {
		int edge = u->zone_edge[z + 1];

		if (u->zone_limit[z + 1] > u->zone_limit[z])
			edge += u->zone_hyst[z + 1];
		if (t < edge)
			break;
		z++;
	}
	while (z > 0) {
		int edge = u->zone_edge[z];

		if (u->zone_limit[z - 1] > u->zone_limit[z])
			edge -= u->zone_hyst[z];
		if (t >= edge)
			break;
		z--;
	}
	return z;
}

/*
 * maxim,charger-temp-limit: the charger chip's thermistor zone, if it has one.
 * As stock: above 5 V the input and charge current are held down
 * (sec_bat_check_afc_temp); on PD the sink also steps down to 5 V, at the
 * 5 V PDO's current and at most the dedicated charger's input
 * (sec_bat_check_pdic_temp, nv_charge_power), and back up once it has
 * cooled to the recovery temperature.
 */
static void max77705_usbc_charger_temp(struct max77705_usbc *u)
{
	struct thermal_zone_device *tz;
	int mc, dc;

	if (!u->chg_hot_dc)
		return;
	tz = thermal_zone_get_zone_by_name("charger-thermal");
	if (IS_ERR(tz) || thermal_zone_get_temp(tz, &mc))
		return;
	dc = mc / 100;
	if (!u->chg_hot && dc >= u->chg_hot_dc) {
		u->chg_hot = true;
		dev_info(u->dev, "charger at %d.%d degC: input %d mA, charge %d mA at most%s\n",
			 dc / 10, abs(dc % 10), u->chg_hot_ilim_ua / 1000, u->chg_hot_cc_ua / 1000,
			 u->npdos ? ", PD at 5 V" : "");
	} else if (u->chg_hot && dc <= u->chg_cool_dc) {
		u->chg_hot = false;
		dev_info(u->dev, "charger back at %d.%d degC\n", dc / 10, abs(dc % 10));
	} else {
		return;
	}
	/* a PD source: ask again for the best PDO the new state allows */
	if (u->npdos) {
		u->requested = false;
		u->recheck = true;
	}
}

static void max77705_usbc_get_charger(struct max77705_usbc *u)
{
	union power_supply_propval val;

	if (!u->charger)
		u->charger = power_supply_get_by_name(max77705_usbc_supplied_to[0]);
	if (!u->charger)
		return;
	if (u->saved_ilim_ua < 0 &&
	    !power_supply_get_property(u->charger, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val)) {
		u->saved_ilim_ua = val.intval;
		u->ilim_ua = val.intval;
	}
	if (u->saved_cc_ua < 0 &&
	    !power_supply_get_property(u->charger, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &val)) {
		u->saved_cc_ua = val.intval;
		u->cc_ua = val.intval;
	}
}

/* Gives the charger the input and charge current the source and the battery allow. */
static void max77705_usbc_apply(struct max77705_usbc *u)
{
	int ilim, cc, temp, zone = u->zone, limit;

	max77705_usbc_get_charger(u);
	if (!u->charger)
		return;

	if (!u->online) {
		/*
		 * The charger also serves WCIN. Do not impose a USB input/charge
		 * limit when no USB source is attached; restore the settings that
		 * were in place before this driver took control.
		 */
		if (u->saved_ilim_ua >= 0 && u->ilim_ua != u->saved_ilim_ua &&
		    !max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					       u->saved_ilim_ua))
			u->ilim_ua = u->saved_ilim_ua;
		if (u->saved_cc_ua >= 0 && u->cc_ua != u->saved_cc_ua &&
		    !max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					       u->saved_cc_ua))
			u->cc_ua = u->saved_cc_ua;
		return;
	} else {
		ilim = clamp_t(int, u->max_ma * 1000, CHGIN_MIN_UA, CHGIN_MAX_UA);
		/* about to ask an adapter for more volts: little current meanwhile */
		cc = u->mv > 6000 ? u->cc_hv_ua : u->cc_5v_ua;
		if (u->src_cc_ua)
			cc = min(cc, u->src_cc_ua);
		cc = min_t(int, cc, div_u64((u64)ilim * u->mv * 1000 * 9, CC_BAT_UV * 10ULL));
		if (!max77705_usbc_battery_temp(u, &temp)) {
			if (u->nzones) {
				zone = max77705_usbc_table_zone(u, temp);
				if (zone != u->zone) {
					if (u->zone_limit[zone] >= NO_LIMIT_UA)
						dev_info(u->dev, "battery %d.%d degC: no limit\n",
							 temp / 10, abs(temp % 10));
					else
						dev_info(u->dev, "battery %d.%d degC: charge %d mA at most\n",
							 temp / 10, abs(temp % 10),
							 u->zone_limit[zone] / 1000);
				}
			} else {
				zone = max77705_usbc_zone(temp, u->zone);
				if (zone != u->zone)
					dev_info(u->dev, "battery %d.%d degC: %s\n", temp / 10,
						 abs(temp % 10), max77705_usbc_zones[zone].name);
			}
			u->zone = zone;
		} else if (!u->temp_warned &&
			   time_after(jiffies, u->probed + msecs_to_jiffies(TEMP_WAIT_MS))) {
			dev_warn(u->dev, "no battery temperature: %s\n",
				 u->nzones ? "charging at the least current" :
					     "no temperature limits");
			u->temp_warned = true;
		}
		if (u->nzones)
			limit = zone >= 0 && zone < u->nzones ? u->zone_limit[zone] : 0;
		else
			limit = max77705_usbc_zones[zone].limit_ua;
		cc = min(cc, limit);
		max77705_usbc_charger_temp(u);
		if (u->chg_hot && u->mv > 6000) {
			ilim = min(ilim, u->chg_hot_ilim_ua);
			cc = min(cc, u->chg_hot_cc_ua);
		} else if (u->chg_hot && u->npdos) {
			/* PD stepped down to 5 V: at most stock's nv_charge_power */
			ilim = min(ilim, u->dcp_ua);
		}
		/* the charger's least is 100 mA: as close to off as it goes */
		cc = max(cc, CHG_MIN_UA);
	}

	if (ilim == u->ilim_ua && cc == u->cc_ua)
		return;
	if (!max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, ilim))
		u->ilim_ua = ilim;
	if (!max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, cc))
		u->cc_ua = cc;
	dev_info(u->dev, "charger: input %d mA, charge %d mA\n", u->ilim_ua / 1000, u->cc_ua / 1000);
}

#define ROLE_WAIT_MS			60000

/* host or device for the USB controller; the switch may register after us */
static void max77705_usbc_set_role(struct max77705_usbc *u, bool host)
{
	enum usb_role role = host ? USB_ROLE_HOST : USB_ROLE_DEVICE;
	struct usb_role_switch *sw;
	int ret;

	if (!u->role_sw && u->conn) {
		sw = fwnode_usb_role_switch_get(u->conn);
		if (IS_ERR_OR_NULL(sw) &&
		    (PTR_ERR(sw) != -EPROBE_DEFER || time_after(jiffies, u->role_until))) {
			dev_info(u->dev, "no USB role switch (%d): the controller keeps its mode\n",
				 PTR_ERR_OR_ZERO(sw));
			sw = NULL;
		}
		if (!IS_ERR(sw)) {
			u->role_sw = sw;
			fwnode_handle_put(u->conn);
			u->conn = NULL;
		}
	}
	if (!u->role_sw || role == u->role)
		return;
	ret = usb_role_switch_set_role(u->role_sw, role);
	if (ret) {
		dev_warn(u->dev, "USB role %s: %d\n", usb_role_string(role), ret);
		return;
	}
	u->role = role;
	dev_info(u->dev, "USB data role: %s\n", usb_role_string(role));
}

/*
 * DisplayPort alternate mode, as on the Galaxy S10e (stock
 * max77705_alternate.c). As a DFP sink (a dock with its own charger that
 * gave up the host role) the firmware does not start discovery, and the
 * driver sends Discover Identity; otherwise the firmware runs it. Discover
 * SVIDs and Discover Modes follow in the firmware, which raises VDM_INT as
 * each answer arrives; the driver reads them with GET_VDM_RESP, sends Enter
 * Mode and, once the partner reports a connected UFP_D, Configure. Status
 * Update and Attention carry HPD.
 */
static BLOCKING_NOTIFIER_HEAD(max77705_dp_chain);
static unsigned long max77705_dp_state;

int max77705_dp_register_notifier(struct notifier_block *nb)
{
	int ret = blocking_notifier_chain_register(&max77705_dp_chain, nb);

	if (!ret)
		nb->notifier_call(nb, READ_ONCE(max77705_dp_state), NULL);
	return ret;
}
EXPORT_SYMBOL_GPL(max77705_dp_register_notifier);

void max77705_dp_unregister_notifier(struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&max77705_dp_chain, nb);
}
EXPORT_SYMBOL_GPL(max77705_dp_unregister_notifier);

static bool max77705_usbc_dp_four(u8 pin)
{
	return pin & (BIT(DP_PIN_ASSIGN_C) | BIT(DP_PIN_ASSIGN_E));
}

static void max77705_usbc_dp_notify(struct max77705_usbc *u, bool irq)
{
	unsigned long state = (u->dp_configured ? MAX77705_DP_CONFIGURED : 0) |
			      (u->dp_hpd ? MAX77705_DP_HPD : 0) |
			      (max77705_usbc_dp_four(u->dp_pin) ? MAX77705_DP_FOUR_LANES : 0);

	if (state == max77705_dp_state && !irq)
		return;
	WRITE_ONCE(max77705_dp_state, state);
	/* the DP driver's callback only queues its work */
	blocking_notifier_call_chain(&max77705_dp_chain,
				     state | (irq ? MAX77705_DP_HPD_IRQ : 0), NULL);
}

static void max77705_usbc_dp_reset(struct max77705_usbc *u)
{
	if (u->dp_svid)
		dev_info(u->dev, "DisplayPort: partner gone\n");
	u->dp_pd = 0;
	u->dp_vdm = 0;
	u->dp_discover_sent = false;
	u->dp_svid = false;
	u->dp_entered = false;
	u->dp_configured = false;
	u->dp_hpd = false;
	u->dp_pins = 0;
	u->dp_pin = 0;
	max77705_usbc_dp_notify(u, false);
}

static int max77705_usbc_vdm_req(struct max77705_usbc *u, u32 hdr, int nr_vdo, u32 vdo)
{
	u8 buf[9], resp[9];
	int ret;

	buf[0] = VDM_REQ_BYTE(1 + nr_vdo);
	put_unaligned_le32(hdr, &buf[1]);
	if (nr_vdo)
		put_unaligned_le32(vdo, &buf[5]);
	ret = max77705_usbc_opcode(u, OP_SET_VDM_REQ, buf, 5 + 4 * nr_vdo, resp, 8);
	if (ret)
		dev_warn(u->dev, "VDM request %08x: %d\n", hdr, ret);
	u->dp_until = jiffies + msecs_to_jiffies(DP_EXCHANGE_MS);
	return ret;
}

/* the selector's answer in r[0..VDM_RESP_LEN-1], r[0] = the selector */
static int max77705_usbc_get_vdm(struct max77705_usbc *u, u8 id, u8 *r)
{
	u8 buf[VDM_RESP_LEN + 1];
	int ret;

	ret = max77705_usbc_opcode(u, OP_GET_VDM_RESP, &id, 1, buf, VDM_RESP_LEN);
	if (ret)
		return ret;
	memcpy(r, &buf[1], VDM_RESP_LEN);
	dev_dbg(u->dev, "VDM %02x: %*ph\n", id, VDM_RESP_LEN, r);
	if (r[0] != id)
		return -EIO;
	/* the firmware passes the partner's NAKs on too (alternate.c:703-706) */
	if (PD_VDO_CMDT(get_unaligned_le32(&r[VDM_RESP_HDR])) == CMDT_RSP_NAK) {
		dev_info(u->dev, "VDM %02x: NAK\n", id);
		return -EAGAIN;
	}
	return 0;
}

static u32 max77705_vdo(const u8 *r, int i)
{
	return get_unaligned_le32(&r[VDM_RESP_VDO + 4 * i]);
}

/*
 * Four lanes (C, E) take the SuperSpeed pair too, and a dock's USB 3 falls
 * back to USB 2. D keeps that pair for USB 3 and gives the DisplayPort two
 * lanes: at HBR2 that is still 3840x2160 at 30 Hz or 2560x1440 at 60 Hz, and
 * many HDMI hubs' converters take no more than two lanes anyway. So D comes
 * first wherever a partner offers it, unless dp_four_lanes is set.
 */
static u8 max77705_usbc_dp_pick_pin(u8 pins)
{
	static const u8 four[] = { DP_PIN_ASSIGN_C, DP_PIN_ASSIGN_E, DP_PIN_ASSIGN_D };
	static const u8 two[] = { DP_PIN_ASSIGN_D, DP_PIN_ASSIGN_C, DP_PIN_ASSIGN_E };
	const u8 *order = READ_ONCE(dp_four_lanes) ? four : two;
	int i;

	for (i = 0; i < ARRAY_SIZE(four); i++)
		if (pins & BIT(order[i]))
			return BIT(order[i]);
	return 0;
}

static void max77705_usbc_dp_status(struct max77705_usbc *u, u32 status, const char *what)
{
	bool hpd = status & DP_STATUS_HPD_STATE;

	if (!u->dp_svid)
		return;
	dev_dbg(u->dev, "DisplayPort %s %08x\n", what, status);

	if ((status & DP_STATUS_CON_UFP_D) && !u->dp_pin) {
		u->dp_pin = max77705_usbc_dp_pick_pin(u->dp_pins);
		if (!u->dp_pin) {
			dev_warn(u->dev, "DisplayPort: no usable pin assignment in %02x\n",
				 u->dp_pins);
			return;
		}
		dev_info(u->dev, "DisplayPort: configuring pin assignment %c%s\n",
			 'A' + __ffs(u->dp_pin),
			 status & DP_STATUS_PREFER_MULTI_FUNC ? " (partner prefers USB 3 too)" : "");
		max77705_usbc_vdm_req(u, VDM_REQ_DP_CONFIG, 1, DP_CONF_UFP_D | (u->dp_pin << 8));
	}

	if (hpd != u->dp_hpd || (status & DP_STATUS_IRQ_HPD)) {
		dev_info(u->dev, "DisplayPort: HPD %s%s\n", hpd ? "high" : "low",
			 (status & DP_STATUS_IRQ_HPD) ? " (IRQ)" : "");
		u->dp_hpd = hpd;
		max77705_usbc_dp_notify(u, status & DP_STATUS_IRQ_HPD);
	}
}

static void max77705_usbc_vdm(struct max77705_usbc *u, u8 id)
{
	u8 r[VDM_RESP_LEN];
	u32 cap;
	int i;

	if (max77705_usbc_get_vdm(u, id, r))
		return;

	switch (id) {
	case VDM_ID_IDENTITY:
		dev_info(u->dev, "partner identity %04x:%04x\n", max77705_vdo(r, 0) & 0xffff,
			 max77705_vdo(r, 2) >> 16);
		break;
	case VDM_ID_SVIDS:
		/* SVIDs two to a VDO, high half first, up to a zero */
		for (i = 0; i < 2 * 5 && !u->dp_svid; i++) {
			u16 svid = max77705_vdo(r, i / 2) >> (i & 1 ? 0 : 16);

			if (!svid)
				break;
			u->dp_svid = svid == USB_TYPEC_DP_SID;
		}
		dev_info(u->dev, "partner SVIDs %*ph: DisplayPort %s\n", 8, &r[VDM_RESP_VDO],
			 u->dp_svid ? "yes" : "no");
		break;
	case VDM_ID_MODES:
		if (!u->dp_svid ||
		    PD_VDO_VID(get_unaligned_le32(&r[VDM_RESP_HDR])) != USB_TYPEC_DP_SID)
			break;
		cap = max77705_vdo(r, 0);
		/* the partner's UFP_D pins, as typec/altmodes/displayport.c reads them */
		if (cap & DP_CAP_UFP_D)
			u->dp_pins = DP_CAP_PIN_ASSIGN_UFP_D(cap);
		dev_info(u->dev, "DisplayPort mode %08x: pin assignments %02x\n", cap, u->dp_pins);
		if (u->dp_pins && !u->dp_entered)
			max77705_usbc_vdm_req(u, VDM_REQ_ENTER_DP, 0, 0);
		break;
	case VDM_ID_ENTER:
		if (PD_VDO_VID(get_unaligned_le32(&r[VDM_RESP_HDR])) != USB_TYPEC_DP_SID)
			break;
		u->dp_entered = true;
		dev_info(u->dev, "DisplayPort mode entered\n");
		break;
	case VDM_ID_DP_STATUS:
		max77705_usbc_dp_status(u, max77705_vdo(r, 0), "status");
		break;
	case VDM_ID_ATTENTION:
		max77705_usbc_dp_status(u, max77705_vdo(r, 0), "attention");
		break;
	case VDM_ID_DP_CONFIGURE:
		if (!u->dp_pin)
			break;
		u->dp_configured = true;
		dev_info(u->dev, "DisplayPort configured, pin assignment %c, %d lanes\n",
			 'A' + __ffs(u->dp_pin), max77705_usbc_dp_four(u->dp_pin) ? 4 : 2);
		max77705_usbc_dp_notify(u, false);
		break;
	}
}

/* in the order the exchange runs, as alternate.c:870-921 reads them */
static void max77705_usbc_vdm_events(struct max77705_usbc *u, u8 vdm, u8 pd)
{
	if (vdm & VDM_INT_DISCOVER_ID)
		max77705_usbc_vdm(u, VDM_ID_IDENTITY);
	if (vdm & VDM_INT_DISCOVER_SVIDS)
		max77705_usbc_vdm(u, VDM_ID_SVIDS);
	if (vdm & VDM_INT_DISCOVER_MODES)
		max77705_usbc_vdm(u, VDM_ID_MODES);
	if (vdm & VDM_INT_ENTER_MODE)
		max77705_usbc_vdm(u, VDM_ID_ENTER);
	if (pd & PD_INT_DP_STATUS)
		max77705_usbc_vdm(u, VDM_ID_DP_STATUS);
	if (pd & PD_INT_DP_CONFIGURE)
		max77705_usbc_vdm(u, VDM_ID_DP_CONFIGURE);
	if (pd & PD_INT_DP_ATTENTION)
		max77705_usbc_vdm(u, VDM_ID_ATTENTION);
}

/* once dp_altmode is set: the firmware's alternate mode, and the VDM interrupts on */
static int max77705_usbc_dp_setup(struct max77705_usbc *u)
{
	bool unmask = u->irq > 0 || READ_ONCE(dp_unmask_vdm);
	u8 mode = ALTMODE_SRC_VDM, resp[2];
	unsigned int old;
	int ret;

	ret = regmap_read(u->regmap, MAX77705_USBC_VDM_INT_M, &old);
	if (!ret && unmask && old != VDM_INT_M_DP) {
		ret = regmap_write(u->regmap, MAX77705_USBC_VDM_INT_M, VDM_INT_M_DP);
		if (!ret && u->dp_vdm_mask < 0)
			u->dp_vdm_mask = old;
	}
	if (!ret)
		ret = max77705_usbc_opcode(u, OP_SET_ALTMODE, &mode, 1, resp, 1);
	if (ret) {
		dev_warn_ratelimited(u->dev, "DisplayPort alt mode setup: %d\n", ret);
		return ret;
	}
	u->dp_init = true;
	if (!u->dp_said || (unmask && old != VDM_INT_M_DP))
		dev_info(u->dev, "DisplayPort alt mode on (VDM_INT_M %#04x%s)\n", old,
			 unmask && old != VDM_INT_M_DP ? ", now unmasked" : "");
	u->dp_said = true;
	return 0;
}

/* dp_altmode cleared: VDM_INT_M back as setup found it */
static void max77705_usbc_dp_off(struct max77705_usbc *u)
{
	if (u->dp_svid || u->dp_pins || u->dp_discover_sent)
		max77705_usbc_dp_reset(u);
	u->dp_pd = 0;
	u->dp_vdm = 0;
	if (!u->dp_init && u->dp_vdm_mask < 0)
		return;
	u->dp_init = false;
	if (u->dp_vdm_mask >= 0 &&
	    !regmap_write(u->regmap, MAX77705_USBC_VDM_INT_M, u->dp_vdm_mask)) {
		dev_info(u->dev, "DisplayPort alt mode off: VDM_INT_M %#04x again\n",
			 u->dp_vdm_mask);
		u->dp_vdm_mask = -1;
	}
}

/* Each update, with the CC state it read: the alternate mode's next step. */
static void max77705_usbc_dp(struct max77705_usbc *u)
{
	bool attached = u->ccstat == CCSTAT_SINK || u->ccstat == CCSTAT_SOURCE;
	bool event = u->event;
	u8 ints[4], vdm, pd;
	int i;

	if (!READ_ONCE(dp_altmode)) {
		/* off again: forget the partner; the firmware keeps what it entered */
		max77705_usbc_dp_off(u);
		return;
	}
	/*
	 * A new partner: SET_ALTERNATEMODE again (and VDM_INT unmasked again, which an MCU reset would have masked).
	 * The firmware does not keep it from one partner to the next: sent at boot with a PC on the port, a hub
	 * plugged in later had no answer to Discover Identity until it was sent again.
	 */
	if (attached && !u->dp_attached)
		u->dp_init = false;
	u->dp_attached = attached;
	if (!u->dp_init && max77705_usbc_dp_setup(u))
		return;
	/*
	 * Polled: the DP and VDM bits since the last look (an opcode may have
	 * read some). The others are levels the update reads anyway: they do
	 * not make the next update come sooner.
	 */
	if (u->irq <= 0) {
		if (max77705_usbc_read_ints(u, ints))
			return;
		u->event = event;
	}
	if (!attached) {
		if (u->dp_svid || u->dp_discover_sent || u->dp_pins)
			max77705_usbc_dp_reset(u);
		u->dp_pd = 0;
		u->dp_vdm = 0;
		return;
	}

	/* as a DFP sink the firmware does not start discovery (pd.c:1328-1331) */
	if (u->ccstat == CCSTAT_SINK && (u->pd1 & PD1_PSRDY) && (u->pd1 & PD1_DFP) &&
	    !u->dp_discover_sent && !u->dp_entered) {
		/*
		 * And again once the contract is up, the order that always worked: the one sent at the attach may
		 * have gone before the source's capabilities, or before a power role swap.
		 */
		if (max77705_usbc_dp_setup(u))
			return;
		u->dp_discover_sent = true;
		max77705_usbc_vdm_req(u, VDM_REQ_IDENTITY, 0, 0);
	}

	/* the answers to these raise more bits: a few rounds, the rest next time */
	for (i = 0; i < 4 && (u->dp_pd || u->dp_vdm); i++) {
		vdm = u->dp_vdm;
		pd = u->dp_pd;
		u->dp_vdm = 0;
		u->dp_pd = 0;
		u->dp_until = jiffies + msecs_to_jiffies(DP_EXCHANGE_MS);
		max77705_usbc_vdm_events(u, vdm, pd);
	}
}

/*
 * Polled: the next look soon while an exchange runs, 0 = no hurry. Once
 * configured, HPD changes wait for the next poll: the DisplayPort driver
 * watches the link itself.
 */
static unsigned long max77705_usbc_dp_next(struct max77705_usbc *u)
{
	if (!READ_ONCE(dp_altmode) || u->irq > 0 || u->dp_configured || !u->dp_attached)
		return 0;
	if ((u->dp_discover_sent || u->dp_svid || u->dp_pd || u->dp_vdm) &&
	    time_before(jiffies, u->dp_until))
		return DP_FIND_MS;
	return 0;
}

static int max77705_usbc_update(struct max77705_usbc *u)
{
	bool online, was_online = u->online;
	enum power_supply_usb_type type;
	unsigned int mv = 5000, ma, contract_mv = 5000;
	u8 st[ST_LEN], chgtyp, cci, ccstat;
	int src_cc = 0;
	char why[sizeof(u->why)];
	int ret;

	ret = regmap_bulk_read(u->regmap, MAX77705_USBC_STATUS1, st, sizeof(st));
	if (ret) {
		dev_warn_ratelimited(u->dev, "status read: %d\n", ret);
		return ret;
	}
	chgtyp = FIELD_GET(BC_CHGTYP, st[ST_BC]);
	cci = FIELD_GET(CC0_ISTAT, st[ST_CC0]);
	ccstat = FIELD_GET(CC0_STAT, st[ST_CC0]);
	u->ccstat = ccstat;
	u->pd1 = st[ST_PD1];

	/* VBUS from a source; as a source ourselves we are not supplied */
	online = (st[ST_BC] & BC_VBUSDET) && ccstat != CCSTAT_SOURCE;
	{
		bool host = ccstat == CCSTAT_SOURCE;

		/* A negotiated PD data-role swap is independent of power role. */
		if ((ccstat == CCSTAT_SINK || ccstat == CCSTAT_SOURCE) &&
		    (st[ST_PD1] & PD1_PSRDY))
			host = !!(st[ST_PD1] & PD1_DFP);

		max77705_usbc_set_role(u, host);
	}
	if (ccstat == CCSTAT_SOURCE)
		max77705_usbc_dpdm(u, CONTROL1_COM_USB);
	else if (online)
		max77705_usbc_dpdm(u, chgtyp == CHGTYP_DCP ? CONTROL1_COM_OPEN : CONTROL1_COM_USB);
	else
		u->dpdm = 0;	/* the MCU may drop it with VBUS: written again on the next */
	if (!online) {
		u->npdos = 0;
		u->sel = 0;
		u->requested = false;
		u->online = false;
		u->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		u->mv = 0;
		u->max_ma = 0;
		u->src_cc_ua = 0;
		u->contract_mv = 0;
		if (was_online) {
			dev_info(u->dev, "source gone\n");
			u->why[0] = 0;
			power_supply_changed(u->psy);
		}
		max77705_usbc_apply(u);
		return 0;
	}

	if (ccstat == CCSTAT_SINK && (st[ST_PD1] & PD1_PSRDY)) {
		ret = max77705_usbc_read_srccap(u);
		if (ret || !u->sel) {
			/* Contract state is uncertain: stay well below the sink power cap. */
			ma = 500;
			type = POWER_SUPPLY_USB_TYPE_PD;
			snprintf(why, sizeof(why), "PD contract pending");
			u->recheck = true;
		} else {
			unsigned int best = max77705_usbc_best_pdo(u);
		u32 pdo = u->pdos[u->sel - 1];

		if (pdo_type(pdo) == PDO_TYPE_FIXED) {
			mv = pdo_fixed_voltage(pdo);
			ma = max77705_usbc_pdo_ma(u, pdo);
		} else {
			/* an APDO we never asked for: assume the PD floor */
			ma = 1500;
		}
		if (best)
			contract_mv = pdo_fixed_voltage(u->pdos[best - 1]);
		type = pdo_type(pdo) == PDO_TYPE_APDO &&
		       pdo_apdo_type(pdo) == APDO_TYPE_PPS ?
			       POWER_SUPPLY_USB_TYPE_PD_PPS : POWER_SUPPLY_USB_TYPE_PD;
		snprintf(why, sizeof(why), "PD %u mV %u mA (PDO %u of %u)", mv,
			 pdo_type(pdo) == PDO_TYPE_FIXED ? pdo_max_current(pdo) : 0,
			 u->sel, u->npdos);

		if (best && best != u->sel) {
			u32 bpdo = u->pdos[best - 1];

			/* Retain this cap on every poll until the selected PDO changes. */
			ma = min(ma, max77705_usbc_pdo_ma(u, bpdo));
			if (!u->requested) {
				u8 num = best, res = 0xff, resp[2];

				u->requested = true;
				/*
				 * Lower the input limit before asking for the PDO:
				 * the charger must not draw the old current at the
				 * new voltage while the source changes its contract.
				 */
				u->online = true;
				u->max_ma = ma;
				u->mv = mv;
				u->src_cc_ua = src_cc;
				max77705_usbc_apply(u);
				if (!max77705_usbc_opcode(u, OP_SRCCAP_REQUEST, &num, 1, resp, 1))
					res = resp[1];
				dev_info(u->dev, "asked for PDO %u (%u mV %u mA): %s\n", best,
					 pdo_fixed_voltage(bpdo), pdo_max_current(bpdo),
					 res == 0 ? "sent" : res == 0xfe ? "SinkTxNg" :
					 res == 0xff ? "not ready" : "error");
				if (res)
					u->requested = false;
				else
					u->recheck = true;
			}
		} else {
			u->requested = false;
		}
		}
	} else if (cci == CCI_3_0A || cci == CCI_1_5A) {
		ma = cci == CCI_3_0A ? 3000 : 1500;
		/* with stock charge currents named, Rp 1.5 A charges at its input (RP2) */
		if (cci == CCI_1_5A && u->bc12_cc_ua[CHGTYP_DCP])
			src_cc = 1500000;
		type = POWER_SUPPLY_USB_TYPE_C;
		snprintf(why, sizeof(why), "Type-C Rp %s A", cci == CCI_3_0A ? "3.0" : "1.5");
	} else {
		switch (chgtyp) {
		case CHGTYP_DCP:
			ma = u->dcp_ua / 1000;
			type = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		case CHGTYP_CDP:
			ma = u->cdp_ua / 1000;
			type = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		default:
			ma = u->sdp_ua / 1000;
			type = chgtyp == CHGTYP_SDP ? POWER_SUPPLY_USB_TYPE_SDP :
						      POWER_SUPPLY_USB_TYPE_UNKNOWN;
			break;
		}
		snprintf(why, sizeof(why), "BC1.2 %s",
			 (const char *[]){ "none", "SDP", "CDP", "DCP" }[chgtyp]);
		src_cc = u->bc12_cc_ua[chgtyp];
	}

	u->online = true;
	u->contract_mv = contract_mv;
	if (u->usb_type != type || u->mv != mv || u->max_ma != ma || !was_online ||
	    strcmp(u->why, why)) {
		u->usb_type = type;
		u->mv = mv;
		u->max_ma = ma;
		u->src_cc_ua = src_cc;
		strscpy(u->why, why);
		dev_info(u->dev, "%s: may draw %u mA at %u mV\n", why, ma, mv);
		power_supply_changed(u->psy);
	}
	max77705_usbc_apply(u);
	return 0;
}

static void max77705_usbc_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(to_delayed_work(work),
					       struct max77705_usbc, work);
	unsigned long next;
	int ret;

	mutex_lock(&u->lock);
	u->event = false;
	ret = max77705_usbc_update(u);
	if (!ret)
		max77705_usbc_dp(u);
	next = u->irq > 0 ? (u->online ? TEMP_POLL_MS : 0) : POLL_MS;
	if (ret)
		next = POLL_MS;
	if (max77705_usbc_dp_next(u))
		next = min_t(unsigned long, next ?: POLL_MS, max77705_usbc_dp_next(u));
	/*
	 * The USB controller's role switch, not registered yet; or D+/D-,
	 * which USB data needs on each plug, interrupt or not.
	 */
	if (u->conn || u->dpdm_switch)
		next = min_t(unsigned long, next ?: POLL_MS, POLL_MS);
	/*
	 * Built in, this probes before the ADC and its thermal zones: look for
	 * the battery temperature again soon rather than at the next poll.
	 */
	if (u->online && !u->temp_src &&
	    time_before(jiffies, u->probed + msecs_to_jiffies(TEMP_WAIT_MS)))
		next = min_t(unsigned long, next ?: POLL_MS, POLL_MS);
	if (u->recheck) {
		u->recheck = false;
		next = RECHECK_MS;
	} else if (u->event) {
		next = EVENT_MS;
	}
	mutex_unlock(&u->lock);

	if (next)
		queue_delayed_work(system_freezable_power_efficient_wq, &u->work,
				   msecs_to_jiffies(next));
}

static irqreturn_t max77705_usbc_irq(int irq, void *data)
{
	struct max77705_usbc *u = data;
	bool event;
	u8 ints[4];
	int ret;

	/*
	 * An opcode's answer (APCmdResI) raises the interrupt too: the opcode
	 * has read it by the time the lock is free, and it is not an event.
	 * An update for it would read the source caps with an opcode again.
	 */
	mutex_lock(&u->lock);
	ret = max77705_usbc_read_ints(u, ints);
	event = ret || u->event;
	mutex_unlock(&u->lock);
	if (event)
		mod_delayed_work(system_freezable_power_efficient_wq, &u->work, 0);
	return IRQ_HANDLED;
}

static const enum power_supply_property max77705_usbc_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int max77705_usbc_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct max77705_usbc *u = power_supply_get_drvdata(psy);

	mutex_lock(&u->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = u->online;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = u->usb_type;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = u->mv * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = u->contract_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = u->max_ma * 1000;
		break;
	default:
		mutex_unlock(&u->lock);
		return -EINVAL;
	}
	mutex_unlock(&u->lock);
	return 0;
}

static const struct power_supply_desc max77705_usbc_psy_desc = {
	.name = "max77705-usbc",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) | BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) | BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = max77705_usbc_props,
	.num_properties = ARRAY_SIZE(max77705_usbc_props),
	.get_property = max77705_usbc_get_property,
};

/* Sink limits from the usb-c-connector child, if there is one. */
static void max77705_usbc_parse_connector(struct max77705_usbc *u)
{
	struct fwnode_handle *conn;
	u32 pdos[PDO_MAX_OBJECTS], uw;
	int n, i;

	u->max_mv = 9000;
	u->max_mw = 15000;

	conn = device_get_named_child_node(u->dev, "connector");
	if (!conn)
		return;
	if (!fwnode_property_read_u32(conn, "op-sink-microwatt", &uw))
		u->max_mw = uw / 1000;
	n = fwnode_property_count_u32(conn, "sink-pdos");
	if (n > 0 && n <= PDO_MAX_OBJECTS &&
	    !fwnode_property_read_u32_array(conn, "sink-pdos", pdos, n)) {
		u->max_mv = 0;
		for (i = 0; i < n; i++)
			if (pdo_type(pdos[i]) == PDO_TYPE_FIXED)
				u->max_mv = max(u->max_mv, pdo_fixed_voltage(pdos[i]));
		if (!u->max_mv)
			u->max_mv = 5000;
	}
	fwnode_handle_put(conn);
}

/*
 * The board's stock limits, where they differ from the S20 FE's:
 *   maxim,charge-current-microamp = <at 5 V, above 6 V>
 *   maxim,bc12-input-current-microamp = <SDP CDP DCP>
 *   maxim,bc12-charge-current-microamp = <SDP CDP DCP>: each port's own
 *	charge current at 5 V; with it, an Rp 1.5 A port charges at 1.5 A
 *   maxim,battery-temp-zones = <edge hyst limit>, ...: from edge (0.1 degC)
 *	on, charge at most limit uA (0: as little as the charger goes); the
 *	first edge is ignored, hyst is how far past an edge a laxer zone
 *	starts
 *   maxim,charger-temp-limit = <hot cool input charge>: the charger chip's
 *	thermistor (0.1 degC) and the currents above 5 V while it is hot
 *   maxim,usb-dpdm-switch: route D+/D- here
 */
static void max77705_usbc_parse_board(struct max77705_usbc *u)
{
	u32 v[3 * MAX_TABLE_ZONES];
	int n, i;

	u->cc_5v_ua = CC_5V_UA;
	u->cc_hv_ua = CC_HV_UA;
	u->sdp_ua = SDP_UA;
	u->cdp_ua = CDP_UA;
	u->dcp_ua = DCP_UA;

	if (!device_property_read_u32_array(u->dev, "maxim,charge-current-microamp", v, 2)) {
		u->cc_5v_ua = min_t(u32, v[0], CC_5V_UA);
		u->cc_hv_ua = min_t(u32, v[1], CC_HV_UA);
	}
	if (!device_property_read_u32_array(u->dev, "maxim,bc12-input-current-microamp", v, 3)) {
		u->sdp_ua = clamp_t(u32, v[0], CHGIN_MIN_UA, SDP_UA);
		u->cdp_ua = clamp_t(u32, v[1], CHGIN_MIN_UA, CDP_UA);
		u->dcp_ua = clamp_t(u32, v[2], CHGIN_MIN_UA, DCP_UA);
	}
	if (!device_property_read_u32_array(u->dev, "maxim,bc12-charge-current-microamp", v, 3)) {
		/* a port that is none of the three charges as an SDP */
		u->bc12_cc_ua[CHGTYP_NONE] = max_t(u32, v[0], CHG_MIN_UA);
		u->bc12_cc_ua[CHGTYP_SDP] = max_t(u32, v[0], CHG_MIN_UA);
		u->bc12_cc_ua[CHGTYP_CDP] = max_t(u32, v[1], CHG_MIN_UA);
		u->bc12_cc_ua[CHGTYP_DCP] = max_t(u32, v[2], CHG_MIN_UA);
	}

	n = device_property_count_u32(u->dev, "maxim,battery-temp-zones");
	if (n >= 6 && n % 3 == 0 && n <= ARRAY_SIZE(v) &&
	    !device_property_read_u32_array(u->dev, "maxim,battery-temp-zones", v, n)) {
		for (i = 0; i < n / 3; i++) {
			u->zone_edge[i] = (s32)v[3 * i];
			u->zone_hyst[i] = v[3 * i + 1];
			u->zone_limit[i] = v[3 * i + 2] ? min_t(u32, v[3 * i + 2], NO_LIMIT_UA) : 0;
			if (i && u->zone_edge[i] <= u->zone_edge[i - 1])
				break;
		}
		if (i == n / 3) {
			u->nzones = i;
			u->zone = -1;	/* found from the first temperature */
		} else {
			dev_warn(u->dev, "maxim,battery-temp-zones out of order: the S20 FE's zones\n");
		}
	}

	if (!device_property_read_u32_array(u->dev, "maxim,charger-temp-limit", v, 4) &&
	    (s32)v[1] < (s32)v[0]) {
		u->chg_hot_dc = v[0];
		u->chg_cool_dc = v[1];
		u->chg_hot_ilim_ua = clamp_t(u32, v[2], CHGIN_MIN_UA, CHGIN_MAX_UA);
		u->chg_hot_cc_ua = max_t(u32, v[3], CHG_MIN_UA);
	}

	u->dpdm_switch = device_property_read_bool(u->dev, "maxim,usb-dpdm-switch");
}

static void max77705_usbc_put_role(void *data)
{
	struct max77705_usbc *u = data;

	usb_role_switch_put(u->role_sw);
	fwnode_handle_put(u->conn);
}

static void max77705_usbc_restore(void *data)
{
	struct max77705_usbc *u = data;

	if (!u->charger)
		return;
	if (u->saved_ilim_ua >= 0)
		max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, u->saved_ilim_ua);
	if (u->saved_cc_ua >= 0)
		max77705_usbc_charger_set(u, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, u->saved_cc_ua);
	power_supply_put(u->charger);
}

static int max77705_usbc_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	struct max77705_usbc *u;
	unsigned int hw, fw;
	int ret;

	u = devm_kzalloc(dev, sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;
	u->dev = dev;
	u->probed = jiffies;
	u->zone = BAT_NORMAL;
	u->ilim_ua = -1;
	u->cc_ua = -1;
	u->dp_vdm_mask = -1;
	u->saved_ilim_ua = -1;
	u->saved_cc_ua = -1;
	ret = devm_mutex_init(dev, &u->lock);
	if (ret)
		return ret;

	u->regmap = devm_regmap_init_i2c(client, &max77705_usbc_regmap_config);
	if (IS_ERR(u->regmap))
		return PTR_ERR(u->regmap);
	ret = regmap_read(u->regmap, MAX77705_USBC_HW_REV, &hw);
	if (!ret)
		ret = regmap_read(u->regmap, MAX77705_USBC_FW_REV, &fw);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");

	max77705_usbc_parse_connector(u);
	/* the role switch is looked up from the first update on */
	u->conn = device_get_named_child_node(dev, "connector");
	u->role_until = jiffies + msecs_to_jiffies(ROLE_WAIT_MS);
	ret = devm_add_action_or_reset(dev, max77705_usbc_put_role, u);
	if (ret)
		return ret;

	max77705_usbc_parse_board(u);

	/*
	 * The charger; its settings come back on unbind. A board where this
	 * driver routes D+/D- does not wait for it: USB data needs the switch
	 * whether or not the charger is there, and the charger is looked up
	 * again on each update.
	 */
	max77705_usbc_get_charger(u);
	if (!u->charger && !u->dpdm_switch)
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for %s\n",
				     max77705_usbc_supplied_to[0]);
	ret = devm_add_action_or_reset(dev, max77705_usbc_restore, u);
	if (ret)
		return ret;

	cfg.drv_data = u;
	cfg.fwnode = dev_fwnode(dev);
	cfg.supplied_to = max77705_usbc_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(max77705_usbc_supplied_to);
	u->psy = devm_power_supply_register(dev, &max77705_usbc_psy_desc, &cfg);
	if (IS_ERR(u->psy))
		return dev_err_probe(dev, PTR_ERR(u->psy), "power supply\n");

	ret = devm_delayed_work_autocancel(dev, &u->work, max77705_usbc_work);
	if (ret)
		return ret;

	u->irq = client->irq;
	if (u->irq > 0) {
		ret = devm_request_threaded_irq(dev, u->irq, NULL, max77705_usbc_irq,
						IRQF_ONESHOT, dev_name(dev), u);
		if (ret)
			return dev_err_probe(dev, ret, "irq %d\n", u->irq);
	}

	dev_info(dev, "hw %#04x fw %#04x, sink up to %u mV / %u mW, %s\n", hw, fw,
		 u->max_mv, u->max_mw, u->irq > 0 ? "interrupt" : "polled");
	queue_delayed_work(system_freezable_power_efficient_wq, &u->work, 0);
	return 0;
}

static const struct of_device_id max77705_usbc_of_match[] = {
	{ .compatible = "maxim,max77705-usbc" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77705_usbc_of_match);

static const struct i2c_device_id max77705_usbc_id[] = {
	{ "max77705-usbc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77705_usbc_id);

static struct i2c_driver max77705_usbc_driver = {
	.driver = {
		.name = "max77705-usbc",
		.of_match_table = max77705_usbc_of_match,
	},
	.probe = max77705_usbc_probe,
	.id_table = max77705_usbc_id,
};
module_i2c_driver(max77705_usbc_driver);

MODULE_DESCRIPTION("Maxim MAX77705 USB Type-C / PD sink power");
MODULE_LICENSE("GPL");
