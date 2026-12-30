// SPDX-License-Identifier: GPL-2.0
/*
 * From SheroAbi's galaxy-s9plus-mainline-linux (src/soc/s9p-clkgate.c,
 * commit 7bf3313, GPL-2.0), changed for the Galaxy S9 in VibeOS: the late
 * gates after the PLLs (2026-12-24) and the boot's writes replayed after a
 * system sleep (2026-12-26), the replay's count returned (2026-12-26). The
 * Galaxy S9 (starlte) uses it for
 * the MAX77705's bus, USI_CMGP03 (hsi2c@14360000), until there is a 9810 CMU
 * driver; the device tree lists the registers.
 *
 * Clock gates the S9+ port has to open by hand.
 *
 * There is no clock driver for the Exynos 9810 in mainline. Most of what this
 * kernel uses is left running by sboot and TWRP, but Samsung's I2C driver
 * gates its clock after every transfer and TWRP shuts the peripherals down
 * before rebooting, so the HSI2C controllers arrive without a clock and every
 * transfer times out. The CMU gate registers are plain MMIO: bit 20 selects
 * manual control, bit 21 is the clock value. Addresses come from the vendor
 * kernel's cmucal-sfr tables and are listed in the device tree so nothing
 * here is board-specific.
 *
 * The lists, all optional, in the order they are done:
 *   s9p,dump-registers   <addr>         read and logged, never written
 *   s9p,gate-registers   <addr>         set MANUAL|CG_VAL
 *   s9p,set-registers    <addr value>   written as-is
 *   s9p,clear-registers  <addr bits>    masked out
 *   s9p,or-registers     <addr bits>    OR-ed in
 *   s9p,pll-enable       <addr>         a PLL_CON0 enabled and selected
 *   s9p,late-gate-registers <addr>      set MANUAL|CG_VAL after the PLLs, for
 *                                       a block clocked from one of them
 *                                       (CHUB from PLL_SHARED2): only if
 *                                       s9p,late-gate-pll <addr> is locked and
 *                                       s9p,late-gate-power <addr bits>, the
 *                                       block's power domain status, has all
 *                                       its bits set; else none is touched,
 *                                       the nodes s9p,late-gate-users names
 *                                       are disabled before they probe and
 *                                       those s9p,late-gate-fallbacks names
 *                                       enabled (the same device another way)
 *
 * A system sleep that powers the blocks down (Exynos 9810 SYS_SLEEP) takes
 * all of this with it, the CMU gates, the SYSREG USI modes and the USI
 * controls being outside the sleep's own save tables. So every write is
 * kept, mapped, and s9p_clkgate_replay() does them again, in the same order,
 * from the sleep driver's syscore resume: the gates, the set and OR lists
 * (but the WDT1 page's entries, which its driver's own resume restores, and
 * the clear list, the PMU's, which keeps them), the PLLs, and the late gates
 * if their PLL and power are there again. It maps nothing and logs nothing,
 * and returns how many registers it wrote.
 */
#include <linux/delay.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/soc/samsung/s9p-clkgate.h>

#define CLK_GATE_MANUAL		BIT(20)
#define CLK_GATE_CG_VAL		BIT(21)
#define PLL_CON0_ENABLE		BIT(31)
#define PLL_CON0_STABLE		BIT(29)
#define PLL_CON0_MUX_SEL	BIT(4)

/* left alone by the replay: its driver restores it (see the header) */
#define S9P_WDT1_PAGE		0x10060000

enum s9p_op { S9P_GATE, S9P_SET, S9P_OR, S9P_PLL };

struct s9p_replay {
	void __iomem *reg;
	u32 val;
	u8 op;
};

/* the writes done at boot, kept mapped for s9p_clkgate_replay() */
static struct s9p_replay *s9p_replay;
static unsigned int s9p_replay_n, s9p_replay_max;
static void __iomem *s9p_late_pll, *s9p_late_power;
static u32 s9p_late_power_bits;
static void __iomem **s9p_late_reg;
static unsigned int s9p_late_n;

static void __init s9p_keep(u32 addr, u8 op, u32 val)
{
	void __iomem *reg;

	if (s9p_replay_n >= s9p_replay_max)
		return;
	reg = ioremap(addr, 4);
	if (!reg)
		return;
	s9p_replay[s9p_replay_n].reg = reg;
	s9p_replay[s9p_replay_n].op = op;
	s9p_replay[s9p_replay_n].val = val;
	s9p_replay_n++;
}

static void s9p_pll_on(void __iomem *reg)
{
	u32 val = readl(reg);
	int t;

	if (!(val & PLL_CON0_ENABLE))
		writel(val | PLL_CON0_ENABLE, reg);

	/* The enable bit can already be set while the PLL is still locking. */
	for (t = 0; t < 5000; t++) {
		val = readl(reg);
		if (val & PLL_CON0_STABLE)
			break;
		udelay(1);
	}
	if ((val & PLL_CON0_STABLE) && !(val & PLL_CON0_MUX_SEL))
		writel(val | PLL_CON0_MUX_SEL, reg);
}

/*
 * The boot's writes again, after a sleep that powered their blocks down: from
 * the sleep driver's syscore resume (interrupts off, one core), once its exit
 * sequence has run.
 */
unsigned int s9p_clkgate_replay(void)
{
	unsigned int i;

	for (i = 0; i < s9p_replay_n; i++) {
		struct s9p_replay *r = &s9p_replay[i];

		switch (r->op) {
		case S9P_GATE:
			writel(readl(r->reg) | CLK_GATE_MANUAL | CLK_GATE_CG_VAL,
			       r->reg);
			break;
		case S9P_SET:
			writel(r->val, r->reg);
			udelay(1);
			break;
		case S9P_OR:
			writel(readl(r->reg) | r->val, r->reg);
			break;
		case S9P_PLL:
			s9p_pll_on(r->reg);
			break;
		}
	}
	if (!s9p_late_n ||
	    (readl(s9p_late_pll) & (PLL_CON0_ENABLE | PLL_CON0_STABLE)) !=
	    (PLL_CON0_ENABLE | PLL_CON0_STABLE) ||
	    (s9p_late_power &&
	     (readl(s9p_late_power) & s9p_late_power_bits) != s9p_late_power_bits))
		return s9p_replay_n;
	for (i = 0; i < s9p_late_n; i++)
		writel(readl(s9p_late_reg[i]) | CLK_GATE_MANUAL | CLK_GATE_CG_VAL,
		       s9p_late_reg[i]);
	return s9p_replay_n + s9p_late_n;
}
EXPORT_SYMBOL_GPL(s9p_clkgate_replay);

static void __init s9p_open_gate(u32 addr)
{
	void __iomem *reg;
	u32 val;

	reg = ioremap(addr, 4);
	if (!reg)
		return;
	val = readl(reg);
	writel(val | CLK_GATE_MANUAL | CLK_GATE_CG_VAL, reg);
	pr_info("s9p-clkgate: %08x: %08x -> %08x\n", addr, val, readl(reg));
	iounmap(reg);
}

/* the register at addr has all of bits set; false when it cannot be read */
static bool __init s9p_bits_set(u32 addr, u32 bits)
{
	void __iomem *reg;
	u32 val;

	reg = ioremap(addr, 4);
	if (!reg)
		return false;
	val = readl(reg);
	iounmap(reg);
	return (val & bits) == bits;
}

/*
 * Skipped late gates: the devices behind them disabled, their fallbacks
 * enabled. This runs at postcore and the devicetree's platform devices are
 * made at arch_initcall_sync, so the ones disabled are never made and nothing
 * touches their registers.
 */
static void __init s9p_set_status(struct device_node *np, const char *list,
				  const char *status)
{
	struct device_node *node;
	int i = 0;

	while ((node = of_parse_phandle(np, list, i++))) {
		struct property *prop = kzalloc(sizeof(*prop), GFP_KERNEL);
		int ret;

		if (!prop) {
			pr_err("s9p-clkgate: cannot allocate status property for %pOF\n",
			       node);
			of_node_put(node);
			continue;
		}

		prop->name = "status";
		prop->value = (void *)status;
		prop->length = strlen(status) + 1;
		ret = of_update_property(node, prop);
		if (ret) {
			kfree(prop);
			pr_err("s9p-clkgate: cannot set %pOF status to %s: %d\n",
			       node, status, ret);
		}
		of_node_put(node);
	}
}

static void __init s9p_late_users_off(struct device_node *np)
{
	s9p_set_status(np, "s9p,late-gate-users", "disabled");
	s9p_set_status(np, "s9p,late-gate-fallbacks", "okay");
}

/*
 * The late gates: a block whose bus runs from a PLL that pll-enable may only
 * just have started (CHUB's, from PLL_SHARED2) gets its gates opened after it,
 * and only with that PLL locked and the block's power domain on. A register
 * of a block without its clock or its power does not answer, and the read
 * hangs the bus: then not one is touched, and the devices behind them are
 * disabled.
 */
static void __init s9p_late_gates(struct device_node *np)
{
	u32 pll, power[2];
	bool has_power;
	int i, n;

	if (!of_find_property(np, "s9p,late-gate-registers", NULL))
		return;

	n = of_property_count_u32_elems(np, "s9p,late-gate-registers");
	if (n <= 0) {
		pr_warn("s9p-clkgate: invalid late-gate register list\n");
		goto fallback;
	}

	if (of_property_read_u32(np, "s9p,late-gate-pll", &pll) ||
	    (pll & 3) ||
	    !s9p_bits_set(pll, PLL_CON0_ENABLE | PLL_CON0_STABLE)) {
		pr_warn("s9p-clkgate: late gates skipped: their PLL is not locked or accessible\n");
		goto fallback;
	}

	has_power = of_find_property(np, "s9p,late-gate-power", NULL);
	if (has_power &&
	    (of_property_read_u32_array(np, "s9p,late-gate-power", power, 2) ||
	     (power[0] & 3) || !s9p_bits_set(power[0], power[1]))) {
		pr_warn("s9p-clkgate: late gates skipped: their power domain is off or inaccessible\n");
		goto fallback;
	}

	s9p_late_reg = kcalloc(n, sizeof(*s9p_late_reg), GFP_KERNEL);
	if (!s9p_late_reg) {
		pr_warn("s9p-clkgate: late gates skipped: cannot allocate register list\n");
		goto fallback;
	}

	s9p_late_pll = ioremap(pll, 4);
	if (!s9p_late_pll)
		goto fail_map;

	if (has_power) {
		s9p_late_power = ioremap(power[0], 4);
		if (!s9p_late_power)
			goto fail_map;
		s9p_late_power_bits = power[1];
	}

	for (i = 0; i < n; i++) {
		u32 addr;

		if (of_property_read_u32_index(np, "s9p,late-gate-registers",
					       i, &addr) || (addr & 3))
			goto fail_map;
		s9p_late_reg[i] = ioremap(addr, 4);
		if (!s9p_late_reg[i])
			goto fail_map;
		s9p_late_n++;
	}

	/* Recheck the prerequisites after all mappings exist, before any write. */
	if ((readl(s9p_late_pll) & (PLL_CON0_ENABLE | PLL_CON0_STABLE)) !=
	    (PLL_CON0_ENABLE | PLL_CON0_STABLE) ||
	    (s9p_late_power &&
	     (readl(s9p_late_power) & s9p_late_power_bits) !=
	     s9p_late_power_bits))
		goto fail_map;

	for (i = 0; i < s9p_late_n; i++)
		writel(readl(s9p_late_reg[i]) | CLK_GATE_MANUAL | CLK_GATE_CG_VAL,
		       s9p_late_reg[i]);
	return;

fail_map:
	pr_warn("s9p-clkgate: late gates skipped: a required register could not be mapped or is no longer ready\n");
	while (s9p_late_n)
		iounmap(s9p_late_reg[--s9p_late_n]);
	kfree(s9p_late_reg);
	s9p_late_reg = NULL;
	if (s9p_late_power) {
		iounmap(s9p_late_power);
		s9p_late_power = NULL;
	}
	if (s9p_late_pll) {
		iounmap(s9p_late_pll);
		s9p_late_pll = NULL;
	}
	s9p_late_power_bits = 0;
fallback:
	s9p_late_users_off(np);
}

static int __init s9p_clkgate_init(void)
{
	struct device_node *np;
	int i, n;

	np = of_find_compatible_node(NULL, NULL, "s9p,clock-gates");
	if (!np)
		return 0;

	s9p_replay_max = max(of_property_count_u32_elems(np, "s9p,gate-registers"), 0) +
			 max(of_property_count_u32_elems(np, "s9p,set-registers"), 0) / 2 +
			 max(of_property_count_u32_elems(np, "s9p,or-registers"), 0) / 2 +
			 max(of_property_count_u32_elems(np, "s9p,pll-enable"), 0);
	s9p_replay = kcalloc(s9p_replay_max, sizeof(*s9p_replay), GFP_KERNEL);
	if (!s9p_replay)
		s9p_replay_max = 0;

	/* read-only and first: the state everything below inherits from TWRP */
	n = of_property_count_u32_elems(np, "s9p,dump-registers");
	for (i = 0; i < n; i++) {
		u32 addr;
		void __iomem *reg;

		if (of_property_read_u32_index(np, "s9p,dump-registers", i, &addr))
			break;
		reg = ioremap(addr, 4);
		if (!reg)
			continue;
		pr_info("s9p-clkgate: dump %08x = %08x\n", addr, readl(reg));
		iounmap(reg);
	}
	n = of_property_count_u32_elems(np, "s9p,gate-registers");
	for (i = 0; i < n; i++) {
		u32 addr;

		if (of_property_read_u32_index(np, "s9p,gate-registers", i,
					       &addr))
			break;
		s9p_open_gate(addr);
		s9p_keep(addr, S9P_GATE, 0);
	}

	/* <address value> pairs, written as-is: USI SW_CONF mode, USI_CON reset. */
	n = of_property_count_u32_elems(np, "s9p,set-registers");
	for (i = 0; i + 1 < n; i += 2) {
		u32 addr, val, old;
		void __iomem *reg;

		if (of_property_read_u32_index(np, "s9p,set-registers", i, &addr) ||
		    of_property_read_u32_index(np, "s9p,set-registers", i + 1, &val))
			break;
		reg = ioremap(addr, 4);
		if (!reg)
			continue;
		old = readl(reg);
		writel(val, reg);
		udelay(1);
		pr_info("s9p-clkgate: %08x = %08x (was %08x)\n", addr, val, old);
		iounmap(reg);
		if ((addr & ~0xfffU) != S9P_WDT1_PAGE)
			s9p_keep(addr, S9P_SET, val);
	}

	/*
	 * <address bits> pairs, masked out. The PMU's watchdog reset mask is
	 * the reason this exists: with the mask bit set, an expired cluster
	 * watchdog raises nothing at all, so a boot that wedges before the
	 * watchdog driver probes at 1.3 s hangs for ever -- measured, that is
	 * exactly what every second warm reboot out of Ubuntu did.
	 */
	n = of_property_count_u32_elems(np, "s9p,clear-registers");
	for (i = 0; i + 1 < n; i += 2) {
		u32 addr, bits, val;
		void __iomem *reg;

		if (of_property_read_u32_index(np, "s9p,clear-registers", i, &addr) ||
		    of_property_read_u32_index(np, "s9p,clear-registers", i + 1, &bits))
			break;
		reg = ioremap(addr, 4);
		if (!reg)
			continue;
		val = readl(reg);
		writel(val & ~bits, reg);
		pr_info("s9p-clkgate: %08x: %08x & ~%08x -> %08x\n", addr, val,
			bits, readl(reg));
		iounmap(reg);
	}

	/* <address bits> pairs, OR-ed in: PMU PHY controls and the like. */
	n = of_property_count_u32_elems(np, "s9p,or-registers");
	for (i = 0; i + 1 < n; i += 2) {
		u32 addr, bits, val;
		void __iomem *reg;

		if (of_property_read_u32_index(np, "s9p,or-registers", i, &addr) ||
		    of_property_read_u32_index(np, "s9p,or-registers", i + 1, &bits))
			break;
		reg = ioremap(addr, 4);
		if (!reg)
			continue;
		val = readl(reg);
		writel(val | bits, reg);
		pr_info("s9p-clkgate: %08x |= %08x: %08x -> %08x\n", addr, bits,
			val, readl(reg));
		iounmap(reg);
		s9p_keep(addr, S9P_OR, bits);
	}

	/*
	 * <address> list of PLL_CON0 registers: a PLL the previous kernel
	 * switched off on its way out is enabled again (bit 31), waited for
	 * (STABLE, bit 29) and its output selected (MUX_SEL, bit 4). The P/M/S
	 * dividers are left as the bootloader programmed them.
	 */
	n = of_property_count_u32_elems(np, "s9p,pll-enable");
	for (i = 0; i < n; i++) {
		u32 addr, val, old;
		void __iomem *reg;
		int t;

		if (of_property_read_u32_index(np, "s9p,pll-enable", i, &addr))
			break;
		reg = ioremap(addr, 4);
		if (!reg)
			continue;
		old = val = readl(reg);
		if (!(val & BIT(31)))
			writel(val | BIT(31), reg);
		/* Even an already-enabled PLL may still be acquiring lock. */
		for (t = 0; t < 5000; t++) {
			val = readl(reg);
			if (val & BIT(29))
				break;
			udelay(1);
		}
		if ((val & BIT(29)) && !(val & BIT(4)))
			writel(val | BIT(4), reg);
		pr_info("s9p-clkgate: pll %08x: %08x -> %08x (%s)\n", addr, old,
			readl(reg), (readl(reg) & BIT(29)) ? "locked" : "NOT LOCKED");
		iounmap(reg);
		s9p_keep(addr, S9P_PLL, 0);
	}

	s9p_late_gates(np);

	of_node_put(np);
	return 0;
}
postcore_initcall(s9p_clkgate_init);
