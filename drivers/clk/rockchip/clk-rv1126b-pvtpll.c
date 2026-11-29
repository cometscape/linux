// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip RV1126B CPU core PVTPLL clock
 *
 * The core PVTPLL is a ring oscillator placed in the CPU voltage domain. The
 * CRU can select its output as ARMCLK, and it is then the CPU clock. The
 * ring length sets the frequency at a given voltage, but the output also
 * follows the supply voltage, the temperature and how fast the silicon is,
 * so the ring length for a rate is only a nominal setting.
 *
 * The lengths below are the vendor's base table. The vendor kernel makes the
 * ring longer for faster chips, using a PVTM bin and per-chip OTP data that
 * this driver does not have. A longer ring gives a lower frequency, so the
 * base table runs a fast chip above its nominal rate. To avoid that, the
 * driver measures the ring, which reports its own average frequency
 * (GCK_CNT_AVG, in MHz). It approaches each rate from a longer ring and
 * stops at the shortest ring that reaches the nominal rate within 1/16, but
 * never goes shorter than the base length. The result for each rate is
 * cached. On an increase, cpufreq-dt sets the OPP voltage before it sets
 * the rate. On a decrease it sets the rate first, so a measurement taken
 * then runs at the higher, previous voltage: the ring is faster there, so
 * the length found errs long (slower, safe). It is kept provisionally and
 * measured again the next time the rate is reached from below. Each rate
 * is thus measured at most once per direction; later switches only
 * reprogram the ring. If the ring reads less than a quarter of the rate,
 * the measurement is treated as unusable: the long starting ring, which
 * runs below the rate, is kept and not cached.
 *
 * clk_get_rate() reports the nominal rate. The real CPU frequency is what
 * GCK_CNT_AVG reads.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/hw_bitfield.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/units.h>

#define PVTPLL_GCK_CFG		0x20
#define  PVTPLL_GCK_START	BIT(0)
#define  PVTPLL_GCK_EN		BIT(1)
#define  PVTPLL_GCK_MODE	BIT(5)
#define PVTPLL_GCK_LEN		0x24
#define  PVTPLL_RING_LEN	GENMASK(8, 0)
#define  PVTPLL_RING_SEL	GENMASK(12, 10)
#define PVTPLL_GCK_CNT_AVG	0x54

#define PVTPLL_LEN_MAX		0x1ff
/* Start this much longer than the base length; the most the vendor adds by bin */
#define PVTPLL_LEN_HEADROOM	24
#define PVTPLL_LEN_STEP		2
#define PVTPLL_MAX_STEPS	32
#define PVTPLL_SETTLE_US	2000

struct rv1126b_pvtpll_rate {
	unsigned long rate;
	u8 ring_sel;
	u16 length;
};

/* Highest rate first; every rate must also be in the CRU's rv1126b_cpuclk_rates */
static const struct rv1126b_pvtpll_rate rv1126b_core_pvtpll_rates[] = {
	{ 1608000000, 0, 30 },
	{ 1512000000, 0, 30 },
	{ 1416000000, 0, 34 },
	{ 1296000000, 0, 38 },
	{ 1200000000, 0, 38 },
	{ 1008000000, 0, 52 },
	{  816000000, 0, 84 },
};

#define PVTPLL_NUM_RATES	ARRAY_SIZE(rv1126b_core_pvtpll_rates)

struct rv1126b_pvtpll {
	struct clk_hw hw;
	struct device *dev;
	void __iomem *base;
	unsigned int cur;		/* index into rv1126b_core_pvtpll_rates */
	u16 cur_len;
	u16 tuned_len[PVTPLL_NUM_RATES];	/* 0: not measured yet */
	bool tuned_final[PVTPLL_NUM_RATES];	/* measured at its own voltage */
};

#define to_pvtpll(_hw) container_of(_hw, struct rv1126b_pvtpll, hw)

static void rv1126b_pvtpll_program(struct rv1126b_pvtpll *p, u8 ring_sel,
				   u16 len)
{
	writel_relaxed(FIELD_PREP_WM16(PVTPLL_RING_SEL, ring_sel),
		       p->base + PVTPLL_GCK_LEN);
	writel_relaxed(FIELD_PREP_WM16(PVTPLL_RING_LEN, len),
		       p->base + PVTPLL_GCK_LEN);
	writel_relaxed(FIELD_PREP_WM16(PVTPLL_GCK_EN, 1) |
		       FIELD_PREP_WM16(PVTPLL_GCK_MODE, 1),
		       p->base + PVTPLL_GCK_CFG);
	writel(FIELD_PREP_WM16(PVTPLL_GCK_START, 1), p->base + PVTPLL_GCK_CFG);
}

static u32 rv1126b_pvtpll_measure(struct rv1126b_pvtpll *p, u8 ring_sel,
				  u16 len)
{
	rv1126b_pvtpll_program(p, ring_sel, len);
	fsleep(PVTPLL_SETTLE_US);

	return readl(p->base + PVTPLL_GCK_CNT_AVG);
}

/*
 * Find the shortest ring length, but not shorter than the base length, that
 * does not run the ring more than 1/16 above @r->rate. The ring is left
 * programmed with that length, which is returned. If the measurement is
 * unusable, the ring is left at the long starting length, which runs below
 * the rate, and 0 is returned.
 */
static u16 rv1126b_pvtpll_tune(struct rv1126b_pvtpll *p,
			       const struct rv1126b_pvtpll_rate *r)
{
	u32 target = r->rate / HZ_PER_MHZ;
	u32 limit = target + target / 16;
	u16 len = min(r->length + PVTPLL_LEN_HEADROOM, PVTPLL_LEN_MAX);
	u32 mhz;
	int i;

	mhz = rv1126b_pvtpll_measure(p, r->ring_sel, len);
	if (mhz < target / 4) {
		/* Keep the long starting ring: the base length can run fast. */
		dev_warn_once(p->dev, "ring measures %u MHz, keeping length %u\n",
			      mhz, len);
		return 0;
	}

	if (mhz > limit) {
		/* Even the long starting ring is too fast: lengthen it */
		for (i = 0; i < PVTPLL_MAX_STEPS; i++) {
			if (mhz <= limit || len >= PVTPLL_LEN_MAX)
				break;
			len = min(len + PVTPLL_LEN_STEP, PVTPLL_LEN_MAX);
			mhz = rv1126b_pvtpll_measure(p, r->ring_sel, len);
		}
		if (mhz > limit)
			dev_warn(p->dev, "%lu Hz: ring still at %u MHz (length %u)\n",
				 r->rate, mhz, len);
		return len;
	}

	/* Shorten the ring until it reaches the nominal rate */
	for (i = 0; i < PVTPLL_MAX_STEPS; i++) {
		u16 next = max_t(u16, len - PVTPLL_LEN_STEP, r->length);

		if (mhz >= target || len <= r->length)
			break;

		mhz = rv1126b_pvtpll_measure(p, r->ring_sel, next);
		if (mhz > limit) {
			rv1126b_pvtpll_program(p, r->ring_sel, len);
			break;
		}
		len = next;
	}

	dev_dbg(p->dev, "%lu Hz: length %u (base %u), ring %u MHz\n",
		r->rate, len, r->length, mhz);

	return len;
}

static int rv1126b_pvtpll_find(unsigned long rate)
{
	int i;

	for (i = 0; i < PVTPLL_NUM_RATES; i++)
		if (rv1126b_core_pvtpll_rates[i].rate == rate)
			return i;

	return -EINVAL;
}

static unsigned long rv1126b_pvtpll_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	return rv1126b_core_pvtpll_rates[to_pvtpll(hw)->cur].rate;
}

static int rv1126b_pvtpll_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	int i;

	/* The highest table rate that does not exceed the request */
	for (i = 0; i < PVTPLL_NUM_RATES; i++) {
		unsigned long rate = rv1126b_core_pvtpll_rates[i].rate;

		if (rate <= req->rate && rate <= req->max_rate &&
		    rate >= req->min_rate) {
			req->rate = rate;
			return 0;
		}
	}

	return -EINVAL;
}

static int rv1126b_pvtpll_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct rv1126b_pvtpll *p = to_pvtpll(hw);
	const struct rv1126b_pvtpll_rate *r;
	int idx = rv1126b_pvtpll_find(rate);
	bool final;
	u16 len;

	if (idx < 0)
		return idx;
	r = &rv1126b_core_pvtpll_rates[idx];
	/* The supply is already at its final level unless the rate drops */
	final = rate >= rv1126b_core_pvtpll_rates[p->cur].rate;

	if (p->tuned_len[idx] && (p->tuned_final[idx] || !final)) {
		len = p->tuned_len[idx];
		rv1126b_pvtpll_program(p, r->ring_sel, len);
	} else {
		len = rv1126b_pvtpll_tune(p, r);
		if (len) {
			p->tuned_len[idx] = len;
			p->tuned_final[idx] = final;
		} else {
			/* Unusable: the long starting ring is programmed */
			len = min(r->length + PVTPLL_LEN_HEADROOM,
				  PVTPLL_LEN_MAX);
		}
	}

	p->cur = idx;
	p->cur_len = len;

	return 0;
}

static const struct clk_ops rv1126b_pvtpll_ops = {
	.recalc_rate = rv1126b_pvtpll_recalc_rate,
	.determine_rate = rv1126b_pvtpll_determine_rate,
	.set_rate = rv1126b_pvtpll_set_rate,
};

static int rv1126b_pvtpll_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {};
	struct rv1126b_pvtpll *p;
	const struct rv1126b_pvtpll_rate *r;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	p->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(p->base))
		return PTR_ERR(p->base);

	/*
	 * The CPU may already run from the ring with a length the bootloader
	 * chose. Lowering the CPU clock is safe with any supply voltage and
	 * any ARMCLK dividers, so start at the lowest rate. Nothing is cached
	 * yet because the supply may not be at an OPP voltage.
	 */
	p->cur = PVTPLL_NUM_RATES - 1;
	r = &rv1126b_core_pvtpll_rates[p->cur];
	p->cur_len = rv1126b_pvtpll_tune(p, r);
	if (!p->cur_len)	/* unusable: the long starting ring is programmed */
		p->cur_len = min(r->length + PVTPLL_LEN_HEADROOM, PVTPLL_LEN_MAX);

	init.name = "clk_core_pvtpll";
	of_property_read_string(dev->of_node, "clock-output-names", &init.name);
	init.ops = &rv1126b_pvtpll_ops;
	p->hw.init = &init;

	ret = devm_clk_hw_register(dev, &p->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clock\n");

	platform_set_drvdata(pdev, p);

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &p->hw);
}

static int rv1126b_pvtpll_resume(struct device *dev)
{
	struct rv1126b_pvtpll *p = dev_get_drvdata(dev);

	/* The ring settings may be lost while the CPU domain is off */
	rv1126b_pvtpll_program(p, rv1126b_core_pvtpll_rates[p->cur].ring_sel,
			       p->cur_len);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(rv1126b_pvtpll_pm_ops, NULL,
				rv1126b_pvtpll_resume);

static const struct of_device_id rv1126b_pvtpll_of_match[] = {
	{ .compatible = "rockchip,rv1126b-core-pvtpll" },
	{ }
};

static struct platform_driver rv1126b_pvtpll_driver = {
	.probe = rv1126b_pvtpll_probe,
	.driver = {
		.name = "rv1126b-core-pvtpll",
		.of_match_table = rv1126b_pvtpll_of_match,
		.pm = pm_sleep_ptr(&rv1126b_pvtpll_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(rv1126b_pvtpll_driver);
