// SPDX-License-Identifier: GPL-2.0-only
/*
 * Per-chip CPU voltage selection for the Rockchip RV1126B.
 *
 * Rockchip measures each RV1126B's CPU ring oscillator (PVTPLL) in
 * production and stores the result in the OTP. Faster chips need less
 * voltage for the same frequency, so the vendor kernel maps that value to a
 * voltage grade (L0, the slowest, to L8) through the OPP table's
 * "rockchip,pvtm-voltage-sel" ranges and uses each OPP's
 * "opp-microvolt-L<grade>" voltages.
 *
 * Here, the OPP table's plain "opp-microvolt" holds the slowest grade's
 * (safe) voltages and the faster grades are named properties, so this
 * driver selects a grade's voltages with the OPP core's prop_name, and an
 * unreadable OTP, an unknown grade or a missing property all fall back to
 * the safe voltages. Then it registers cpufreq-dt.
 *
 * The RV1126BJ, RV1126BM and RV1126BS variants have lower frequency limits
 * than the RV1126B's OPP table; on those, cpufreq is not registered.
 */

#include <linux/cpu.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>

#define RV1126B_SPEC_SN_M	0x0d
#define RV1126B_SPEC_SN_J	0x0a
#define RV1126B_SPEC_SN_S	0x13

static struct platform_device *cpufreq_dt_pdev, *rv1126b_cpufreq_pdev;

static int rv1126b_read_cell(struct device *dev, struct device_node *np,
			     const char *name, u32 *val)
{
	struct nvmem_cell *cell;
	void *buf;
	size_t len;

	cell = of_nvmem_cell_get(np, name);
	if (IS_ERR(cell))
		return PTR_ERR(cell);
	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	*val = 0;
	memcpy(val, buf, min(len, sizeof(*val)));	/* little-endian */
	kfree(buf);

	return 0;
}

/* The grade for @pvtm from "rockchip,pvtm-voltage-sel" <min max grade> rows */
static int rv1126b_pvtm_grade(struct device_node *np, u32 pvtm)
{
	int count, i;
	u32 row[3];

	count = of_property_count_u32_elems(np, "rockchip,pvtm-voltage-sel");
	if (count <= 0 || count % 3)
		return -EINVAL;

	for (i = 0; i < count; i += 3) {
		if (of_property_read_u32_index(np, "rockchip,pvtm-voltage-sel",
					       i, &row[0]) ||
		    of_property_read_u32_index(np, "rockchip,pvtm-voltage-sel",
					       i + 1, &row[1]) ||
		    of_property_read_u32_index(np, "rockchip,pvtm-voltage-sel",
					       i + 2, &row[2]))
			return -EINVAL;
		if (pvtm >= row[0] && pvtm <= row[1])
			return row[2];
	}

	return -ERANGE;
}

static int rv1126b_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_opp_config config = {};
	struct device *cpu_dev;
	struct device_node *np;
	char name[] = "LXXXXXXXXXXX";
	u32 pvtm = 0, spec_sn = 0;
	unsigned int cpu;
	int *opp_tokens;
	int grade, ret;

	cpu_dev = get_cpu_device(0);
	if (!cpu_dev)
		return -ENODEV;

	np = dev_pm_opp_of_get_opp_desc_node(cpu_dev);
	if (!np)
		return -ENOENT;

	ret = rv1126b_read_cell(dev, np, "specification_serial_number", &spec_sn);
	if (ret == -EPROBE_DEFER)
		goto put_node;
	if (!ret && (spec_sn == RV1126B_SPEC_SN_M || spec_sn == RV1126B_SPEC_SN_J ||
		     spec_sn == RV1126B_SPEC_SN_S)) {
		dev_warn(dev, "RV1126B variant 0x%x: its OPPs are not supported, no cpufreq\n",
			 spec_sn);
		ret = -ENODEV;
		goto put_node;
	}

	ret = rv1126b_read_cell(dev, np, "pvtm", &pvtm);
	if (ret == -EPROBE_DEFER)
		goto put_node;
	if (ret || !pvtm) {
		dev_warn(dev, "no PVTM value in the OTP (%d), using the safe voltages\n",
			 ret);
		grade = 0;
	} else {
		grade = rv1126b_pvtm_grade(np, pvtm);
		if (grade < 0) {
			dev_warn(dev, "pvtm %u: no grade (%d), using the safe voltages\n",
				 pvtm, grade);
			grade = 0;
		} else {
			dev_info(dev, "pvtm %u: voltage grade L%d\n", pvtm, grade);
		}
	}
	of_node_put(np);

	opp_tokens = kcalloc(nr_cpu_ids, sizeof(*opp_tokens), GFP_KERNEL);
	if (!opp_tokens)
		return -ENOMEM;

	/* L0 is the plain opp-microvolt, the slowest (safe) grade */
	if (grade > 0) {
		snprintf(name, sizeof(name), "L%d", grade);
		config.prop_name = name;
	}

	for_each_present_cpu(cpu) {
		cpu_dev = get_cpu_device(cpu);
		if (!cpu_dev) {
			ret = -ENODEV;
			goto free_opp;
		}

		ret = dev_pm_opp_set_config(cpu_dev, &config);
		if (ret < 0)
			goto free_opp;
		opp_tokens[cpu] = ret;
	}

	cpufreq_dt_pdev = platform_device_register_simple("cpufreq-dt", -1,
							  NULL, 0);
	if (!IS_ERR(cpufreq_dt_pdev)) {
		platform_set_drvdata(pdev, opp_tokens);
		return 0;
	}

	ret = PTR_ERR(cpufreq_dt_pdev);
	dev_err(dev, "failed to register cpufreq-dt: %d\n", ret);

free_opp:
	for_each_present_cpu(cpu)
		if (opp_tokens[cpu] > 0)
			dev_pm_opp_clear_config(opp_tokens[cpu]);
	kfree(opp_tokens);
	return ret;

put_node:
	of_node_put(np);
	return ret;
}

static void rv1126b_cpufreq_remove(struct platform_device *pdev)
{
	int *opp_tokens = platform_get_drvdata(pdev);
	unsigned int cpu;

	platform_device_unregister(cpufreq_dt_pdev);

	for_each_present_cpu(cpu)
		if (opp_tokens[cpu] > 0)
			dev_pm_opp_clear_config(opp_tokens[cpu]);
	kfree(opp_tokens);
}

static struct platform_driver rv1126b_cpufreq_driver = {
	.probe = rv1126b_cpufreq_probe,
	.remove = rv1126b_cpufreq_remove,
	.driver = {
		.name = "rv1126b-cpufreq",
	},
};

static int __init rv1126b_cpufreq_init(void)
{
	int ret;

	if (!of_machine_is_compatible("rockchip,rv1126b"))
		return -ENODEV;

	ret = platform_driver_register(&rv1126b_cpufreq_driver);
	if (ret)
		return ret;

	rv1126b_cpufreq_pdev = platform_device_register_simple("rv1126b-cpufreq",
							       -1, NULL, 0);
	ret = PTR_ERR_OR_ZERO(rv1126b_cpufreq_pdev);
	if (ret)
		platform_driver_unregister(&rv1126b_cpufreq_driver);

	return ret;
}
module_init(rv1126b_cpufreq_init);

static void __exit rv1126b_cpufreq_exit(void)
{
	platform_device_unregister(rv1126b_cpufreq_pdev);
	platform_driver_unregister(&rv1126b_cpufreq_driver);
}
module_exit(rv1126b_cpufreq_exit);

MODULE_DESCRIPTION("Rockchip RV1126B per-chip CPU voltage selection");
MODULE_LICENSE("GPL");
