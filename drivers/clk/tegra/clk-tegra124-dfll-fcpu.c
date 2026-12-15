// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra124 DFLL FCPU clock source driver
 *
 * Copyright (C) 2012-2019 NVIDIA Corporation.  All rights reserved.
 *
 * Aleksandr Frid <afrid@nvidia.com>
 * Paul Walmsley <pwalmsley@nvidia.com>
 */

#include <linux/cpu.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <soc/tegra/fuse.h>

#include "clk.h"
#include "clk-dfll.h"
#include "cvb.h"

/*
 * CPU rail floor in mV replacing the CVB tables' min_millivolts (0: keep them). NVIDIA's Tegra K1 kernels
 * let the DFLL go down to 720 mV and raise the floor to 900 mV only below 15 C; mainline always holds
 * 900 mV, which the CPU idles at.
 */
static unsigned int min_millivolts;
module_param(min_millivolts, uint, 0444);
MODULE_PARM_DESC(min_millivolts, "CPU rail floor in mV (0: CVB table value)");

/*
 * Opt-in 2218.5 MHz step for Tegra124 SKUs that mainline maps to CPU speedo id 2 (2116.5 MHz max).
 * NVIDIA's own Tegra K1 kernel (L4T/Android, tegra12_speedo.c) maps SKU 0x27 (Xiaomi Mi Pad 1) to its
 * CPU speedo id 5, whose maximum is 2218.5 MHz; the stock DFLL table on that tablet runs 2218.5 MHz at
 * 1180 mV (2116.5 MHz at 1120 mV). The generic CVB gives about 1155 mV there; the OPP is held at the
 * stock 1180 mV instead. Thermal limits are unchanged.
 */
#define T124_CPU_2218_FREQ	2218500000UL
#define T124_CPU_2218_UV	1180000
static bool max_freq_2218;
module_param(max_freq_2218, bool, 0444);
MODULE_PARM_DESC(max_freq_2218, "Tegra124 speedo id 2: allow 2218.5 MHz at 1180 mV as the stock kernel (default off)");

/*
 * CPU cooling states count down from the highest OPP, so one more OPP on top would move every
 * thermal cap that a cooling map gives as a state number one step up (the board's "1.73 GHz from
 * 88 C" cap would become 1.84 GHz). Shift those states by one before cpufreq registers its
 * cooling devices, so the caps stay at the same frequencies.
 */
static void tegra124_dfll_shift_cpu_cooling_states(struct device *dev)
{
	static bool done;	/* once, also if the probe is deferred and runs again */
	struct device_node *zones, *np;
	unsigned int fixed = 0;

	if (done)
		return;
	done = true;

	zones = of_find_node_by_path("/thermal-zones");
	if (!zones)
		return;

	for_each_node_with_property(np, "cooling-device") {
		struct device_node *p;
		struct property *prop, *newprop;
		bool ours = false, cpu = false;
		__be32 *v;
		int len, i;

		for (p = of_get_parent(np); p; p = of_get_next_parent(p)) {
			if (p == zones) {
				ours = true;
				of_node_put(p);
				break;
			}
		}
		if (!ours)
			continue;

		prop = of_find_property(np, "cooling-device", &len);
		if (!prop || !len || len % 12)
			continue;

		/* only <phandle min max> triplets (#cooling-cells = 2 everywhere) */
		for (i = 0; i < len / 12; i++) {
			const __be32 *t = (const __be32 *)prop->value + 3 * i;
			struct device_node *dn = of_find_node_by_phandle(be32_to_cpup(t));
			u32 cells = 0;

			if (!dn || of_property_read_u32(dn, "#cooling-cells", &cells) || cells != 2) {
				of_node_put(dn);
				cpu = false;
				break;
			}
			if (of_node_is_type(dn, "cpu"))
				cpu = true;
			of_node_put(dn);
		}
		if (!cpu)
			continue;

		/* the live tree keeps the new property: not device-managed */
		newprop = kzalloc(sizeof(*newprop), GFP_KERNEL);
		v = kmemdup(prop->value, len, GFP_KERNEL);
		if (!newprop || !v) {
			kfree(newprop);
			kfree(v);
			of_node_put(np);
			break;
		}
		for (i = 0; i < len / 12; i++) {
			struct device_node *dn = of_find_node_by_phandle(be32_to_cpu(v[3 * i]));
			unsigned int k;

			if (dn && of_node_is_type(dn, "cpu")) {
				for (k = 1; k <= 2; k++)
					if (be32_to_cpu(v[3 * i + k]) != THERMAL_NO_LIMIT)
						v[3 * i + k] = cpu_to_be32(be32_to_cpu(v[3 * i + k]) + 1);
			}
			of_node_put(dn);
		}
		newprop->name = prop->name;
		newprop->value = v;
		newprop->length = len;
		if (!of_update_property(np, newprop)) {
			fixed++;
		} else {
			kfree(v);
			kfree(newprop);
		}
	}

	of_node_put(zones);
	dev_info(dev, "max_freq_2218: %u CPU cooling maps shifted by one state\n", fixed);
}

struct dfll_fcpu_data {
	const unsigned long *cpu_max_freq_table;
	unsigned int cpu_max_freq_table_size;
	const struct cvb_table *cpu_cvb_tables;
	unsigned int cpu_cvb_tables_size;
};

/* Maximum CPU frequency, indexed by CPU speedo id */
static const unsigned long tegra114_cpu_max_freq_table[] = {
	[0] = 2040000000UL,
	[1] = 1810500000UL,
	[2] = 1912500000UL,
	[3] = 1810500000UL,
};

#define T114_CPU_CVB_TABLE \
	.min_millivolts = 1000, \
	.max_millivolts = 1320, \
	.speedo_scale = 100,    \
	.voltage_scale = 1000,  \
	.entries = {            \
		{  306000000UL, { 2190643, -141851, 3576 } }, \
		{  408000000UL, { 2250968, -144331, 3576 } }, \
		{  510000000UL, { 2313333, -146811, 3576 } }, \
		{  612000000UL, { 2377738, -149291, 3576 } }, \
		{  714000000UL, { 2444183, -151771, 3576 } }, \
		{  816000000UL, { 2512669, -154251, 3576 } }, \
		{  918000000UL, { 2583194, -156731, 3576 } }, \
		{ 1020000000UL, { 2655759, -159211, 3576 } }, \
		{ 1122000000UL, { 2730365, -161691, 3576 } }, \
		{ 1224000000UL, { 2807010, -164171, 3576 } }, \
		{ 1326000000UL, { 2885696, -166651, 3576 } }, \
		{ 1428000000UL, { 2966422, -169131, 3576 } }, \
		{ 1530000000UL, { 3049183, -171601, 3576 } }, \
		{ 1606500000UL, { 3112179, -173451, 3576 } }, \
		{ 1708500000UL, { 3198504, -175931, 3576 } }, \
		{ 1810500000UL, { 3304747, -179126, 3576 } }, \
		{ 1912500000UL, { 3395401, -181606, 3576 } }, \
		{          0UL, {       0,       0,    0 } }, \
	}, \
	.cpu_dfll_data = {      \
		.tune0_low = 0x00b0039d,          \
		.tune0_high = 0x00b0009d,         \
		.tune1 = 0x0000001f,              \
		.tune_high_min_millivolts = 1050, \
	}

static const struct cvb_table tegra114_cpu_cvb_tables[] = {
	{
		.speedo_id = 0,
		.process_id = -1,
		.min_millivolts = 1000,
		.max_millivolts = 1250,
		.speedo_scale = 100,
		.voltage_scale = 100,
		.entries = {
			{  306000000UL, { 107330, -1569,   0 } },
			{  408000000UL, { 111250, -1666,   0 } },
			{  510000000UL, { 110000, -1460,   0 } },
			{  612000000UL, { 117290, -1745,   0 } },
			{  714000000UL, { 122700, -1910,   0 } },
			{  816000000UL, { 125620, -1945,   0 } },
			{  918000000UL, { 130560, -2076,   0 } },
			{ 1020000000UL, { 137280, -2303,   0 } },
			{ 1122000000UL, { 146440, -2660,   0 } },
			{ 1224000000UL, { 152190, -2825,   0 } },
			{ 1326000000UL, { 157520, -2953,   0 } },
			{ 1428000000UL, { 166100, -3261,   0 } },
			{ 1530000000UL, { 176410, -3647,   0 } },
			{ 1632000000UL, { 189620, -4186,   0 } },
			{ 1734000000UL, { 203190, -4725,   0 } },
			{ 1836000000UL, { 222670, -5573,   0 } },
			{ 1938000000UL, { 256210, -7165,   0 } },
			{ 2040000000UL, { 250050, -6544,   0 } },
			{          0UL, {      0,     0,   0 } },
		},
		.cpu_dfll_data = {
			.tune0_low = 0x00b0019d,
			.tune0_high = 0x00b0019d,
			.tune1 = 0x0000001f,
			.tune_high_min_millivolts = 1000,
		}
	},
	{
		.speedo_id = 1,
		.process_id = -1,
		T114_CPU_CVB_TABLE
	},
	{
		.speedo_id = 2,
		.process_id = -1,
		T114_CPU_CVB_TABLE
	},
	{
		.speedo_id = 3,
		.process_id = -1,
		T114_CPU_CVB_TABLE
	},
};

/* Maximum CPU frequency, indexed by CPU speedo id */
static const unsigned long tegra124_cpu_max_freq_table[] = {
	[0] = 2014500000UL,
	[1] = 2320500000UL,
	[2] = 2116500000UL,
	[3] = 2524500000UL,
};

static const struct cvb_table tegra124_cpu_cvb_tables[] = {
	{
		.speedo_id = -1,
		.process_id = -1,
		.min_millivolts = 900,
		.max_millivolts = 1260,
		.speedo_scale = 100,
		.voltage_scale = 1000,
		.entries = {
			{  204000000UL, { 1112619, -29295, 402 } },
			{  306000000UL, { 1150460, -30585, 402 } },
			{  408000000UL, { 1190122, -31865, 402 } },
			{  510000000UL, { 1231606, -33155, 402 } },
			{  612000000UL, { 1274912, -34435, 402 } },
			{  714000000UL, { 1320040, -35725, 402 } },
			{  816000000UL, { 1366990, -37005, 402 } },
			{  918000000UL, { 1415762, -38295, 402 } },
			{ 1020000000UL, { 1466355, -39575, 402 } },
			{ 1122000000UL, { 1518771, -40865, 402 } },
			{ 1224000000UL, { 1573009, -42145, 402 } },
			{ 1326000000UL, { 1629068, -43435, 402 } },
			{ 1428000000UL, { 1686950, -44715, 402 } },
			{ 1530000000UL, { 1746653, -46005, 402 } },
			{ 1632000000UL, { 1808179, -47285, 402 } },
			{ 1734000000UL, { 1871526, -48575, 402 } },
			{ 1836000000UL, { 1936696, -49855, 402 } },
			{ 1938000000UL, { 2003687, -51145, 402 } },
			{ 2014500000UL, { 2054787, -52095, 402 } },
			{ 2116500000UL, { 2124957, -53385, 402 } },
			{ 2218500000UL, { 2196950, -54665, 402 } },
			{ 2320500000UL, { 2270765, -55955, 402 } },
			{ 2422500000UL, { 2346401, -57235, 402 } },
			{ 2524500000UL, { 2437299, -58535, 402 } },
			{          0UL, {       0,      0,   0 } },
		},
		.cpu_dfll_data = {
			.tune0_low = 0x005020ff,
			.tune0_high = 0x005040ff,
			.tune1 = 0x00000060,
		}
	},
};

static const unsigned long tegra210_cpu_max_freq_table[] = {
	[0] = 1912500000UL,
	[1] = 1912500000UL,
	[2] = 2218500000UL,
	[3] = 1785000000UL,
	[4] = 1632000000UL,
	[5] = 1912500000UL,
	[6] = 2014500000UL,
	[7] = 1734000000UL,
	[8] = 1683000000UL,
	[9] = 1555500000UL,
	[10] = 1504500000UL,
};

#define TEGRA210_CPU_CVB_TABLE \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{ 1007452, -23865, 370 } }, \
		{  306000000UL,	{ 1052709, -24875, 370 } }, \
		{  408000000UL,	{ 1099069, -25895, 370 } }, \
		{  510000000UL,	{ 1146534, -26905, 370 } }, \
		{  612000000UL,	{ 1195102, -27915, 370 } }, \
		{  714000000UL,	{ 1244773, -28925, 370 } }, \
		{  816000000UL,	{ 1295549, -29935, 370 } }, \
		{  918000000UL,	{ 1347428, -30955, 370 } }, \
		{ 1020000000UL,	{ 1400411, -31965, 370 } }, \
		{ 1122000000UL,	{ 1454497, -32975, 370 } }, \
		{ 1224000000UL,	{ 1509687, -33985, 370 } }, \
		{ 1326000000UL,	{ 1565981, -35005, 370 } }, \
		{ 1428000000UL,	{ 1623379, -36015, 370 } }, \
		{ 1530000000UL,	{ 1681880, -37025, 370 } }, \
		{ 1632000000UL,	{ 1741485, -38035, 370 } }, \
		{ 1734000000UL,	{ 1802194, -39055, 370 } }, \
		{ 1836000000UL,	{ 1864006, -40065, 370 } }, \
		{ 1912500000UL,	{ 1910780, -40815, 370 } }, \
		{ 2014500000UL,	{ 1227000,      0,   0 } }, \
		{ 2218500000UL,	{ 1227000,      0,   0 } }, \
		{          0UL,	{       0,      0,   0 } }, \
	}

#define TEGRA210_CPU_CVB_TABLE_XA \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{ 1250024, -39785, 565 } }, \
		{  306000000UL,	{ 1297556, -41145, 565 } }, \
		{  408000000UL,	{ 1346718, -42505, 565 } }, \
		{  510000000UL,	{ 1397511, -43855, 565 } }, \
		{  612000000UL,	{ 1449933, -45215, 565 } }, \
		{  714000000UL,	{ 1503986, -46575, 565 } }, \
		{  816000000UL,	{ 1559669, -47935, 565 } }, \
		{  918000000UL,	{ 1616982, -49295, 565 } }, \
		{ 1020000000UL,	{ 1675926, -50645, 565 } }, \
		{ 1122000000UL,	{ 1736500, -52005, 565 } }, \
		{ 1224000000UL,	{ 1798704, -53365, 565 } }, \
		{ 1326000000UL,	{ 1862538, -54725, 565 } }, \
		{ 1428000000UL,	{ 1928003, -56085, 565 } }, \
		{ 1530000000UL,	{ 1995097, -57435, 565 } }, \
		{ 1606500000UL,	{ 2046149, -58445, 565 } }, \
		{ 1632000000UL,	{ 2063822, -58795, 565 } }, \
		{          0UL,	{       0,      0,   0 } }, \
	}

#define TEGRA210_CPU_CVB_TABLE_EUCM1 \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{  734429, 0, 0 } }, \
		{  306000000UL,	{  768191, 0, 0 } }, \
		{  408000000UL,	{  801953, 0, 0 } }, \
		{  510000000UL,	{  835715, 0, 0 } }, \
		{  612000000UL,	{  869477, 0, 0 } }, \
		{  714000000UL,	{  903239, 0, 0 } }, \
		{  816000000UL,	{  937001, 0, 0 } }, \
		{  918000000UL,	{  970763, 0, 0 } }, \
		{ 1020000000UL,	{ 1004525, 0, 0 } }, \
		{ 1122000000UL,	{ 1038287, 0, 0 } }, \
		{ 1224000000UL,	{ 1072049, 0, 0 } }, \
		{ 1326000000UL,	{ 1105811, 0, 0 } }, \
		{ 1428000000UL,	{ 1130000, 0, 0 } }, \
		{ 1555500000UL,	{ 1130000, 0, 0 } }, \
		{ 1632000000UL,	{ 1170000, 0, 0 } }, \
		{ 1734000000UL,	{ 1227500, 0, 0 } }, \
		{          0UL,	{       0, 0, 0 } }, \
	}

#define TEGRA210_CPU_CVB_TABLE_EUCM2 \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{  742283, 0, 0 } }, \
		{  306000000UL,	{  776249, 0, 0 } }, \
		{  408000000UL,	{  810215, 0, 0 } }, \
		{  510000000UL,	{  844181, 0, 0 } }, \
		{  612000000UL,	{  878147, 0, 0 } }, \
		{  714000000UL,	{  912113, 0, 0 } }, \
		{  816000000UL,	{  946079, 0, 0 } }, \
		{  918000000UL,	{  980045, 0, 0 } }, \
		{ 1020000000UL,	{ 1014011, 0, 0 } }, \
		{ 1122000000UL,	{ 1047977, 0, 0 } }, \
		{ 1224000000UL,	{ 1081943, 0, 0 } }, \
		{ 1326000000UL,	{ 1090000, 0, 0 } }, \
		{ 1479000000UL,	{ 1090000, 0, 0 } }, \
		{ 1555500000UL,	{ 1162000, 0, 0 } }, \
		{ 1683000000UL,	{ 1195000, 0, 0 } }, \
		{          0UL,	{       0, 0, 0 } }, \
	}

#define TEGRA210_CPU_CVB_TABLE_EUCM2_JOINT_RAIL \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{  742283, 0, 0 } }, \
		{  306000000UL,	{  776249, 0, 0 } }, \
		{  408000000UL,	{  810215, 0, 0 } }, \
		{  510000000UL,	{  844181, 0, 0 } }, \
		{  612000000UL,	{  878147, 0, 0 } }, \
		{  714000000UL,	{  912113, 0, 0 } }, \
		{  816000000UL,	{  946079, 0, 0 } }, \
		{  918000000UL,	{  980045, 0, 0 } }, \
		{ 1020000000UL,	{ 1014011, 0, 0 } }, \
		{ 1122000000UL,	{ 1047977, 0, 0 } }, \
		{ 1224000000UL,	{ 1081943, 0, 0 } }, \
		{ 1326000000UL,	{ 1090000, 0, 0 } }, \
		{ 1479000000UL,	{ 1090000, 0, 0 } }, \
		{ 1504500000UL,	{ 1120000, 0, 0 } }, \
		{          0UL,	{       0, 0, 0 } }, \
	}

#define TEGRA210_CPU_CVB_TABLE_ODN \
	.speedo_scale = 100,	\
	.voltage_scale = 1000,	\
	.entries = {		\
		{  204000000UL,	{  721094, 0, 0 } }, \
		{  306000000UL,	{  754040, 0, 0 } }, \
		{  408000000UL,	{  786986, 0, 0 } }, \
		{  510000000UL,	{  819932, 0, 0 } }, \
		{  612000000UL,	{  852878, 0, 0 } }, \
		{  714000000UL,	{  885824, 0, 0 } }, \
		{  816000000UL,	{  918770, 0, 0 } }, \
		{  918000000UL,	{  915716, 0, 0 } }, \
		{ 1020000000UL,	{  984662, 0, 0 } }, \
		{ 1122000000UL,	{ 1017608, 0, 0 } }, \
		{ 1224000000UL,	{ 1050554, 0, 0 } }, \
		{ 1326000000UL,	{ 1083500, 0, 0 } }, \
		{ 1428000000UL,	{ 1116446, 0, 0 } }, \
		{ 1581000000UL,	{ 1130000, 0, 0 } }, \
		{ 1683000000UL,	{ 1168000, 0, 0 } }, \
		{ 1785000000UL,	{ 1227500, 0, 0 } }, \
		{          0UL,	{       0, 0, 0 } }, \
	}

static struct cvb_table tegra210_cpu_cvb_tables[] = {
	{
		.speedo_id = 10,
		.process_id = 0,
		.min_millivolts = 840,
		.max_millivolts = 1120,
		TEGRA210_CPU_CVB_TABLE_EUCM2_JOINT_RAIL,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 10,
		.process_id = 1,
		.min_millivolts = 840,
		.max_millivolts = 1120,
		TEGRA210_CPU_CVB_TABLE_EUCM2_JOINT_RAIL,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 9,
		.process_id = 0,
		.min_millivolts = 900,
		.max_millivolts = 1162,
		TEGRA210_CPU_CVB_TABLE_EUCM2,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 9,
		.process_id = 1,
		.min_millivolts = 900,
		.max_millivolts = 1162,
		TEGRA210_CPU_CVB_TABLE_EUCM2,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 8,
		.process_id = 0,
		.min_millivolts = 900,
		.max_millivolts = 1195,
		TEGRA210_CPU_CVB_TABLE_EUCM2,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 8,
		.process_id = 1,
		.min_millivolts = 900,
		.max_millivolts = 1195,
		TEGRA210_CPU_CVB_TABLE_EUCM2,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 7,
		.process_id = 0,
		.min_millivolts = 841,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE_EUCM1,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 7,
		.process_id = 1,
		.min_millivolts = 841,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE_EUCM1,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 6,
		.process_id = 0,
		.min_millivolts = 870,
		.max_millivolts = 1150,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 6,
		.process_id = 1,
		.min_millivolts = 870,
		.max_millivolts = 1150,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune1 = 0x25501d0,
		}
	},
	{
		.speedo_id = 5,
		.process_id = 0,
		.min_millivolts = 818,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 5,
		.process_id = 1,
		.min_millivolts = 818,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x25501d0,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 4,
		.process_id = -1,
		.min_millivolts = 918,
		.max_millivolts = 1113,
		TEGRA210_CPU_CVB_TABLE_XA,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune1 = 0x17711BD,
		}
	},
	{
		.speedo_id = 3,
		.process_id = 0,
		.min_millivolts = 825,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE_ODN,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 3,
		.process_id = 1,
		.min_millivolts = 825,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE_ODN,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x25501d0,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 2,
		.process_id = 0,
		.min_millivolts = 870,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune1 = 0x20091d9,
		}
	},
	{
		.speedo_id = 2,
		.process_id = 1,
		.min_millivolts = 870,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune1 = 0x25501d0,
		}
	},
	{
		.speedo_id = 1,
		.process_id = 0,
		.min_millivolts = 837,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 1,
		.process_id = 1,
		.min_millivolts = 837,
		.max_millivolts = 1227,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x25501d0,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 0,
		.process_id = 0,
		.min_millivolts = 850,
		.max_millivolts = 1170,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x20091d9,
			.tune_high_min_millivolts = 864,
		}
	},
	{
		.speedo_id = 0,
		.process_id = 1,
		.min_millivolts = 850,
		.max_millivolts = 1170,
		TEGRA210_CPU_CVB_TABLE,
		.cpu_dfll_data = {
			.tune0_low = 0xffead0ff,
			.tune0_high = 0xffead0ff,
			.tune1 = 0x25501d0,
			.tune_high_min_millivolts = 864,
		}
	},
};

static const struct dfll_fcpu_data tegra114_dfll_fcpu_data = {
	.cpu_max_freq_table = tegra114_cpu_max_freq_table,
	.cpu_max_freq_table_size = ARRAY_SIZE(tegra114_cpu_max_freq_table),
	.cpu_cvb_tables = tegra114_cpu_cvb_tables,
	.cpu_cvb_tables_size = ARRAY_SIZE(tegra114_cpu_cvb_tables)
};

static const struct dfll_fcpu_data tegra124_dfll_fcpu_data = {
	.cpu_max_freq_table = tegra124_cpu_max_freq_table,
	.cpu_max_freq_table_size = ARRAY_SIZE(tegra124_cpu_max_freq_table),
	.cpu_cvb_tables = tegra124_cpu_cvb_tables,
	.cpu_cvb_tables_size = ARRAY_SIZE(tegra124_cpu_cvb_tables)
};

static const struct dfll_fcpu_data tegra210_dfll_fcpu_data = {
	.cpu_max_freq_table = tegra210_cpu_max_freq_table,
	.cpu_max_freq_table_size = ARRAY_SIZE(tegra210_cpu_max_freq_table),
	.cpu_cvb_tables = tegra210_cpu_cvb_tables,
	.cpu_cvb_tables_size = ARRAY_SIZE(tegra210_cpu_cvb_tables),
};

static const struct of_device_id tegra124_dfll_fcpu_of_match[] = {
	{
		.compatible = "nvidia,tegra114-dfll",
		.data = &tegra114_dfll_fcpu_data,
	},
	{
		.compatible = "nvidia,tegra124-dfll",
		.data = &tegra124_dfll_fcpu_data,
	},
	{
		.compatible = "nvidia,tegra210-dfll",
		.data = &tegra210_dfll_fcpu_data
	},
	{ },
};

static void get_alignment_from_dt(struct device *dev,
				  struct rail_alignment *align)
{
	if (of_property_read_u32(dev->of_node,
				 "nvidia,pwm-voltage-step-microvolts",
				 &align->step_uv))
		align->step_uv = 0;

	if (of_property_read_u32(dev->of_node,
				 "nvidia,pwm-min-microvolts",
				 &align->offset_uv))
		align->offset_uv = 0;
}

static int get_alignment_from_regulator(struct device *dev,
					 struct rail_alignment *align)
{
	struct regulator *reg = regulator_get(dev, "vdd-cpu");
	int i, count, voltage, previous = 0, ret = 0;

	if (IS_ERR(reg))
		return PTR_ERR(reg);

	align->step_uv = regulator_get_linear_step(reg);
	if (align->step_uv) {
		voltage = regulator_list_voltage(reg, 0);
		if (voltage < 0) {
			ret = voltage;
			goto out;
		}
		align->offset_uv = voltage;
		goto out;
	}

	/*
	 * Palmas (Xiaomi Mi Pad) describes SMPS voltages with linear ranges, so there is no uV_step and the DFLL
	 * LUT was built from a zero step: the CPU then ran ~1.9 GHz at high voltage whatever was requested and
	 * overheated. Derive the step from the board-constrained selectors instead, as mocha-moze does: skip
	 * zero (unsupported) entries and repeated plateaus, and refuse irregular tables. Fix by Pisces-Moze.
	 */
	align->offset_uv = 0;
	count = regulator_count_voltages(reg);
	if (count < 0) {
		ret = count;
		goto out;
	}
	for (i = 0; i < count; i++) {
		voltage = regulator_list_voltage(reg, i);
		if (voltage < 0) {
			ret = voltage;
			goto out;
		}
		if (!voltage)
			continue;
		if (!previous) {
			align->offset_uv = voltage;
		} else if (voltage != previous) {
			if (voltage < previous || (align->step_uv && voltage - previous != align->step_uv)) {
				ret = -EINVAL;
				goto out;
			}
			align->step_uv = voltage - previous;
		}
		previous = voltage;
	}
	if (!align->step_uv)
		ret = -EINVAL;

out:
	regulator_put(reg);

	return ret;
}

static int tegra124_dfll_fcpu_probe(struct platform_device *pdev)
{
	int process_id, speedo_id, speedo_value, err;
	struct tegra_dfll_soc_data *soc;
	const struct dfll_fcpu_data *fcpu_data;
	const struct cvb_table *cvb_tables;
	struct rail_alignment align;

	fcpu_data = of_device_get_match_data(&pdev->dev);
	if (!fcpu_data)
		return -ENODEV;

	process_id = tegra_sku_info.cpu_process_id;
	speedo_id = tegra_sku_info.cpu_speedo_id;
	speedo_value = tegra_sku_info.cpu_speedo_value;

	if (speedo_id >= fcpu_data->cpu_max_freq_table_size) {
		dev_err(&pdev->dev, "unknown max CPU freq for speedo_id=%d\n",
			speedo_id);
		return -ENODEV;
	}

	soc = devm_kzalloc(&pdev->dev, sizeof(*soc), GFP_KERNEL);
	if (!soc)
		return -ENOMEM;

	soc->dev = get_cpu_device(0);
	if (!soc->dev) {
		dev_err(&pdev->dev, "no CPU0 device\n");
		return -ENODEV;
	}

	if (of_property_read_bool(pdev->dev.of_node, "nvidia,pwm-to-pmic")) {
		get_alignment_from_dt(&pdev->dev, &align);
	} else {
		err = get_alignment_from_regulator(&pdev->dev, &align);
		if (err)
			return err;
	}

	soc->max_freq = fcpu_data->cpu_max_freq_table[speedo_id];

	cvb_tables = fcpu_data->cpu_cvb_tables;
	if (min_millivolts >= 700 ||
	    (max_freq_2218 && fcpu_data == &tegra124_dfll_fcpu_data && speedo_id == 2)) {
		struct cvb_table *t;
		unsigned int i, j;

		t = devm_kmemdup(&pdev->dev, cvb_tables,
				 fcpu_data->cpu_cvb_tables_size * sizeof(*t), GFP_KERNEL);
		if (!t)
			return -ENOMEM;
		if (min_millivolts >= 700) {
			for (i = 0; i < fcpu_data->cpu_cvb_tables_size; i++)
				t[i].min_millivolts = min_millivolts;
			dev_info(&pdev->dev, "CPU rail floor %u mV\n", min_millivolts);
		}
		if (max_freq_2218 && fcpu_data == &tegra124_dfll_fcpu_data && speedo_id == 2) {
			for (i = 0; i < fcpu_data->cpu_cvb_tables_size; i++) {
				for (j = 0; j < MAX_DVFS_FREQS && t[i].entries[j].freq; j++) {
					struct cvb_coefficients *c = &t[i].entries[j].coefficients;

					if (t[i].entries[j].freq != T124_CPU_2218_FREQ)
						continue;
					c->c0 = T124_CPU_2218_UV / (1000000 / t[i].voltage_scale);
					c->c1 = 0;
					c->c2 = 0;
				}
			}
			soc->max_freq = T124_CPU_2218_FREQ;
			tegra124_dfll_shift_cpu_cooling_states(&pdev->dev);
			dev_info(&pdev->dev, "max_freq_2218: CPU up to 2218.5 MHz at %u mV\n",
				 T124_CPU_2218_UV / 1000);
		}
		cvb_tables = t;
	}

	soc->cvb = tegra_cvb_add_opp_table(soc->dev, cvb_tables,
					   fcpu_data->cpu_cvb_tables_size,
					   &align, process_id, speedo_id,
					   speedo_value, soc->max_freq);
	soc->alignment = align;

	if (IS_ERR(soc->cvb)) {
		dev_err(&pdev->dev, "couldn't add OPP table: %ld\n",
			PTR_ERR(soc->cvb));
		return PTR_ERR(soc->cvb);
	}

	err = tegra_dfll_register(pdev, soc);
	if (err < 0) {
		tegra_cvb_remove_opp_table(soc->dev, soc->cvb, soc->max_freq);
		return err;
	}

	return 0;
}

static void tegra124_dfll_fcpu_remove(struct platform_device *pdev)
{
	struct tegra_dfll_soc_data *soc;

	/*
	 * Note that exiting early here is dangerous as after this function
	 * returns *soc is freed.
	 */
	soc = tegra_dfll_unregister(pdev);
	if (IS_ERR(soc))
		return;

	tegra_cvb_remove_opp_table(soc->dev, soc->cvb, soc->max_freq);
}

static const struct dev_pm_ops tegra124_dfll_pm_ops = {
	SET_RUNTIME_PM_OPS(tegra_dfll_runtime_suspend,
			   tegra_dfll_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(tegra_dfll_suspend, tegra_dfll_resume)
};

static struct platform_driver tegra124_dfll_fcpu_driver = {
	.probe = tegra124_dfll_fcpu_probe,
	.remove = tegra124_dfll_fcpu_remove,
	.driver = {
		.name = "tegra124-dfll",
		.of_match_table = tegra124_dfll_fcpu_of_match,
		.pm = &tegra124_dfll_pm_ops,
	},
};
builtin_platform_driver(tegra124_dfll_fcpu_driver);
