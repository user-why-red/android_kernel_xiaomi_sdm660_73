/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2019 Linaro Limited
 * Copyright (c) 2021, AngeloGioacchino Del Regno
 *                     <angelogioacchino.delregno@somainline.org>
 */

#ifndef __CPR_H__
#define __CPR_H__

#include <linux/types.h>

/**
 * struct cpr_ext_corner - Voltages of a CPU frequency, as set by the CPR
 * @freq:   CPU frequency in Hz
 * @uV:     Open-loop voltage
 * @min_uV: Floor voltage
 * @max_uV: Ceiling voltage
 */
struct cpr_ext_corner {
	u64 freq;
	int uV;
	int min_uV;
	int max_uV;
};

/**
 * struct cpr_ext_data - Data the CPR hands to its consumer
 * @mem_acc_threshold_uV: MEM-ACC threshold voltage, or negative if none
 * @apm_threshold_uV:     APM threshold voltage, or negative if none
 * @corners:              Voltages for each CPU frequency (CPRh only)
 * @num_corners:          Number of entries in @corners
 */
struct cpr_ext_data {
	int mem_acc_threshold_uV;
	int apm_threshold_uV;
	const struct cpr_ext_corner *corners;
	unsigned int num_corners;
};

#endif /* __CPR_H__ */
