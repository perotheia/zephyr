/* Copyright (C) 2023 BeagleBoard.org Foundation
 * Copyright (C) 2023 S Prashanth
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _TI_K3_J721E_R5_SOC_H_
#define _TI_K3_J721E_R5_SOC_H_

#include <stdbool.h>

#include <zephyr/drivers/interrupt_controller/intc_vim.h>

#ifdef __cplusplus
extern "C" {
#endif

/** ACTLR.DLFO is set: the workaround for advisory i2099 is in force on this core */
bool soc_ti_k3_r5f_i2099_on(void);

#ifdef __cplusplus
}
#endif

#endif /* _TI_K3_J721E_R5_SOC_H_ */
