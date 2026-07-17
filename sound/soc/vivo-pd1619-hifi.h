/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __VIVO_PD1619_HIFI_H
#define __VIVO_PD1619_HIFI_H

#include <linux/types.h>

int pd1619_hifi_board_set_mclk(bool enable);
int pd1619_hifi_board_select_path(bool hifi);
int pd1619_es9018_set_active(bool enable);
bool pd1619_hifi_is_active(void);
bool pd1619_hifi_should_suppress_mbhc(void);

#endif
