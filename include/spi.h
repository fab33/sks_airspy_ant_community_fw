/*
 * Copyright (c) 2025 Arne Wendt (@bitmeal)
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef INCLUDE_SPI_H__
#define INCLUDE_SPI_H__

#include <stdbool.h>

typedef void (*spim_activity_cb_t)(void);

int spim_init(void);
void spim_suspend(bool keep_int_wakeup);
bool spim_is_int_active_high(void);
void spim_set_activity_cb(spim_activity_cb_t cb);

#endif // INCLUDE_SPI_H__
