/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "servo_control.h"

// Called once with the BSP display locked. The worker and control live until reboot.
void dial_ui_create(servo_control_t *control, void (*wake_worker)(void));
