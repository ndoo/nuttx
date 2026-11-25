/****************************************************************************
 * arch/arm/src/pp502x/hardware/pp502x_usb.h
 *
 * SPDX-License-Identifier: Apache-2.0
 * SPDX-FileCopyrightText: 2026 Andrew Yong
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_USB_H
#define __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_USB_H

/* Clock, PHY and cable-detect registers around the USB block.  The
 * controller registers are in drivers/usbdev/pp502x_usb_ci.c.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/pp502x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define DEV_USB0                (1 << 3)
#define DEV_USB1                (1 << 22)
#define PP502X_GPO32_VAL        (PP502X_SYSCFG_BASE + 0x80)

/* Registers of the system configuration block that the USB sequence uses */

#define PP502X_USB_R28          (PP502X_SYSCFG_BASE + 0x28)
#define PP502X_USB_R2C          (PP502X_SYSCFG_BASE + 0x2c)
#define PP502X_USB_XMB_RAM_CFG  (PP502X_SYSCFG_BASE + 0x3c)
#define PP502X_USB_R60          (PP502X_SYSCFG_BASE + 0x60)

#define USB_R28_SOFT            0x00000002  /* Set once the clock is ready */
#define USB_R28_READY           0x00000080  /* Set by hardware */
#define USB_R28_PHY_RESET_B11   0x00000800  /* Pulsed during the PHY steps */
#define USB_R28_PHY_RESET_B16   0x00010000  /* Pulsed during the PHY steps */
#define USB_R2C_BITS            0x03000000
#define USB_XMB_BITS            0x0000047a

#define USB_R60_NIBBLE          0x0000000f
#define USB_R60_STROBE          0x00000020

#define USB_INIT2_USB           0x80000000  /* DEV_INIT2: start the clock */

/* Bounds, in microseconds */

#define USB_READY_TIMEOUT_US    100000
#define USB_SETTLE_MS           100
#define USB_PHY_STEP_US         10
#define USB_RESET_PULSE_US      10

/* Cable detect: GPIO L pin 4 is high with 5 V on the connector.  Port L
 * is the fourth port of the module at GPIO_BASE + 0x100.
 */

#define USB_VBUS_PIN            (1 << 4)

#define PP502X_USB_GPIOL(group) (PP502X_GPIO_BASE + 0x100 + (group) + 0x0c)
#define USB_GPIO_ENABLE         0x00
#define USB_GPIO_OUTPUT_EN      0x10
#define USB_GPIO_OUTPUT_VAL     0x20
#define USB_GPIO_BITWISE        0x800   /* Same registers: bits 15:8 select, 7:0 set */
#define USB_GPIO_INPUT_VAL      0x30
#define USB_GPIO_INT_STAT       0x40
#define USB_GPIO_INT_EN         0x50
#define USB_GPIO_INT_LEV        0x60
#define USB_GPIO_INT_CLR        0x70

/* Charger limit pins: HPWR is GPIO A bit 2 (high allows 500 mA), SUSP is
 * GPIO L bit 2 (high stops the charge) and CLDIS is bit 28 of GPO32 (high
 * allows 1.5 A).
 */

#define PP502X_USB_GPIOA(group) (PP502X_GPIO_BASE + 0x00 + (group))
#define USB_HPWR_PIN            (1 << 2)
#define USB_SUSP_PIN            (1 << 2)
#define USB_GPO32_CLDIS         (1 << 28)

#endif /* __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_USB_H */
