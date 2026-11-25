/****************************************************************************
 * drivers/usbdev/pp502x_usb_ci_regs.h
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

#ifndef __DRIVERS_USBDEV_PP502X_USB_CI_REGS_H
#define __DRIVERS_USBDEV_PP502X_USB_CI_REGS_H

/* ChipIdea/ARC device controller registers, as offsets from the base the
 * chip layer supplies.  The names follow the register headers of the
 * lpc31xx, lpc43xx and imxrt drivers in the NuttX tree.
 */

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Identification and capability */

#define CI_ID                   0x000
#define CI_HWGENERAL            0x004
#define CI_HWHOST               0x008
#define CI_HWDEVICE             0x00c
#define CI_HWTXBUF              0x010
#define CI_HWRXBUF              0x014
#define CI_DCIVERSION           0x120
#define CI_DCCPARAMS            0x124

/* Operational */

#define CI_USBCMD               0x140
#define CI_USBSTS               0x144
#define CI_USBINTR              0x148
#define CI_FRINDEX              0x14c
#define CI_DEVICEADDR           0x154
#define CI_ENDPOINTLIST         0x158
#define CI_BURSTSIZE            0x160
#define CI_TXFILLTUNING         0x164
#define CI_PORTSC1              0x184
#define CI_USBMODE              0x1a8
#define CI_ENDPTSETUPSTAT       0x1ac
#define CI_ENDPTPRIME           0x1b0
#define CI_ENDPTFLUSH           0x1b4
#define CI_ENDPTSTATUS          0x1b8
#define CI_ENDPTCOMPLETE        0x1bc
#define CI_ENDPTCTRL(n)         (0x1c0 + 4 * (n))

#define CI_DCCPARAMS_DEN_MASK   0x1f

/* USBCMD */

#define CI_USBCMD_RS            (1 << 0)
#define CI_USBCMD_RST           (1 << 1)
#define CI_USBCMD_SUTW          (1 << 13)
#define CI_USBCMD_ITC_SHIFT     16
#define CI_USBCMD_ITC_MASK      (0xffu << CI_USBCMD_ITC_SHIFT)

/* USBSTS and USBINTR */

#define CI_USBSTS_UI            (1 << 0)
#define CI_USBSTS_UEI           (1 << 1)
#define CI_USBSTS_PCI           (1 << 2)
#define CI_USBSTS_SEI           (1 << 4)
#define CI_USBSTS_URI           (1 << 6)
#define CI_USBSTS_SLI           (1 << 8)
#define CI_USBINTR_ENABLE       (CI_USBSTS_UI | CI_USBSTS_UEI | \
                                 CI_USBSTS_PCI | CI_USBSTS_URI | \
                                 CI_USBSTS_SLI)

/* PORTSC1 */

#define CI_PORTSC_PR            (1 << 8)
#define CI_PORTSC_FPR           (1 << 6)
#define CI_PORTSC_SUSP          (1 << 7)
#define CI_PORTSC_PFSC          (1 << 24)
#define CI_PORTSC_PSPD_SHIFT    26
#define CI_PORTSC_PSPD_MASK     (3 << CI_PORTSC_PSPD_SHIFT)
#define CI_PORTSC_PSPD_HIGH     (2 << CI_PORTSC_PSPD_SHIFT)

/* USBMODE */

#define CI_USBMODE_DEVICE       2
#define CI_USBMODE_SLOM         (1 << 3)
#define CI_USBMODE_SDIS         (1 << 4)

/* ENDPTCTRL */

#define CI_ENDPTCTRL_RXS        (1 << 0)
#define CI_ENDPTCTRL_RXT_SHIFT  2
#define CI_ENDPTCTRL_RXR        (1 << 6)
#define CI_ENDPTCTRL_RXE        (1 << 7)
#define CI_ENDPTCTRL_TXS        (1 << 16)
#define CI_ENDPTCTRL_TXT_SHIFT  18
#define CI_ENDPTCTRL_TXR        (1 << 22)
#define CI_ENDPTCTRL_TXE        (1 << 23)

/* Queue head capability word */

#define CI_QH_CAP_MAXPKT(n)     ((uint32_t)(n) << 16)
#define CI_QH_CAP_IOS           (1 << 15)
#define CI_QH_CAP_ZLT           (1 << 29)
#define CI_QH_CAP_MULT1         (1 << 30)

/* Transfer descriptor next pointer and token */

#define CI_DTD_TERMINATE        (1 << 0)
#define CI_DTD_LENGTH(n)        ((uint32_t)(n) << 16)
#define CI_DTD_LENGTH_MASK      0x7fff
#define CI_DTD_IOC              (1 << 15)
#define CI_DTD_ACTIVE           (1 << 7)
#define CI_DTD_HALTED           (1 << 6)
#define CI_DTD_BUFERR           (1 << 5)
#define CI_DTD_XACTERR          (1 << 3)
#define CI_DTD_ERRORS           (CI_DTD_HALTED | CI_DTD_BUFERR | \
                                 CI_DTD_XACTERR)

/* One descriptor addresses five 4 KiB pages: 16 KiB from a page boundary */

#define CI_DTD_MAXBYTES         16384

/* Apple's extra current request (host to device, vendor, device): wValue is
 * the sleep current and wIndex the extra operating current, in mA
 */

#define CI_REQ_EXTRA_CURRENT    0x40
#define CI_MA_DEFAULT           100
#define CI_MA_CONFIGURED        500
#define CI_MA_MAX               2500

#endif /* __DRIVERS_USBDEV_PP502X_USB_CI_REGS_H */
