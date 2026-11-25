/****************************************************************************
 * arch/arm/src/pp502x/pp502x_usb_ci_lower.c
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

/* Chip layer of the ChipIdea/ARC device controller core
 * (nuttx-ext/drivers/usbdev/pp502x_usb_ci.c): the clock, reset and PHY
 * sequence of the USB block, the cable-detect line, and the decision when
 * the block is powered and started.  The block is clocked only while 5 V is
 * on the connector and a class driver is registered.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/signal.h>
#include <nuttx/wqueue.h>
#include <nuttx/usb/pp502x_usb_ci.h>
#include <arch/chip/pp502x_cache.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/pp502x_usb.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_PP502X_USBDEV_EP0BUF
#  define CONFIG_PP502X_USBDEV_EP0BUF 256
#endif

#ifndef CONFIG_PP502X_USBDEV_DEBOUNCE_MS
#  define CONFIG_PP502X_USBDEV_DEBOUNCE_MS 200
#endif

#define USB_CI_BASE             0xc5000000
#define USB_CI_PHYS_LIMIT       0x02000000
#define USB_CI_PHYS_OFFSET      0x10000000

#define USB_CI_RETRY_MS         1000
#define USB_CI_MAX_RETRIES      5

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static bool pp502x_usb_ci_cable(FAR struct pp502x_ci_lower_s *lower);
static void pp502x_usb_ci_current(FAR struct pp502x_ci_lower_s *lower,
                                  unsigned int ma);
static void pp502x_usb_ci_event(FAR struct pp502x_ci_lower_s *lower,
                                unsigned int ev);
static void pp502x_usb_schedule(unsigned int delay_ms);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct pp502x_ci_lower_s g_lower =
{
  .base       = USB_CI_BASE,
  .irq        = PP502X_IRQ_USB,
  .qhmem      = (FAR void *)PP502X_IRAM_BASE,
  .physlimit  = USB_CI_PHYS_LIMIT,
  .physoffset = USB_CI_PHYS_OFFSET,
  .ep0buf     = CONFIG_PP502X_USBDEV_EP0BUF,
#ifdef CONFIG_PP502X_USB_FULLSPEED
  .flags      = PP502X_CI_FORCEFS,
#endif
  .tuning     =
  {
    .usbmode  = 0,
    .itc      = 0,
    .txfill   = PP502X_CI_KEEP,
    .burst    = PP502X_CI_KEEP,
  },
  .cable      = pp502x_usb_ci_cable,
  .clean      = pp502x_cache_clean,
  .invalidate = pp502x_cache_flush,
  .event      = pp502x_usb_ci_event,
  .current    = pp502x_usb_ci_current,
};

static struct work_s g_work;
static bool          g_powered;
static bool          g_armed;
static uint8_t       g_retries;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_usb_waitready
 *
 * Description:
 *   Wait for the clock-ready bit of R28, for at most USB_READY_TIMEOUT_US.
 *
 ****************************************************************************/

static int pp502x_usb_waitready(void)
{
  unsigned int n;

  for (n = 0; n < USB_READY_TIMEOUT_US / USB_PHY_STEP_US; n++)
    {
      if ((getreg32(PP502X_USB_R28) & USB_R28_READY) != 0)
        {
          return OK;
        }

      up_udelay(USB_PHY_STEP_US);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: pp502x_usb_pulse
 ****************************************************************************/

static void pp502x_usb_pulse(uintptr_t reg, uint32_t bits)
{
  modifyreg32(reg, 0, bits);
  up_udelay(USB_RESET_PULSE_US);
  modifyreg32(reg, bits, 0);
}

/****************************************************************************
 * Name: pp502x_usb_poweron
 *
 * Description:
 *   The stock sequence: INIT_USB, DEV_EN of the one block, the PHY
 *   handshake, then the soft bit and a settle time.  The block resets are
 *   not pulsed and XMB_RAM_CFG is left alone, as in the stock firmware.
 *
 ****************************************************************************/

static int pp502x_usb_poweron(void)
{
  int ret;

  modifyreg32(PP502X_DEV_INIT2, 0, USB_INIT2_USB);
  modifyreg32(PP502X_DEV_EN, 0, DEV_USB1);
  pp502x_usb_pulse(PP502X_USB_R28, USB_R28_PHY_RESET_B11);

  ret = pp502x_usb_waitready();
  if (ret < 0)
    {
      return ret;
    }

  modifyreg32(PP502X_USB_R28, 0, USB_R28_SOFT);
  nxsig_usleep(USB_SETTLE_MS * 1000);
  return OK;
}

/****************************************************************************
 * Name: pp502x_usb_phyinit
 *
 * Description:
 *   The PP5022 PHY sequence, after the controller reset.  R60
 *   holds a value in its low nibble and a strobe in bit 5.
 *
 ****************************************************************************/

static int pp502x_usb_phyinit(void)
{
  modifyreg32(PP502X_USB_R60, 0, USB_R60_NIBBLE);
  pp502x_usb_pulse(PP502X_USB_R28, USB_R28_PHY_RESET_B16);

  modifyreg32(PP502X_USB_R60, USB_R60_STROBE, 0);
  up_udelay(USB_PHY_STEP_US);
  modifyreg32(PP502X_USB_R60, 0, USB_R60_STROBE);
  up_udelay(USB_PHY_STEP_US);
  modifyreg32(PP502X_USB_R60, USB_R60_NIBBLE, 0x4);
  up_udelay(USB_PHY_STEP_US);
  modifyreg32(PP502X_USB_R60, USB_R60_STROBE, 0);
  up_udelay(USB_PHY_STEP_US);
  modifyreg32(PP502X_USB_R60, USB_R60_NIBBLE, 0);
  up_udelay(USB_PHY_STEP_US);
  modifyreg32(PP502X_USB_R60, 0, USB_R60_STROBE);
  up_udelay(USB_PHY_STEP_US);

  pp502x_usb_pulse(PP502X_USB_R28, USB_R28_PHY_RESET_B11);

  return pp502x_usb_waitready();
}

/****************************************************************************
 * Name: pp502x_usb_poweroff
 *
 * Description:
 *   The stock detach: a pulse of the PHY reset, then the device enable and
 *   INIT_USB go off.
 *
 ****************************************************************************/

static void pp502x_usb_poweroff(void)
{
  pp502x_usb_pulse(PP502X_USB_R28, USB_R28_PHY_RESET_B16);
  modifyreg32(PP502X_DEV_EN, DEV_USB1, 0);
  modifyreg32(PP502X_DEV_INIT2, USB_INIT2_USB, 0);
}

/****************************************************************************
 * Name: pp502x_usb_ci_cable
 ****************************************************************************/

static bool pp502x_usb_ci_cable(FAR struct pp502x_ci_lower_s *lower)
{
  return (getreg32(PP502X_USB_GPIOL(USB_GPIO_INPUT_VAL)) &
          USB_VBUS_PIN) != 0;
}

/****************************************************************************
 * Name: pp502x_usb_up
 *
 * Description:
 *   Power the block, reset the controller, run the PHY sequence and start
 *   the core.
 *
 ****************************************************************************/

static int pp502x_usb_up(void)
{
  int ret;

  ret = pp502x_usb_poweron();
  if (ret == OK)
    {
      ret = pp502x_ci_reset();
    }

  if (ret == OK)
    {
      ret = pp502x_usb_phyinit();
    }

  if (ret == OK)
    {
      ret = pp502x_ci_start();
    }

  if (ret < 0)
    {
      pp502x_usb_poweroff();
      return ret;
    }

  g_powered = true;
  return OK;
}

/****************************************************************************
 * Name: pp502x_usb_down
 ****************************************************************************/

static void pp502x_usb_down(void)
{
  pp502x_ci_stop();
  pp502x_usb_poweroff();
  g_powered = false;
}

/****************************************************************************
 * Name: pp502x_usb_work
 *
 * Description:
 *   Bring the block to the state the cable and the class driver call for:
 *   powered and running while 5 V is present and a class driver is bound,
 *   off otherwise.  A system error of the controller restarts it.
 *
 ****************************************************************************/

static void pp502x_usb_work(FAR void *arg)
{
  bool want = pp502x_usb_ci_cable(&g_lower) && pp502x_ci_bound();

  if (g_powered && (!want || pp502x_ci_fault()))
    {
      pp502x_usb_down();
    }

  if (want && !g_powered)
    {
      if (pp502x_usb_up() < 0)
        {
          if (g_retries++ < USB_CI_MAX_RETRIES)
            {
              pp502x_usb_schedule(USB_CI_RETRY_MS);
            }
        }
      else
        {
          g_retries = 0;
        }
    }
}

/****************************************************************************
 * Name: pp502x_usb_schedule
 ****************************************************************************/

static void pp502x_usb_schedule(unsigned int delay_ms)
{
  work_queue(LPWORK, &g_work, pp502x_usb_work, NULL, MSEC2TICK(delay_ms));
}

/****************************************************************************
 * Name: pp502x_usb_cableisr
 *
 * Description:
 *   The pin interrupt is a level.  It is re-armed for the opposite level
 *   before it is cleared, so the next change fires it.  A change restarts
 *   the debounce time.
 *
 ****************************************************************************/

static int pp502x_usb_cableisr(int irq, FAR void *context, FAR void *arg)
{
  if ((getreg32(PP502X_USB_GPIOL(USB_GPIO_INT_STAT)) & USB_VBUS_PIN) == 0)
    {
      return OK;
    }

  if (pp502x_usb_ci_cable(&g_lower))
    {
      modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_LEV), USB_VBUS_PIN, 0);
    }
  else
    {
      modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_LEV), 0, USB_VBUS_PIN);
    }

  putreg32(USB_VBUS_PIN, PP502X_USB_GPIOL(USB_GPIO_INT_CLR));

  g_retries = 0;
  pp502x_usb_schedule(CONFIG_PP502X_USBDEV_DEBOUNCE_MS);
  return OK;
}

/****************************************************************************
 * Name: pp502x_usb_cablearm
 *
 * Description:
 *   Arm the cable-detect interrupt for the level opposite to the present
 *   one, or disarm it.
 *
 ****************************************************************************/

static void pp502x_usb_cablearm(bool arm)
{
  irqstate_t flags = enter_critical_section();

  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_EN), USB_VBUS_PIN, 0);

  if (!arm)
    {
      up_disable_irq(PP502X_IRQ_GPIO2);
      irq_detach(PP502X_IRQ_GPIO2);
      g_armed = false;
      leave_critical_section(flags);
      return;
    }

  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_ENABLE), 0, USB_VBUS_PIN);
  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_OUTPUT_EN), USB_VBUS_PIN, 0);

  if (pp502x_usb_ci_cable(&g_lower))
    {
      modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_LEV), USB_VBUS_PIN, 0);
    }
  else
    {
      modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_LEV), 0, USB_VBUS_PIN);
    }

  putreg32(USB_VBUS_PIN, PP502X_USB_GPIOL(USB_GPIO_INT_CLR));
  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_INT_EN), 0, USB_VBUS_PIN);

  irq_attach(PP502X_IRQ_GPIO2, pp502x_usb_cableisr, NULL);
  up_enable_irq(PP502X_IRQ_GPIO2);
  g_armed = true;

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_usb_ci_current
 *
 * Description:
 *   Map the current the host allows to the three charger pins as the stock
 *   firmware does: below 100 mA the charger is suspended, 100 to 499 mA
 *   leaves HPWR low, 500 mA and up sets it, and 1000 mA and up also raises
 *   the limit with CLDIS.
 *
 ****************************************************************************/

static void pp502x_usb_ci_current(FAR struct pp502x_ci_lower_s *lower,
                                  unsigned int ma)
{
  uint32_t hpwr = ma >= 500 ? USB_HPWR_PIN : 0;
  uint32_t susp = ma < 100 ? USB_SUSP_PIN : 0;
  uint32_t cldis = ma >= 1000 ? USB_GPO32_CLDIS : 0;
  irqstate_t flags = enter_critical_section();

  modifyreg32(PP502X_USB_GPIOA(USB_GPIO_ENABLE), 0, USB_HPWR_PIN);
  modifyreg32(PP502X_USB_GPIOA(USB_GPIO_OUTPUT_EN), 0, USB_HPWR_PIN);
  putreg32((USB_HPWR_PIN << 8) | hpwr,
           PP502X_USB_GPIOA(USB_GPIO_OUTPUT_VAL) + USB_GPIO_BITWISE);
  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_ENABLE), 0, USB_SUSP_PIN);
  modifyreg32(PP502X_USB_GPIOL(USB_GPIO_OUTPUT_EN), 0, USB_SUSP_PIN);
  putreg32((USB_SUSP_PIN << 8) | susp,
           PP502X_USB_GPIOL(USB_GPIO_OUTPUT_VAL) + USB_GPIO_BITWISE);
  if (cldis != 0)
    {
      modifyreg32(PP502X_GPO32_ENABLE, 0, USB_GPO32_CLDIS);
    }

  modifyreg32(PP502X_GPO32_VAL, USB_GPO32_CLDIS, cldis);
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_usb_ci_event
 *
 * Description:
 *   What the core reports.  A class driver that registers arms the cable
 *   interrupt and starts the first evaluation; one that goes away stops the
 *   block.
 *
 ****************************************************************************/

static void pp502x_usb_ci_event(FAR struct pp502x_ci_lower_s *lower,
                                unsigned int ev)
{
  switch (ev)
    {
      case PP502X_CI_EV_BOUND:
        g_retries = 0;
        pp502x_usb_cablearm(true);
        pp502x_usb_schedule(0);
        break;

      case PP502X_CI_EV_UNBOUND:
        pp502x_usb_cablearm(false);
        work_cancel(LPWORK, &g_work);
        if (g_powered)
          {
            pp502x_usb_down();
          }
        break;

      case PP502X_CI_EV_PULLUP:
        if (g_armed)
          {
            pp502x_usb_schedule(0);
          }
        break;

      case PP502X_CI_EV_FAULT:
        pp502x_usb_schedule(0);
        break;

      default:
        break;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_usbinitialize
 *
 * Description:
 *   Called by up_initialize() when USB device support is configured.
 *
 ****************************************************************************/

void arm_usbinitialize(void)
{
  pp502x_ci_initialize(&g_lower);
#ifdef CONFIG_PP502X_USBDEV_CI_DEBUG
  pp502x_ci_dbg_initialize();
#endif
}

/****************************************************************************
 * Name: arm_usbuninitialize
 ****************************************************************************/

void arm_usbuninitialize(void)
{
  pp502x_usb_cablearm(false);
  pp502x_usb_poweroff();
}
