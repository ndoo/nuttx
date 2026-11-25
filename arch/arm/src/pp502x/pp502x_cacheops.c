/****************************************************************************
 * arch/arm/src/pp502x/pp502x_cacheops.c
 *
 * SPDX-License-Identifier: Apache-2.0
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <arch/chip/pp502x_cache.h>

#include "chip.h"
#include "arm_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PP502X_CACHEOP_IRAM     (PP502X_IRAM_BASE + 0x1e000)
#define PP502X_CACHE_CACHEABLE  0x40000000   /* Addresses below are cached */
#define PP502X_CACHE_OP_CLEAN   0x00000fc2   /* Write back dirty lines */
#define PP502X_CACHE_OP_FLUSH   0x00000fc6   /* Write back, then invalidate */

/* r0: the CACHE_OPERATION word.  The routine runs from IRAM so that no
 * instruction is fetched through the cache during the operation.  The wait
 * for BUSY is bounded.
 */

__asm__
(
  "  .arm\n"
  "  .section .text.pp502x_cacheop,\"ax\",%progbits\n"
  "  .align 2\n"
  "  .globl pp502x_cacheop_start\n"
  "pp502x_cacheop_start:\n"
  "  ldr   r3, =0xf000f044\n"
  "  ldr   r2, =0x6000c000\n"
  "  ldr   ip, =0x100000\n"
  "  str   r0, [r3]\n"
  "1:\n"
  "  ldr   r3, [r2]\n"
  "  tst   r3, #0x8000\n"
  "  beq   2f\n"
  "  subs  ip, ip, #1\n"
  "  bne   1b\n"
  "2:\n"
  "  nop\n"
  "  nop\n"
  "  nop\n"
  "  nop\n"
  "  bx    lr\n"
  "  .ltorg\n"
  "  .globl pp502x_cacheop_end\n"
  "pp502x_cacheop_end:\n"
  "  .text\n"
);

extern const uint32_t pp502x_cacheop_start[];
extern const uint32_t pp502x_cacheop_end[];

/****************************************************************************
 * Private Data
 ****************************************************************************/

static bool g_cacheop_ready;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void pp502x_cache_op(uint32_t op)
{
  irqstate_t flags;

  flags = up_irq_save();
  if (!g_cacheop_ready)
    {
      volatile uint32_t *iram = (volatile uint32_t *)PP502X_CACHEOP_IRAM;
      const uint32_t *src = pp502x_cacheop_start;

      while (src < pp502x_cacheop_end)
        {
          *iram++ = *src++;
        }

      g_cacheop_ready = true;
    }

  if ((getreg32(PP502X_CACHE_CTL) & PP502X_CACHE_CTL_ENABLE) != 0)
    {
      ((void (*)(uint32_t))PP502X_CACHEOP_IRAM)(op);
    }

  up_irq_restore(flags);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void pp502x_cache_clean(const void *addr, size_t len)
{
  if (len > 0 && (uintptr_t)addr < PP502X_CACHE_CACHEABLE)
    {
      pp502x_cache_op(PP502X_CACHE_OP_CLEAN);
    }
}

void pp502x_cache_flush(const void *addr, size_t len)
{
  if (len > 0 && (uintptr_t)addr < PP502X_CACHE_CACHEABLE)
    {
      pp502x_cache_op(PP502X_CACHE_OP_FLUSH);
    }
}
