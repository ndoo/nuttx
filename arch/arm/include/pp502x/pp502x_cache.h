/****************************************************************************
 * arch/arm/include/pp502x/pp502x_cache.h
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

#ifndef __ARCH_ARM_INCLUDE_PP502X_PP502X_CACHE_H
#define __ARCH_ARM_INCLUDE_PP502X_PP502X_CACHE_H

/* CPU cache of the PP502x, as the stock firmware sets it up.  The cache
 * is write-back, 8 KiB with 16 byte lines, and the hardware only operates on
 * the whole cache: clean (write back every dirty line) and clean plus
 * invalidate.  The range calls below therefore run the whole-cache
 * operation, and no call discards a line without writing it back, so a dirty
 * neighbour of a partial line is never lost.  Addresses at or above
 * 0x40000000 (IRAM and the registers) are not cached and the range calls
 * return at once for them.
 *
 * A buffer that a bus master writes must start on a CACHE_LINE boundary and
 * own whole lines, because a line the CPU touches during the transfer is
 * written back over the data.
 *
 * Without a running cache every call does nothing, so callers need no
 * configuration test.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define PP502X_CACHE_LINESIZE   16

#define PP502X_CACHE_ALIGN(n)   (((n) + PP502X_CACHE_LINESIZE - 1) & \
                                 ~(PP502X_CACHE_LINESIZE - 1))

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#undef EXTERN
#if defined(__cplusplus)
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

/****************************************************************************
 * Name: pp502x_cache_init
 *
 * Description:
 *   Turn the cache on in the stock order.  Called once by the start-up code
 *   of the main core, after the image copy and the remap and before BSS is
 *   cleared, so it uses no static data.  The other core stays asleep.
 *
 ****************************************************************************/

void pp502x_cache_init(void);

/****************************************************************************
 * Name: pp502x_cache_disable
 *
 * Description:
 *   Write everything back and turn the cache off, for a hand-off to code
 *   that expects it off.
 *
 ****************************************************************************/

void pp502x_cache_disable(void);

/****************************************************************************
 * Name: pp502x_cache_enabled
 ****************************************************************************/

bool pp502x_cache_enabled(void);

/****************************************************************************
 * Name: pp502x_cache_clean_all, pp502x_cache_flush_all
 *
 * Description:
 *   Write back every dirty line (clean), or write back and then invalidate
 *   every line (flush).  Interrupts are masked for the operation.
 *
 ****************************************************************************/

void pp502x_cache_clean_all(void);
void pp502x_cache_flush_all(void);

/****************************************************************************
 * Name: pp502x_cache_clean, pp502x_cache_flush
 *
 * Description:
 *   Make memory current for a bus master that reads [addr, addr + len)
 *   (clean), or drop the lines of the range after writing everything back
 *   (flush), for a bus master that wrote the range.  Both run the
 *   whole-cache operation.
 *
 ****************************************************************************/

void pp502x_cache_clean(FAR const void *addr, size_t len);
void pp502x_cache_flush(FAR const void *addr, size_t len);

/****************************************************************************
 * Name: pp502x_cache_invalidate, pp502x_cache_invalidate_all
 *
 * Description:
 *   The discard calls.  The hardware has no discard that skips the write
 *   back, so these are the flush calls: a partial line at either end of the
 *   range cannot lose a neighbour's data.
 *
 ****************************************************************************/

static inline void pp502x_cache_invalidate(FAR const void *addr, size_t len)
{
  pp502x_cache_flush(addr, len);
}

static inline void pp502x_cache_invalidate_all(void)
{
  pp502x_cache_flush_all();
}

#undef EXTERN
#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_INCLUDE_PP502X_PP502X_CACHE_H */
