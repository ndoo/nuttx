/****************************************************************************
 * include/nuttx/usb/pp502x_usb_ci.h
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

#ifndef __INCLUDE_NUTTX_USB_PP502X_USB_CI_H
#define __INCLUDE_NUTTX_USB_PP502X_USB_CI_H

/* Interface between the ChipIdea/ARC device controller core
 * (drivers/usbdev/pp502x_usb_ci.c) and the code of the chip that owns it:
 * where the registers and the queue heads are, how addresses map to what the
 * controller masters, and the power, PHY and cable sequence that only the
 * chip knows.  The core reads the registers by offset from the base it is
 * given and has no other knowledge of the chip.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <nuttx/usb/usbdev.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Endpoint 0 and two more, each with an IN and an OUT pipe */

#define PP502X_CI_NEP           3
#define PP502X_CI_NPIPE         (2 * PP502X_CI_NEP)

/* The isochronous OUT ring of a pipe (pp502x_ci_isostart()) */

#define PP502X_CI_ISO_MAXSLOTS  32
#define PP502X_CI_ISO_SLOTALIGN 16        /* The slots are cache lines */

/* struct pp502x_ci_lower_s flags */

#define PP502X_CI_FORCEFS       (1 << 0)  /* PORTSC.PFSC before the run bit */

/* struct pp502x_ci_tuning_s: leave the register as the reset made it */

#define PP502X_CI_KEEP          0xffffffffu

/* Events the core reports through struct pp502x_ci_lower_s.event */

#define PP502X_CI_EV_BOUND      1         /* A class driver registered */
#define PP502X_CI_EV_UNBOUND    2         /* ... and is about to go */
#define PP502X_CI_EV_PULLUP     3         /* The class asked for the pull-up */
#define PP502X_CI_EV_FAULT      4         /* USBSTS.SEI: restart the block */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Registers written after each controller reset.  usbmode holds the bits
 * other than the mode field (SLOM, SDIS).
 */

struct pp502x_ci_tuning_s
{
  uint32_t usbmode;
  uint32_t itc;                 /* USBCMD interrupt threshold, 0 immediate */
  uint32_t txfill;              /* TXFILLTUNING, or PP502X_CI_KEEP */
  uint32_t burst;               /* BURSTSIZE, or PP502X_CI_KEEP */
};

struct pp502x_ci_lower_s
{
  uintptr_t base;               /* Controller registers */
  int       irq;                /* Controller interrupt */
  FAR void *qhmem;              /* Queue heads, descriptors and the control
                                 * buffer; 2048 byte aligned, 576 bytes plus
                                 * ep0buf */
  uint32_t  physlimit;          /* A CPU address below this is mapped by */
  uint32_t  physoffset;         /* adding this to get the bus address */
  uint16_t  ep0buf;             /* Bytes of the control data buffer */
  uint8_t   flags;
  struct pp502x_ci_tuning_s tuning;

  /* True while 5 V is present on the connector */

  CODE bool (*cable)(FAR struct pp502x_ci_lower_s *lower);

  /* Data cache maintenance of a transfer buffer in SDRAM: clean before the
   * controller reads it, invalidate before and after it writes it.  Both are
   * required; they do nothing where there is no cache.
   */

  CODE void (*clean)(FAR const void *addr, size_t len);
  CODE void (*invalidate)(FAR const void *addr, size_t len);

  /* One of PP502X_CI_EV_*.  BOUND and UNBOUND come from the class driver's
   * context and may sleep; PULLUP and FAULT may come from an interrupt
   * handler.
   */

  CODE void (*event)(FAR struct pp502x_ci_lower_s *lower,
                     unsigned int ev);

  /* The current the host allows, in mA, at every change of the budget (an
   * interrupt handler may call it): 0 to 99 suspends the charger, 100 to 499
   * and 500 to 999 pick the two limits of the charger and 1000 and up the
   * raised one.
   */

  CODE void (*current)(FAR struct pp502x_ci_lower_s *lower, unsigned int ma);
};

/* What the core counted and what the controller shows, for a diagnostic.
 * The register words are zero unless the block is running.
 */

struct pp502x_ci_stats_s
{
  bool     bound;
  bool     cable;
  bool     running;
  bool     pullup;
  bool     fault;
  uint8_t  speed;               /* USB_SPEED_* */
  uint8_t  address;
  uint8_t  config;
  uint8_t  setup[8];            /* The last SETUP packet */
  uint32_t busresets;
  uint32_t setups;
  uint32_t starts;
  uint32_t tderrors;            /* Descriptors that ended in error */
  uint32_t usberrors;           /* USBSTS.UEI */
  uint32_t syserrors;           /* USBSTS.SEI */
  uint32_t primeerrors;         /* Pipes that did not prime */
  uint32_t timeouts;            /* Bounded waits that ran out */
  uint32_t recovers;            /* Event timeouts that found pipes active */
  uint32_t reprimes;            /* Pipes primed again (timeout, tx error) */
  uint32_t unaligned;           /* OUT buffers in SDRAM off a cache line */
  uint16_t ma;                  /* The current allowed now */
  uint16_t extra;               /* Extra current of the Apple request */
  uint16_t sleepma;             /* Sleep current of the Apple request */
  bool     suspended;
  uint32_t submits[PP502X_CI_NPIPE];
  uint32_t completes[PP502X_CI_NPIPE];

  /* Per pipe: a transfer is primed, a request waits */

  uint8_t  busy[PP502X_CI_NPIPE];
  uint8_t  queued[PP502X_CI_NPIPE];
  uint32_t usbcmd;
  uint32_t usbsts;
  uint32_t usbintr;
  uint32_t portsc;
  uint32_t usbmode;
  uint32_t dccparams;
  uint32_t frindex;
  uint32_t endptstat;
  uint32_t endptcomplete;
  uint32_t qhtoken[PP502X_CI_NPIPE];
  uint32_t qhnext[PP502X_CI_NPIPE];
  uint32_t qhcur[PP502X_CI_NPIPE];
  uint32_t dtdtoken[PP502X_CI_NPIPE];
  uint32_t id;                  /* Identification and capability words */
  uint32_t hwgeneral;
  uint32_t hwhost;
  uint32_t hwdevice;
  uint32_t hwtxbuf;
  uint32_t hwrxbuf;
  uint32_t dcivers;
  uint32_t txfill;
  uint32_t burst;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

/****************************************************************************
 * Name: pp502x_ci_initialize
 *
 * Description:
 *   Keep the lower half and attach the interrupt handler.  The block stays
 *   stopped: the chip layer powers it, resets it and starts it when a class
 *   driver is bound and the cable is present.
 *
 ****************************************************************************/

int pp502x_ci_initialize(FAR struct pp502x_ci_lower_s *lower);

/****************************************************************************
 * Name: pp502x_ci_reset
 *
 * Description:
 *   Controller reset: the run bit off, 50 ms, then USBCMD.RST until it
 *   clears.  Sleeps.  -ETIMEDOUT if it does not clear.
 *
 ****************************************************************************/

int pp502x_ci_reset(void);

/****************************************************************************
 * Name: pp502x_ci_start
 *
 * Description:
 *   Write the mode and tuning registers, build the queue heads, enable the
 *   interrupts and, when the class asked for it, set the run bit.  Runs
 *   after the controller reset and the PHY sequence.
 *
 ****************************************************************************/

int pp502x_ci_start(void);

/****************************************************************************
 * Name: pp502x_ci_stop
 *
 * Description:
 *   Run bit off, interrupts off, every request completed with -ESHUTDOWN
 *   and the class driver told of the disconnect.  The chip layer removes
 *   the power afterwards.
 *
 ****************************************************************************/

void pp502x_ci_stop(void);

/****************************************************************************
 * Name: pp502x_ci_bound, pp502x_ci_fault
 *
 * Description:
 *   A class driver is registered; the controller reported a system error
 *   since the last start.
 *
 ****************************************************************************/

bool pp502x_ci_bound(void);
bool pp502x_ci_fault(void);

/****************************************************************************
 * Name: pp502x_ci_getstats
 *
 * Description:
 *   Copy the counters and read the registers, without side effects.  Safe
 *   from any context but an interrupt handler.
 *
 ****************************************************************************/

int pp502x_ci_getstats(FAR struct pp502x_ci_stats_s *stats);

/****************************************************************************
 * Name: pp502x_ci_isostart, pp502x_ci_isostop, pp502x_ci_isostats
 *
 * Description:
 *   Receive isochronous OUT packets on a configured isochronous endpoint
 *   without requests: a ring of nslots descriptors, each for one packet of
 *   up to slotsize bytes into its own slot of buf, is primed once and
 *   armed again as each retires.  cb gets every packet, from the interrupt
 *   handler, with the bytes received and the descriptor status (zero or the
 *   error bits); the data is valid for the call only.  The work of the
 *   call has to be short.  If the controller runs out of armed descriptors
 *   (an interrupt held off for nslots packets) the pipe is primed again at
 *   the oldest one and the packets in between are lost.
 *
 *   buf is slotsize * nslots bytes, aligned to PP502X_CI_ISO_SLOTALIGN, and
 *   slotsize is a multiple of it.  isostop is idempotent and safe from an
 *   interrupt handler; the pipe's requests are cancelled by the endpoint's
 *   disable as before.
 *
 ****************************************************************************/

typedef void (*pp502x_ci_isocb_t)(FAR void *arg, FAR const uint8_t *data,
                                  uint32_t len, uint32_t status);

/* More than PP502X_CI_ISO_STORM completions with an error bit within
 * PP502X_CI_ISO_WINDOW_MS stop the ring in the interrupt handler (a fault);
 * the class decides whether to start it again.
 */

#define PP502X_CI_ISO_STORM     64
#define PP502X_CI_ISO_WINDOW_MS 100

/* The words pp502x_ci_isodbg() returns: what the controller did at the
 * first completions of the last ring and at its first error
 */

#define PP502X_CI_ISODBG_WORDS  32
#define PP502X_CI_ISODBG_N      0         /* Completions recorded (<= 8) */
#define PP502X_CI_ISODBG_TOKEN  1         /* [8] token of each, as retired */
#define PP502X_CI_ISODBG_FRAME  9         /* [8] FRINDEX at each */
#define PP502X_CI_ISODBG_SNAP   17        /* 1 when the words below are set */
#define PP502X_CI_ISODBG_QHCAP  18        /* queue head: capabilities */
#define PP502X_CI_ISODBG_QHCUR  19        /* current descriptor */
#define PP502X_CI_ISODBG_QHNEXT 20        /* overlay next pointer */
#define PP502X_CI_ISODBG_QHTOK  21        /* overlay token */
#define PP502X_CI_ISODBG_CTRL   22        /* ENDPTCTRLn */
#define PP502X_CI_ISODBG_STAT   23        /* ENDPTSTATUS */
#define PP502X_CI_ISODBG_COMP   24        /* ENDPTCOMPLETE before the ack */
#define PP502X_CI_ISODBG_USBSTS 25        /* USBSTS at the interrupt */
#define PP502X_CI_ISODBG_FRNOW  26        /* FRINDEX at the first error */
#define PP502X_CI_ISODBG_PORTSC 27
#define PP502X_CI_ISODBG_USBCMD 28
#define PP502X_CI_ISODBG_ERRTOK 29        /* token of the first error */
#define PP502X_CI_ISODBG_HEAD   30        /* isohead, nslots << 8 */
#define PP502X_CI_ISODBG_BUF0   31        /* buffer pointer of that one */

struct pp502x_ci_isostats_s
{
  bool     active;              /* The ring runs */
  uint32_t faults;              /* Rings stopped for an error storm */
  uint32_t packets;             /* Descriptors retired */
  uint32_t bytes;
  uint32_t empty;               /* Of them zero-length packets */
  uint32_t errors;              /* Retired with an error bit */
  uint32_t resyncs;             /* Pipe primed again after running dry */
  uint32_t late;                /* Most descriptors retired in one interrupt */
};

int  pp502x_ci_isostart(FAR struct usbdev_ep_s *ep, FAR uint8_t *buf,
                        uint32_t slotsize, unsigned int nslots,
                        pp502x_ci_isocb_t cb, FAR void *arg);
void pp502x_ci_isostop(FAR struct usbdev_ep_s *ep);
void pp502x_ci_isostats(FAR struct pp502x_ci_isostats_s *stats);
void pp502x_ci_isodbg(FAR uint32_t *words);

/****************************************************************************
 * Name: pp502x_ci_dbg_initialize
 *
 * Description:
 *   Register /proc/usb.  Present with CONFIG_PP502X_USBDEV_CI_DEBUG, which
 *   also provides the calls of pp502x_usbdev.h that read the state.
 *
 ****************************************************************************/

#ifdef CONFIG_PP502X_USBDEV_CI_DEBUG
void pp502x_ci_dbg_initialize(void);
#endif

#undef EXTERN
#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_USB_PP502X_USB_CI_H */
