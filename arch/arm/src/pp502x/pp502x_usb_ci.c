/****************************************************************************
 * drivers/usbdev/pp502x_usb_ci.c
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

/* ChipIdea/ARC USB device controller core for the PP502x.
 *
 * Derived from the Apache-2.0 NuttX drivers for the same controller family:
 * arch/arm/src/lpc31xx/lpc31_usbdev.c (the request queue, the descriptor
 * and prime sequence, SETUP read with the tripwire, the completion and
 * interrupt handlers, the endpoint and device operations, the bus reset),
 * arch/arm/src/lpc43xx/lpc43_usb0dev.c (the control transfer states and the
 * data stage of a host-to-device request) and arch/arm/src/imxrt/
 * imxrt_usbdev.c (the points where the data cache is maintained, in
 * ci_cacheprep).  The changes against them: registers and addresses go
 * through the lower half (pp502x_usb_ci.h) so the core has no chip
 * knowledge; every wait is bounded; a descriptor that ended in error fails
 * its request; a zero-length IN request is sent; a cancel removes one
 * request; the control status stage is armed together with the data stage
 * and a request may answer later (-EINPROGRESS); the run bit and the
 * interrupt are set by the chip layer, not at registration; the stock
 * recovery (a transaction error on an IN pipe is primed again, and an
 * interval without an interrupt flushes and primes the active pipes again).
 *
 * There is one transfer descriptor per pipe and a descriptor is never
 * appended to a queue that the controller is walking.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/signal.h>
#include <nuttx/wqueue.h>
#include <nuttx/usb/usb.h>
#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/pp502x_usb_ci.h>

#include "pp502x_usb_ci_regs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_USBDEV_EP0_MAXSIZE
#  define CONFIG_USBDEV_EP0_MAXSIZE 64
#endif

/* The ordering read before a doorbell */

#define CI_BARRIER(x)           ((void)(x))

/* Pipes: pipe = 2 * endpoint + (IN ? 1 : 0) */

#define CI_EP0_OUT              0
#define CI_EP0_IN               1

#define CI_PIPE_ISIN(p)         (((p) & 1) != 0)
#define CI_PIPE_MASK(p)         (CI_PIPE_ISIN(p) ? \
                                 (1u << (16 + ((p) >> 1))) : \
                                 (1u << ((p) >> 1)))
#define CI_PIPE_ALL             0x00070007

/* Bounds, in microseconds or milliseconds as named */

#define CI_STEP_US              10
#define CI_PRIME_WAIT_US        10000
#define CI_FLUSH_WAIT_US        10000
#define CI_RESET_WAIT_US        100000
#define CI_RUNSTOP_MS           50
#define CI_SETUP_TRIES          8
#define CI_FLUSH_TRIES          3
#define CI_ADDR_SPINS           20000

/* The stock firmware waits 1000 ms for an event, and then flushes and primes
 * again every active pipe; a transaction error on an IN pipe is armed and
 * primed again.  The retries of one request are bounded here.
 */

#define CI_EVENT_TIMEOUT_MS     1000
#define CI_XACT_RETRIES         8
#define CI_CACHE_LINE           16

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Hardware structures: a descriptor is 32 bytes and 32 byte aligned, a
 * queue head is 64 bytes.  The last word of a descriptor is not read by the
 * controller and holds the length that was queued.
 */

struct pp502x_ci_dtd_s
{
  volatile uint32_t next;
  volatile uint32_t token;
  volatile uint32_t buf[5];
  uint32_t          xfer;
};

struct pp502x_ci_qh_s
{
  volatile uint32_t cap;
  volatile uint32_t cur;
  volatile uint32_t next;
  volatile uint32_t token;
  volatile uint32_t buf[5];
  uint32_t          resv;
  volatile uint32_t setup[2];
  uint32_t          pad[4];
};

/* The memory the lower half provides, from a 2048 byte boundary */

struct pp502x_ci_mem_s
{
  struct pp502x_ci_qh_s  qh[PP502X_CI_NPIPE];
  struct pp502x_ci_dtd_s dtd[PP502X_CI_NPIPE];
  struct pp502x_ci_dtd_s isodtd[PP502X_CI_ISO_MAXSLOTS];
  uint8_t                ep0buf[1];
};

struct pp502x_ci_req_s
{
  struct usbdev_req_s     req;
  struct pp502x_ci_req_s *flink;
};

struct pp502x_ci_s;

struct pp502x_ci_ep_s
{
  struct usbdev_ep_s      ep;           /* Must be first */
  struct pp502x_ci_s     *dev;
  struct pp502x_ci_req_s *head;
  struct pp502x_ci_req_s *tail;
  uint32_t                xfrd;         /* Bytes moved by the first descriptor
                                         * of a control data stage */
  uint8_t                 pipe;
  uint8_t                 rearms;       /* Transaction error retries */
  bool                    busy;         /* A descriptor is primed */
  bool                    zlp;          /* A zero-length packet is owed */
  bool                    stalled;
  bool                    configured;

  /* The isochronous OUT ring (pp502x_ci_isostart()) */

  bool                    iso;
  uint8_t                 isohead;      /* Oldest armed descriptor */
  uint8_t                 isonslots;
  uint16_t                isoslot;      /* Bytes of a slot */
  FAR uint8_t            *isobuf;
  pp502x_ci_isocb_t       isocb;
  FAR void               *isoarg;
};

enum pp502x_ci_ep0state_e
{
  CI_EP0_IDLE = 0,                      /* No control transfer */
  CI_EP0_DATAOUT,                       /* Receiving the data stage */
  CI_EP0_DISPATCH,                      /* The class is deciding */
  CI_EP0_DATAIN,                        /* Data stage out, status armed */
  CI_EP0_STATUSIN                       /* Status stage out */
};

struct pp502x_ci_s
{
  struct usbdev_s          usbdev;      /* Must be first */
  FAR struct usbdevclass_driver_s *driver;
  FAR struct pp502x_ci_lower_s *lower;
  FAR struct pp502x_ci_mem_s *mem;
  struct pp502x_ci_ep_s    eplist[PP502X_CI_NPIPE];
  struct usbdev_ep_s       phantom;     /* Notification endpoint, no pipe */
  FAR struct pp502x_ci_req_s *ep0req;   /* Class request being answered */
  struct usb_ctrlreq_s     ctrl;
  uint32_t                 epavail;
  uint16_t                 wlen;
  uint8_t                  ep0state;
  uint8_t                  paddr;
  uint8_t                  address;
  uint8_t                  config;
  bool                     datain;      /* The request has a data stage in */
  bool                     paddrpending;
  bool                     running;
  bool                     pullup;
  bool                     selfpowered;
  bool                     fault;
  uint8_t                  lastsetup[8];
  uint32_t                 busresets;
  uint32_t                 setups;
  uint32_t                 starts;
  uint32_t                 tderrors;
  uint32_t                 usberrors;
  uint32_t                 syserrors;
  uint32_t                 primeerrors;
  uint32_t                 timeouts;
  uint32_t                 recovers;    /* Event timeouts that found pipes
                                         * active */
  uint32_t                 reprimes;    /* Pipes primed again */
  uint32_t                 unaligned;   /* SDRAM buffers off a cache line */
  uint16_t                 ma;          /* The current allowed now */
  uint16_t                 extra;       /* Apple request: extra current */
  uint16_t                 sleepma;     /* Apple request: sleep current */
  bool                     suspended;
  clock_t                  lastevent;   /* Tick of the last interrupt */
  struct work_s            recwork;
  uint32_t                 submits[PP502X_CI_NPIPE];
  uint32_t                 completes[PP502X_CI_NPIPE];
  struct pp502x_ci_isostats_s isostats;
  uint32_t                 isodbg[PP502X_CI_ISODBG_WORDS];
  uint32_t                 laststs;     /* USBSTS at the last interrupt */
  uint32_t                 lastcomp;    /* ENDPTCOMPLETE at the last one */
  clock_t                  isowin;      /* Start of the error window */
  uint32_t                 isowinerr;   /* Error completions in it */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  ci_epconfigure(FAR struct usbdev_ep_s *ep,
                           FAR const struct usb_epdesc_s *desc, bool last);
static int  ci_epdisable(FAR struct usbdev_ep_s *ep);
static FAR struct usbdev_req_s *ci_epallocreq(FAR struct usbdev_ep_s *ep);
static void ci_epfreereq(FAR struct usbdev_ep_s *ep,
                         FAR struct usbdev_req_s *req);
static FAR void *ci_epallocbuffer(FAR struct usbdev_ep_s *ep,
                                  uint16_t nbytes);
static void ci_epfreebuffer(FAR struct usbdev_ep_s *ep, FAR void *buf);
static int  ci_epsubmit(FAR struct usbdev_ep_s *ep,
                        FAR struct usbdev_req_s *req);
static int  ci_epcancel(FAR struct usbdev_ep_s *ep,
                        FAR struct usbdev_req_s *req);
static int  ci_epstall(FAR struct usbdev_ep_s *ep, bool resume);
static int  ci_phconfigure(FAR struct usbdev_ep_s *ep,
                           FAR const struct usb_epdesc_s *desc, bool last);
static int  ci_phdisable(FAR struct usbdev_ep_s *ep);
static int  ci_phsubmit(FAR struct usbdev_ep_s *ep,
                        FAR struct usbdev_req_s *req);
static int  ci_phcancel(FAR struct usbdev_ep_s *ep,
                        FAR struct usbdev_req_s *req);
static int  ci_phstall(FAR struct usbdev_ep_s *ep, bool resume);

static FAR struct usbdev_ep_s *ci_allocep(FAR struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype);
static void ci_freeep(FAR struct usbdev_s *dev, FAR struct usbdev_ep_s *ep);
static int  ci_getframe(FAR struct usbdev_s *dev);
static int  ci_wakeup(FAR struct usbdev_s *dev);
static int  ci_selfpowered(FAR struct usbdev_s *dev, bool selfpowered);
static int  ci_pullup(FAR struct usbdev_s *dev, bool enable);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct pp502x_ci_s g_ci;

static const struct usbdev_epops_s g_epops =
{
  .configure   = ci_epconfigure,
  .disable     = ci_epdisable,
  .allocreq    = ci_epallocreq,
  .freereq     = ci_epfreereq,
  .allocbuffer = ci_epallocbuffer,
  .freebuffer  = ci_epfreebuffer,
  .submit      = ci_epsubmit,
  .cancel      = ci_epcancel,
  .stall       = ci_epstall,
};

static const struct usbdev_epops_s g_phantomops =
{
  .configure   = ci_phconfigure,
  .disable     = ci_phdisable,
  .allocreq    = ci_epallocreq,
  .freereq     = ci_epfreereq,
  .allocbuffer = ci_epallocbuffer,
  .freebuffer  = ci_epfreebuffer,
  .submit      = ci_phsubmit,
  .cancel      = ci_phcancel,
  .stall       = ci_phstall,
};

static const struct usbdev_ops_s g_devops =
{
  .allocep     = ci_allocep,
  .freeep      = ci_freeep,
  .getframe    = ci_getframe,
  .wakeup      = ci_wakeup,
  .selfpowered = ci_selfpowered,
  .pullup      = ci_pullup,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ci_getreg, ci_putreg, ci_modreg
 ****************************************************************************/

static inline uint32_t ci_getreg(uint32_t offset)
{
  return *(FAR volatile uint32_t *)(g_ci.lower->base + offset);
}

static inline void ci_putreg(uint32_t value, uint32_t offset)
{
  *(FAR volatile uint32_t *)(g_ci.lower->base + offset) = value;
}

static inline void ci_modreg(uint32_t clear, uint32_t set, uint32_t offset)
{
  ci_putreg((ci_getreg(offset) & ~clear) | set, offset);
}

/****************************************************************************
 * Name: ci_phys
 *
 * Description:
 *   The address the controller masters for a CPU address.
 *
 ****************************************************************************/

static uint32_t ci_phys(FAR const void *ptr)
{
  uint32_t addr = (uint32_t)(uintptr_t)ptr;

  if (addr < g_ci.lower->physlimit)
    {
      addr += g_ci.lower->physoffset;
    }

  return addr;
}

/****************************************************************************
 * Name: ci_cacheprep
 *
 * Description:
 *   Data cache maintenance for the buffer of a transfer, before the
 *   doorbell: write it back for a pipe the controller reads (IN), drop its
 *   lines for a pipe the controller writes (OUT).  The descriptors, the
 *   queue heads and the control buffer are in IRAM and need none.
 *
 ****************************************************************************/

static void ci_cacheprep(FAR const void *buf, uint32_t len, bool in)
{
  uintptr_t addr = (uintptr_t)buf;

  if (len == 0 || addr >= g_ci.lower->physlimit)
    {
      return;
    }

  if (in)
    {
      g_ci.lower->clean(buf, len);
    }
  else
    {
      g_ci.lower->invalidate(buf, len);
    }
}

/****************************************************************************
 * Name: ci_waitclear
 *
 * Description:
 *   Wait for the bits of a register to read zero, for at most timeout_us.
 *
 ****************************************************************************/

static bool ci_waitclear(uint32_t offset, uint32_t mask,
                         unsigned int timeout_us)
{
  unsigned int n;

  for (n = 0; n <= timeout_us / CI_STEP_US; n++)
    {
      if ((ci_getreg(offset) & mask) == 0)
        {
          return true;
        }

      up_udelay(CI_STEP_US);
    }

  g_ci.timeouts++;
  return false;
}

/****************************************************************************
 * Name: ci_rqenqueue, ci_rqdequeue
 *
 * Description:
 *   Add or remove a request at the end or the head of an endpoint's queue.
 *
 ****************************************************************************/

static bool ci_rqenqueue(FAR struct pp502x_ci_ep_s *privep,
                         FAR struct pp502x_ci_req_s *req)
{
  bool empty = (privep->head == NULL);

  req->flink = NULL;
  if (empty)
    {
      privep->head = req;
    }
  else
    {
      privep->tail->flink = req;
    }

  privep->tail = req;
  return empty;
}

static FAR struct pp502x_ci_req_s *
ci_rqdequeue(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_req_s *req = privep->head;

  if (req != NULL)
    {
      privep->head = req->flink;
      if (privep->head == NULL)
        {
          privep->tail = NULL;
        }

      req->flink = NULL;
    }

  return req;
}

/****************************************************************************
 * Name: ci_writedtd
 *
 * Description:
 *   Fill the descriptor of a pipe to move nbytes (at most 16 KiB) from or
 *   to data, with an interrupt on completion.
 *
 ****************************************************************************/

static void ci_writedtd(FAR struct pp502x_ci_dtd_s *dtd,
                        FAR const void *data, uint32_t nbytes)
{
  uint32_t addr = ci_phys(data != NULL ? data : g_ci.mem->ep0buf);
  unsigned int i;

  dtd->next  = CI_DTD_TERMINATE;
  dtd->token = CI_DTD_LENGTH(nbytes) | CI_DTD_IOC | CI_DTD_ACTIVE;
  dtd->buf[0] = addr;
  for (i = 1; i < 5; i++)
    {
      dtd->buf[i] = (addr + 0x1000 * i) & 0xfffff000;
    }

  dtd->xfer = nbytes;
}

/****************************************************************************
 * Name: ci_flushep
 *
 * Description:
 *   Cancel the primed descriptor of one pipe.  The controller can be in the
 *   middle of a transaction, so the flush repeats while the status bit
 *   stays set.
 *
 ****************************************************************************/

static void ci_flushep(FAR struct pp502x_ci_ep_s *privep)
{
  uint32_t mask = CI_PIPE_MASK(privep->pipe);
  int tries;

  for (tries = 0; tries < CI_FLUSH_TRIES; tries++)
    {
      ci_putreg(mask, CI_ENDPTFLUSH);
      ci_waitclear(CI_ENDPTFLUSH, mask, CI_FLUSH_WAIT_US);
      if ((ci_getreg(CI_ENDPTSTATUS) & mask) == 0)
        {
          break;
        }
    }

  privep->busy = false;
}

/****************************************************************************
 * Name: ci_queuedtd
 *
 * Description:
 *   Hand the descriptor of a pipe to the controller.  Only one descriptor
 *   is ever queued per pipe: the next pointer is set and the doorbell
 *   rung with nothing in the queue.  The prime and status bits must read 0
 *   first, and nothing polls them afterwards.
 *
 ****************************************************************************/

static int ci_queuedtd(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_qh_s *qh = &g_ci.mem->qh[privep->pipe];
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->dtd[privep->pipe];
  uint32_t bit = CI_PIPE_MASK(privep->pipe);

  qh->next   = ci_phys(dtd);
  qh->token &= ~(CI_DTD_ACTIVE | CI_DTD_HALTED);
  CI_BARRIER(qh->token);

  if (!ci_waitclear(CI_ENDPTPRIME, bit, CI_PRIME_WAIT_US) ||
      (ci_getreg(CI_ENDPTSTATUS) & bit) != 0)
    {
      g_ci.primeerrors++;
      return -EBUSY;
    }

  privep->busy = true;
  g_ci.submits[privep->pipe]++;
  ci_putreg(bit, CI_ENDPTPRIME);
  return OK;
}

/****************************************************************************
 * Name: ci_recover
 *
 * Description:
 *   No event for CI_EVENT_TIMEOUT_MS: flush the active pipes and prime them
 *   again, as the stock firmware does.  Only a descriptor of one packet is
 *   treated so: the controller keeps no usable progress of a flushed
 *   transfer, and a longer one that has begun would be sent or taken twice.
 *   A completion or SETUP packet that waits for the interrupt handler is an
 *   event, and a descriptor that retired during the flush is left to the
 *   handler.  The pull-up and the run bit are not touched.
 *
 ****************************************************************************/

static void ci_advance(FAR struct pp502x_ci_ep_s *privep);
static void ci_reqcomplete(FAR struct pp502x_ci_ep_s *privep,
                           FAR struct pp502x_ci_req_s *req, int result);

static void ci_recover(void)
{
  uint32_t active = ci_getreg(CI_ENDPTSTATUS);
  uint32_t mask = 0;
  unsigned int pipe;

  g_ci.lastevent = clock_systime_ticks();
  if (active == 0 || ci_getreg(CI_ENDPTCOMPLETE) != 0 ||
      ci_getreg(CI_ENDPTSETUPSTAT) != 0)
    {
      return;
    }

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      if ((active & CI_PIPE_MASK(pipe)) != 0 && g_ci.eplist[pipe].busy &&
          g_ci.mem->dtd[pipe].xfer <= g_ci.eplist[pipe].ep.maxpacket)
        {
          mask |= CI_PIPE_MASK(pipe);
        }
    }

  if (mask == 0)
    {
      return;
    }

  g_ci.recovers++;
  ci_putreg(mask, CI_ENDPTFLUSH);
  ci_waitclear(CI_ENDPTFLUSH, mask, CI_FLUSH_WAIT_US);

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      FAR struct pp502x_ci_ep_s *privep = &g_ci.eplist[pipe];
      FAR struct pp502x_ci_req_s *req;

      if ((mask & CI_PIPE_MASK(pipe)) == 0 ||
          (g_ci.mem->dtd[pipe].token & CI_DTD_ACTIVE) == 0)
        {
          continue;
        }

      if (ci_queuedtd(privep) == OK)
        {
          g_ci.reprimes++;
          continue;
        }

      ci_flushep(privep);
      req = ci_rqdequeue(privep);
      ci_advance(privep);
      if (req != NULL)
        {
          ci_reqcomplete(privep, req, -EIO);
        }
    }
}

/****************************************************************************
 * Name: ci_recoverwork
 *
 * Description:
 *   Every CI_EVENT_TIMEOUT_MS on the low priority work queue while the core
 *   runs: recover if no interrupt came in that time.
 *
 ****************************************************************************/

static void ci_recoverwork(FAR void *arg)
{
  irqstate_t flags = enter_critical_section();

  if (g_ci.running)
    {
      if (clock_systime_ticks() - g_ci.lastevent >=
          MSEC2TICK(CI_EVENT_TIMEOUT_MS))
        {
          ci_recover();
        }

      work_queue(LPWORK, &g_ci.recwork, ci_recoverwork, NULL,
                 MSEC2TICK(CI_EVENT_TIMEOUT_MS));
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: ci_primedtd
 *
 * Description:
 *   Build the descriptor of a pipe for a transfer and queue it.
 *
 ****************************************************************************/

static int ci_primedtd(FAR struct pp502x_ci_ep_s *privep,
                       FAR const void *buf, uint32_t len)
{
  if (len > CI_DTD_MAXBYTES)
    {
      return -EMSGSIZE;
    }

  if (!CI_PIPE_ISIN(privep->pipe) &&
      ((uintptr_t)buf & (CI_CACHE_LINE - 1)) != 0 &&
      (uintptr_t)buf < g_ci.lower->physlimit)
    {
      g_ci.unaligned++;
    }

  ci_cacheprep(buf, len, CI_PIPE_ISIN(privep->pipe));
  ci_writedtd(&g_ci.mem->dtd[privep->pipe], buf, len);
  return ci_queuedtd(privep);
}

/****************************************************************************
 * Name: ci_readsetup
 *
 * Description:
 *   Read the SETUP packet of endpoint 0 with the tripwire: a SETUP that
 *   lands during the copy clears it and the copy is repeated.
 *
 ****************************************************************************/

static void ci_readsetup(FAR struct usb_ctrlreq_s *ctrl)
{
  FAR struct pp502x_ci_qh_s *qh = &g_ci.mem->qh[CI_EP0_OUT];
  unsigned int tries;
  unsigned int i;

  ci_putreg(CI_PIPE_MASK(CI_EP0_OUT), CI_ENDPTSETUPSTAT);
  for (tries = 0; tries < CI_SETUP_TRIES; tries++)
    {
      ci_modreg(0, CI_USBCMD_SUTW, CI_USBCMD);
      for (i = 0; i < 8; i++)
        {
          ((FAR uint8_t *)ctrl)[i] = ((FAR volatile uint8_t *)qh->setup)[i];
        }

      if ((ci_getreg(CI_USBCMD) & CI_USBCMD_SUTW) != 0)
        {
          break;
        }
    }

  ci_modreg(CI_USBCMD_SUTW, 0, CI_USBCMD);
}

/****************************************************************************
 * Name: ci_speed
 ****************************************************************************/

static void ci_speed(void)
{
  uint32_t portsc = ci_getreg(CI_PORTSC1);

  g_ci.usbdev.speed = (portsc & CI_PORTSC_PSPD_MASK) == CI_PORTSC_PSPD_HIGH ?
                      USB_SPEED_HIGH : USB_SPEED_FULL;
}

/****************************************************************************
 * Name: ci_reqcomplete
 *
 * Description:
 *   Report the end of a request to the class driver.
 *
 ****************************************************************************/

static void ci_reqcomplete(FAR struct pp502x_ci_ep_s *privep,
                           FAR struct pp502x_ci_req_s *req, int result)
{
  req->req.result = result;
  req->req.callback(&privep->ep, &req->req);
}

/****************************************************************************
 * Name: ci_cancelrequests
 *
 * Description:
 *   Cancel the primed descriptor and every queued request of a pipe.
 *
 ****************************************************************************/

static void ci_cancelrequests(FAR struct pp502x_ci_ep_s *privep, int result)
{
  FAR struct pp502x_ci_req_s *req;

  if (privep->busy && g_ci.running)
    {
      ci_flushep(privep);
    }

  privep->busy = false;
  privep->zlp  = false;
  privep->iso  = false;

  while ((req = ci_rqdequeue(privep)) != NULL)
    {
      ci_reqcomplete(privep, req, result);
    }
}

/****************************************************************************
 * Name: ci_epfindbyaddr
 ****************************************************************************/

static FAR struct pp502x_ci_ep_s *ci_epfindbyaddr(uint16_t eplog)
{
  unsigned int epno = USB_EPNO(eplog);

  if (epno >= PP502X_CI_NEP)
    {
      return NULL;
    }

  return &g_ci.eplist[2 * epno + ((eplog & USB_DIR_IN) != 0 ? 1 : 0)];
}

/****************************************************************************
 * Name: ci_start
 *
 * Description:
 *   Prime the request at the head of a queue.  A zero-length packet
 *   follows an IN request that is a multiple of the packet size when the
 *   class asked for one.
 *
 ****************************************************************************/

static int ci_start(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_req_s *req = privep->head;

  if (req == NULL || privep->busy)
    {
      return OK;
    }

  req->req.xfrd = 0;
  privep->rearms = 0;
  privep->zlp = CI_PIPE_ISIN(privep->pipe) &&
                (req->req.flags & USBDEV_REQFLAGS_NULLPKT) != 0 &&
                req->req.len > 0 &&
                (req->req.len % privep->ep.maxpacket) == 0;

  return ci_primedtd(privep, req->req.buf, req->req.len);
}

/****************************************************************************
 * Name: ci_advance
 *
 * Description:
 *   Start the queue, failing the requests that cannot be primed.
 *
 ****************************************************************************/

static void ci_advance(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_req_s *req;

  while (privep->head != NULL && !privep->busy && ci_start(privep) < 0)
    {
      req = ci_rqdequeue(privep);
      ci_reqcomplete(privep, req, -EIO);
    }
}

/****************************************************************************
 * Name: ci_epcomplete
 *
 * Description:
 *   A descriptor of a pipe other than endpoint 0 retired.
 *
 ****************************************************************************/

static void ci_epcomplete(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->dtd[privep->pipe];
  FAR struct pp502x_ci_req_s *req;
  uint32_t token;
  uint32_t xfrd;

  token = dtd->token;

  /* A completion bit left over from a flushed transfer finds the pipe idle
   * or finds the next descriptor still active.
   */

  if (!privep->busy || (token & CI_DTD_ACTIVE) != 0)
    {
      return;
    }

  /* A transaction error on an IN pipe before any byte moved: the descriptor
   * is armed again and primed again.
   */

  if (CI_PIPE_ISIN(privep->pipe) &&
      (token & CI_DTD_ERRORS) == CI_DTD_XACTERR &&
      ((token >> 16) & CI_DTD_LENGTH_MASK) == dtd->xfer &&
      privep->rearms < CI_XACT_RETRIES)
    {
      privep->rearms++;
      g_ci.tderrors++;
      dtd->token = CI_DTD_LENGTH(dtd->xfer) | CI_DTD_IOC | CI_DTD_ACTIVE;
      if (ci_queuedtd(privep) == OK)
        {
          g_ci.reprimes++;
          return;
        }
    }

  privep->busy = false;
  g_ci.completes[privep->pipe]++;

  req = privep->head;
  if (req == NULL)
    {
      return;
    }

  if ((token & CI_DTD_ERRORS) != 0)
    {
      g_ci.tderrors++;
      ci_flushep(privep);
      privep->zlp = false;
      ci_rqdequeue(privep);
      ci_advance(privep);
      ci_reqcomplete(privep, req, -EIO);
      return;
    }

  xfrd = dtd->xfer - ((token >> 16) & CI_DTD_LENGTH_MASK);
  req->req.xfrd += xfrd;

  if (privep->zlp)
    {
      privep->zlp = false;
      if (ci_primedtd(privep, NULL, 0) == OK)
        {
          return;
        }

      ci_rqdequeue(privep);
      ci_advance(privep);
      ci_reqcomplete(privep, req, -EIO);
      return;
    }

  /* The callback may submit again, so the next request is started first */

  if (!CI_PIPE_ISIN(privep->pipe))
    {
      ci_cacheprep(req->req.buf, req->req.xfrd, false);
    }

  ci_rqdequeue(privep);
  ci_advance(privep);
  ci_reqcomplete(privep, req, OK);
}

/****************************************************************************
 * Name: ci_isoarm
 *
 * Description:
 *   Make descriptor idx of the isochronous ring ready for one packet into
 *   its slot.  The token is written last: the controller may be reading the
 *   chain right behind this descriptor.
 *
 ****************************************************************************/

static void ci_isoarm(FAR struct pp502x_ci_ep_s *privep, unsigned int idx)
{
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->isodtd[idx];
  uint32_t addr = ci_phys(privep->isobuf + idx * privep->isoslot);
  unsigned int i;

  dtd->next   = ci_phys(&g_ci.mem->isodtd[(idx + 1) % privep->isonslots]);
  dtd->buf[0] = addr;
  for (i = 1; i < 5; i++)
    {
      dtd->buf[i] = (addr + 0x1000 * i) & 0xfffff000;
    }

  dtd->xfer = privep->isoslot;
  CI_BARRIER(dtd->xfer);
  dtd->token = CI_DTD_LENGTH(privep->isoslot) | CI_DTD_IOC | CI_DTD_ACTIVE;
}

/****************************************************************************
 * Name: ci_isorecord
 *
 * Description:
 *   Keep what the controller shows at the first completions of a ring (the
 *   token as retired and the frame) and, at the first error, the queue head,
 *   the endpoint registers and the status.
 *
 ****************************************************************************/

static void ci_isorecord(FAR struct pp502x_ci_ep_s *privep, unsigned int idx,
                         uint32_t token)
{
  uint32_t *w = g_ci.isodbg;
  FAR struct pp502x_ci_qh_s *qh = &g_ci.mem->qh[privep->pipe];
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->isodtd[idx];
  uint32_t n = w[PP502X_CI_ISODBG_N];

  if (n < 8)
    {
      w[PP502X_CI_ISODBG_TOKEN + n] = token;
      w[PP502X_CI_ISODBG_FRAME + n] = ci_getreg(CI_FRINDEX);
      w[PP502X_CI_ISODBG_N] = n + 1;
    }

  if ((token & CI_DTD_ERRORS) != 0 && w[PP502X_CI_ISODBG_SNAP] == 0)
    {
      w[PP502X_CI_ISODBG_SNAP]   = 1;
      w[PP502X_CI_ISODBG_QHCAP]  = qh->cap;
      w[PP502X_CI_ISODBG_QHCUR]  = qh->cur;
      w[PP502X_CI_ISODBG_QHNEXT] = qh->next;
      w[PP502X_CI_ISODBG_QHTOK]  = qh->token;
      w[PP502X_CI_ISODBG_CTRL]   =
        ci_getreg(CI_ENDPTCTRL(privep->pipe >> 1));
      w[PP502X_CI_ISODBG_STAT]   = ci_getreg(CI_ENDPTSTATUS);
      w[PP502X_CI_ISODBG_COMP]   = g_ci.lastcomp;
      w[PP502X_CI_ISODBG_USBSTS] = g_ci.laststs;
      w[PP502X_CI_ISODBG_FRNOW]  = ci_getreg(CI_FRINDEX);
      w[PP502X_CI_ISODBG_PORTSC] = ci_getreg(CI_PORTSC1);
      w[PP502X_CI_ISODBG_USBCMD] = ci_getreg(CI_USBCMD);
      w[PP502X_CI_ISODBG_ERRTOK] = token;
      w[PP502X_CI_ISODBG_HEAD]   = idx | ((uint32_t)privep->isonslots << 8);
      w[PP502X_CI_ISODBG_BUF0]   = dtd->buf[0];
    }
}

/****************************************************************************
 * Name: ci_isoprime
 *
 * Description:
 *   Point the queue head at the oldest armed descriptor of the ring and ring
 *   the doorbell.  The waits are bounded as for every other pipe.
 *
 ****************************************************************************/

static int ci_isoprime(FAR struct pp502x_ci_ep_s *privep)
{
  FAR struct pp502x_ci_qh_s *qh = &g_ci.mem->qh[privep->pipe];
  uint32_t bit = CI_PIPE_MASK(privep->pipe);

  qh->next   = ci_phys(&g_ci.mem->isodtd[privep->isohead]);
  qh->token &= ~(CI_DTD_ACTIVE | CI_DTD_HALTED);
  CI_BARRIER(qh->token);

  if (!ci_waitclear(CI_ENDPTPRIME, bit, CI_PRIME_WAIT_US) ||
      (ci_getreg(CI_ENDPTSTATUS) & bit) != 0)
    {
      g_ci.primeerrors++;
      return -EBUSY;
    }

  privep->busy = true;
  g_ci.submits[privep->pipe]++;
  ci_putreg(bit, CI_ENDPTPRIME);
  return OK;
}

/****************************************************************************
 * Name: ci_isocomplete
 *
 * Description:
 *   Descriptors of an isochronous ring retired: give each packet to the
 *   class and arm the descriptor again.  At most one turn of the ring.  If
 *   the controller has stopped for want of an armed descriptor, prime it
 *   again at the oldest one.
 *
 ****************************************************************************/

static void ci_isocomplete(FAR struct pp502x_ci_ep_s *privep)
{
  uint32_t bit = CI_PIPE_MASK(privep->pipe);
  unsigned int n;

  for (n = 0; n < privep->isonslots; n++)
    {
      FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->isodtd[privep->isohead];
      FAR uint8_t *slot = privep->isobuf + privep->isohead * privep->isoslot;
      uint32_t token = dtd->token;
      uint32_t rem;
      uint32_t len;

      if ((token & CI_DTD_ACTIVE) != 0)
        {
          break;
        }

      rem = (token >> 16) & CI_DTD_LENGTH_MASK;
      len = rem < privep->isoslot ? privep->isoslot - rem : 0;
      g_ci.isostats.packets++;
      g_ci.isostats.bytes += len;
      if (len == 0)
        {
          g_ci.isostats.empty++;
        }

      ci_isorecord(privep, privep->isohead, token);
      if ((token & CI_DTD_ERRORS) != 0)
        {
          clock_t now = clock_systime_ticks();

          g_ci.isostats.errors++;
          if (now - g_ci.isowin >= MSEC2TICK(PP502X_CI_ISO_WINDOW_MS))
            {
              g_ci.isowin    = now;
              g_ci.isowinerr = 0;
            }

          if (++g_ci.isowinerr > PP502X_CI_ISO_STORM)
            {
              /* An error storm: stop the ring here, in the handler, and
               * leave the endpoint to the class
               */

              privep->iso = false;
              ci_flushep(privep);
              privep->busy = false;
              g_ci.isostats.active = false;
              g_ci.isostats.faults++;
              return;
            }
        }

      if (len > 0)
        {
          ci_cacheprep(slot, privep->isoslot, false);
          privep->isocb(privep->isoarg, slot, len, token & CI_DTD_ERRORS);
        }

      ci_isoarm(privep, privep->isohead);
      privep->isohead = (privep->isohead + 1) % privep->isonslots;
    }

  if (n > g_ci.isostats.late)
    {
      g_ci.isostats.late = n;
    }

  if (privep->iso && g_ci.running && (ci_getreg(CI_ENDPTSTATUS) & bit) == 0)
    {
      g_ci.isostats.resyncs++;
      if (ci_isoprime(privep) < 0)
        {
          privep->busy = false;
        }
    }
}

/****************************************************************************
 * Name: ci_ep0stall
 ****************************************************************************/

static void ci_ep0stall(void)
{
  ci_modreg(0, CI_ENDPTCTRL_RXS | CI_ENDPTCTRL_TXS, CI_ENDPTCTRL(0));
  g_ci.ep0state = CI_EP0_IDLE;
}

/****************************************************************************
 * Name: ci_ep0flush
 *
 * Description:
 *   Drop both pipes of endpoint 0 and their completion bits, as a new
 *   SETUP packet requires.
 *
 ****************************************************************************/

static void ci_ep0flush(void)
{
  uint32_t mask = CI_PIPE_MASK(CI_EP0_OUT) | CI_PIPE_MASK(CI_EP0_IN);

  ci_putreg(mask, CI_ENDPTFLUSH);
  ci_waitclear(CI_ENDPTFLUSH, mask, CI_FLUSH_WAIT_US);
  ci_putreg(mask, CI_ENDPTCOMPLETE);
  g_ci.eplist[CI_EP0_OUT].busy = false;
  g_ci.eplist[CI_EP0_IN].busy  = false;
  g_ci.eplist[CI_EP0_IN].zlp   = false;
}

/****************************************************************************
 * Name: ci_ep0data
 *
 * Description:
 *   Send the data stage of a request that reads from the device and arm the
 *   status stage, so that a host that stops reading early is accepted.  The
 *   data is cut to the length the host asked for, and ends with a
 *   zero-length packet only when it is shorter than that and a multiple of
 *   the packet size.
 *
 ****************************************************************************/

static int ci_ep0data(FAR const void *buf, uint32_t len)
{
  FAR struct pp502x_ci_ep_s *in = &g_ci.eplist[CI_EP0_IN];
  int ret;

  if (len > g_ci.wlen)
    {
      len = g_ci.wlen;
    }

  in->zlp  = len > 0 && len < g_ci.wlen &&
             (len % in->ep.maxpacket) == 0;
  in->xfrd = 0;

  g_ci.ep0state = CI_EP0_DATAIN;
  ret = ci_primedtd(in, buf, len);
  if (ret == OK)
    {
      ret = ci_primedtd(&g_ci.eplist[CI_EP0_OUT], NULL, 0);
    }

  return ret;
}

/****************************************************************************
 * Name: ci_ep0status
 ****************************************************************************/

static int ci_ep0status(void)
{
  g_ci.ep0state = CI_EP0_STATUSIN;
  g_ci.eplist[CI_EP0_IN].zlp = false;
  return ci_primedtd(&g_ci.eplist[CI_EP0_IN], NULL, 0);
}

/****************************************************************************
 * Name: ci_ep0answer
 *
 * Description:
 *   Answer the control request in progress with the data or the status
 *   stage, or stall when that cannot be armed.
 *
 ****************************************************************************/

static int ci_ep0answer(FAR const void *buf, uint32_t len)
{
  int ret;

  if (g_ci.datain)
    {
      ret = ci_ep0data(buf, len);
    }
  else
    {
      ret = ci_ep0status();
    }

  if (ret < 0)
    {
      ci_ep0stall();
    }

  return ret;
}

/****************************************************************************
 * Name: ci_power
 *
 * Description:
 *   The current the host allows: 100 mA before a configuration and 500 mA
 *   after it, each plus the extra current of the Apple request, and the
 *   sleep current of that request while suspended.
 *
 ****************************************************************************/

static void ci_power(void)
{
  int ma;

  if (g_ci.suspended)
    {
      ma = (int16_t)g_ci.sleepma;
    }
  else
    {
      ma = (g_ci.config != 0 ? CI_MA_CONFIGURED : CI_MA_DEFAULT) +
           (int16_t)g_ci.extra;
    }

  if (ma < 0)
    {
      ma = 0;
    }
  else if (ma > CI_MA_MAX)
    {
      ma = CI_MA_MAX;
    }

  g_ci.ma = ma;
  if (g_ci.lower != NULL && g_ci.lower->current != NULL)
    {
      g_ci.lower->current(g_ci.lower, ma);
    }
}

/****************************************************************************
 * Name: ci_syncsuspend
 *
 * Description:
 *   Follow the suspend state of the port on every interrupt, so that a
 *   resume is seen whichever status bit announced it.
 *
 ****************************************************************************/

static void ci_syncsuspend(void)
{
  bool susp = (ci_getreg(CI_PORTSC1) & CI_PORTSC_SUSP) != 0;

  if (susp != g_ci.suspended)
    {
      g_ci.suspended = susp;
      ci_power();
    }
}

/****************************************************************************
 * Name: ci_dispatch
 *
 * Description:
 *   Hand a request to the class driver.  A class that returns
 *   -EINPROGRESS answers later with a submit or a stall on endpoint 0; the
 *   host is NAKed until then and a new SETUP ends the request.
 *
 ****************************************************************************/

static void ci_dispatch(size_t outlen)
{
  int ret = -EIO;

  g_ci.ep0state = CI_EP0_DISPATCH;
  g_ci.ep0req   = NULL;

  if (g_ci.driver != NULL)
    {
      ret = CLASS_SETUP(g_ci.driver, &g_ci.usbdev, &g_ci.ctrl,
                        g_ci.mem->ep0buf, outlen);
    }

  if (ret == -EINPROGRESS)
    {
      return;
    }

  if (ret < 0)
    {
      ci_ep0stall();
    }
  else if (g_ci.ep0state == CI_EP0_DISPATCH)
    {
      ci_ep0answer(NULL, 0);
    }
}

/****************************************************************************
 * Name: ci_addrwait
 *
 * Description:
 *   Apply a pending address as soon as the status stage has retired.  A
 *   host may send the first request to the new address right behind the
 *   status stage, before the interrupt for it is taken; the wait is bounded
 *   and the completion handler applies the address if it ran out.
 *
 ****************************************************************************/

static void ci_addrwait(void)
{
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->dtd[CI_EP0_IN];
  unsigned int n;

  for (n = 0; n < CI_ADDR_SPINS; n++)
    {
      if ((dtd->token & CI_DTD_ACTIVE) == 0)
        {
          g_ci.paddrpending = false;
          g_ci.address      = g_ci.paddr;
          ci_putreg((uint32_t)g_ci.paddr << 25, CI_DEVICEADDR);
          return;
        }
    }
}

/****************************************************************************
 * Name: ci_request
 *
 * Description:
 *   The standard requests that concern the controller are answered here and
 *   the rest goes to the class driver.
 *
 ****************************************************************************/

static void ci_request(size_t outlen)
{
  FAR const struct usb_ctrlreq_s *ctrl = &g_ci.ctrl;
  FAR struct pp502x_ci_ep_s *privep;
  uint16_t value = GETUINT16(ctrl->value);
  uint16_t index = GETUINT16(ctrl->index);
  uint8_t recipient = ctrl->type & USB_REQ_RECIPIENT_MASK;
  FAR uint8_t *buf = g_ci.mem->ep0buf;

  if (ctrl->type == (USB_REQ_DIR_OUT | USB_REQ_TYPE_VENDOR |
                     USB_REQ_RECIPIENT_DEVICE) &&
      ctrl->req == CI_REQ_EXTRA_CURRENT && g_ci.wlen == 0)
    {
      g_ci.sleepma = value;
      g_ci.extra   = index;
      ci_power();
      ci_ep0answer(NULL, 0);
      return;
    }

  if ((ctrl->type & USB_REQ_TYPE_MASK) != USB_REQ_TYPE_STANDARD)
    {
      ci_dispatch(outlen);
      return;
    }

  switch (ctrl->req)
    {
      case USB_REQ_GETSTATUS:
        buf[0] = 0;
        buf[1] = 0;
        if (g_ci.wlen != 2 || !g_ci.datain || value != 0)
          {
            ci_ep0stall();
          }
        else if (recipient == USB_REQ_RECIPIENT_ENDPOINT)
          {
            privep = ci_epfindbyaddr(index);
            if (privep == NULL)
              {
                ci_ep0stall();
              }
            else
              {
                buf[0] = privep->stalled ? 1 : 0;
                ci_ep0answer(buf, 2);
              }
          }
        else if (recipient == USB_REQ_RECIPIENT_DEVICE && index == 0)
          {
            buf[0] = g_ci.selfpowered ? 1 : 0;
            ci_ep0answer(buf, 2);
          }
        else if (recipient == USB_REQ_RECIPIENT_INTERFACE)
          {
            ci_ep0answer(buf, 2);
          }
        else
          {
            ci_ep0stall();
          }
        break;

      case USB_REQ_CLEARFEATURE:
      case USB_REQ_SETFEATURE:
        if (recipient != USB_REQ_RECIPIENT_ENDPOINT)
          {
            ci_dispatch(outlen);
          }
        else if (value == USB_FEATURE_ENDPOINTHALT && g_ci.wlen == 0 &&
                 (privep = ci_epfindbyaddr(index)) != NULL &&
                 privep->pipe > CI_EP0_IN)
          {
            ci_epstall(&privep->ep, ctrl->req == USB_REQ_CLEARFEATURE);
            ci_ep0answer(NULL, 0);
          }
        else
          {
            ci_ep0stall();
          }
        break;

      case USB_REQ_SETADDRESS:

        /* The address takes effect after the status stage */

        if (recipient == USB_REQ_RECIPIENT_DEVICE && index == 0 &&
            g_ci.wlen == 0 && value < 128)
          {
            g_ci.paddr        = value;
            g_ci.paddrpending = true;
            if (ci_ep0answer(NULL, 0) == OK)
              {
                ci_addrwait();
              }
          }
        else
          {
            ci_ep0stall();
          }
        break;

      default:
        ci_dispatch(outlen);
        if (ctrl->req == USB_REQ_SETCONFIGURATION &&
            g_ci.ep0state != CI_EP0_IDLE)
          {
            g_ci.config = value & 0xff;
            ci_power();
          }
        break;
    }
}

/****************************************************************************
 * Name: ci_ep0setup
 *
 * Description:
 *   A SETUP packet arrived on endpoint 0.  Anything still primed on the
 *   control pipes is dropped.
 *
 ****************************************************************************/

static void ci_ep0setup(void)
{
  FAR struct pp502x_ci_req_s *req;

  ci_readsetup(&g_ci.ctrl);
  memcpy(g_ci.lastsetup, &g_ci.ctrl, 8);
  g_ci.setups++;

  ci_ep0flush();
  ci_modreg(CI_ENDPTCTRL_RXS | CI_ENDPTCTRL_TXS, 0, CI_ENDPTCTRL(0));
  g_ci.paddrpending = false;
  ci_speed();

  req = g_ci.ep0req;
  g_ci.ep0req = NULL;
  if (req != NULL)
    {
      ci_reqcomplete(&g_ci.eplist[CI_EP0_IN], req, -EPROTO);
    }

  g_ci.wlen   = GETUINT16(g_ci.ctrl.len);
  g_ci.datain = (g_ci.ctrl.type & USB_REQ_DIR_IN) != 0 && g_ci.wlen > 0;

  /* The data stage of a host-to-device request goes to the control buffer,
   * which a longer one does not fit.
   */

  if ((g_ci.ctrl.type & USB_REQ_DIR_IN) == 0 && g_ci.wlen > 0)
    {
      if (g_ci.wlen > g_ci.lower->ep0buf)
        {
          ci_ep0stall();
          return;
        }

      g_ci.ep0state = CI_EP0_DATAOUT;
      if (ci_primedtd(&g_ci.eplist[CI_EP0_OUT], g_ci.mem->ep0buf,
                      g_ci.wlen) < 0)
        {
          ci_ep0stall();
        }

      return;
    }

  ci_request(0);
}

/****************************************************************************
 * Name: ci_ep0complete
 *
 * Description:
 *   A pipe of endpoint 0 retired a descriptor.
 *
 ****************************************************************************/

static void ci_ep0complete(unsigned int pipe)
{
  FAR struct pp502x_ci_ep_s *privep = &g_ci.eplist[pipe];
  FAR struct pp502x_ci_dtd_s *dtd = &g_ci.mem->dtd[pipe];
  FAR struct pp502x_ci_req_s *req;
  uint32_t token;
  uint32_t xfrd;

  token = dtd->token;
  if (!privep->busy || (token & CI_DTD_ACTIVE) != 0)
    {
      return;
    }

  privep->busy = false;
  g_ci.completes[pipe]++;

  if ((token & CI_DTD_ERRORS) != 0)
    {
      g_ci.tderrors++;
      ci_flushep(privep);
      ci_ep0stall();
      return;
    }

  xfrd = dtd->xfer - ((token >> 16) & CI_DTD_LENGTH_MASK);

  if (pipe == CI_EP0_IN)
    {
      privep->xfrd += xfrd;
      if (privep->zlp)
        {
          privep->zlp = false;
          if (ci_primedtd(privep, NULL, 0) < 0)
            {
              ci_ep0stall();
            }

          return;
        }

      req = g_ci.ep0req;
      g_ci.ep0req = NULL;

      if (g_ci.ep0state == CI_EP0_STATUSIN)
        {
          g_ci.ep0state = CI_EP0_IDLE;
          if (g_ci.paddrpending)
            {
              g_ci.paddrpending = false;
              g_ci.address = g_ci.paddr;
              ci_putreg((uint32_t)g_ci.paddr << 25, CI_DEVICEADDR);
            }
        }

      if (req != NULL)
        {
          req->req.xfrd = g_ci.ep0state == CI_EP0_DATAIN ? privep->xfrd : 0;
          ci_reqcomplete(privep, req, OK);
        }

      return;
    }

  if (g_ci.ep0state == CI_EP0_DATAOUT)
    {
      ci_request(xfrd);
    }
  else if (g_ci.ep0state == CI_EP0_DATAIN)
    {
      /* The status stage ended the transfer; drop an unfinished data stage */

      g_ci.ep0state = CI_EP0_IDLE;
      if (g_ci.eplist[CI_EP0_IN].busy)
        {
          ci_flushep(&g_ci.eplist[CI_EP0_IN]);
          g_ci.eplist[CI_EP0_IN].zlp = false;
        }

      req = g_ci.ep0req;
      g_ci.ep0req = NULL;
      if (req != NULL)
        {
          req->req.xfrd = 0;
          ci_reqcomplete(&g_ci.eplist[CI_EP0_IN], req, OK);
        }
    }
}

/****************************************************************************
 * Name: ci_busreset
 *
 * Description:
 *   A bus reset: the controller keeps the endpoint configuration, so the
 *   queues are dropped and the class driver configures them again.
 *
 ****************************************************************************/

static void ci_busreset(void)
{
  FAR struct pp502x_ci_req_s *req;
  unsigned int pipe;
  unsigned int n;

  g_ci.busresets++;
  g_ci.address      = 0;
  g_ci.config       = 0;
  g_ci.extra        = 0;
  g_ci.sleepma      = 0;
  g_ci.suspended    = false;
  ci_power();
  g_ci.paddrpending = false;
  g_ci.ep0state     = CI_EP0_IDLE;
  g_ci.usbdev.speed = USB_SPEED_UNKNOWN;

  ci_putreg(0, CI_DEVICEADDR);
  ci_putreg(ci_getreg(CI_ENDPTSETUPSTAT), CI_ENDPTSETUPSTAT);
  ci_putreg(ci_getreg(CI_ENDPTCOMPLETE), CI_ENDPTCOMPLETE);

  ci_waitclear(CI_ENDPTPRIME, 0xffffffffu, CI_FLUSH_WAIT_US);
  ci_putreg(CI_PIPE_ALL, CI_ENDPTFLUSH);
  ci_waitclear(CI_ENDPTFLUSH, CI_PIPE_ALL, CI_FLUSH_WAIT_US);

  for (n = 1; n < PP502X_CI_NEP; n++)
    {
      ci_putreg(0, CI_ENDPTCTRL(n));
    }

  if (g_ci.lower->tuning.itc != PP502X_CI_KEEP)
    {
      ci_modreg(CI_USBCMD_ITC_MASK,
                g_ci.lower->tuning.itc << CI_USBCMD_ITC_SHIFT, CI_USBCMD);
    }

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      g_ci.eplist[pipe].busy       = false;
      g_ci.eplist[pipe].zlp        = false;
      g_ci.eplist[pipe].stalled    = false;
      g_ci.eplist[pipe].configured = pipe <= CI_EP0_IN;
      g_ci.mem->qh[pipe].next  = CI_DTD_TERMINATE;
      g_ci.mem->qh[pipe].token = 0;
    }

  req = g_ci.ep0req;
  g_ci.ep0req = NULL;
  if (req != NULL)
    {
      ci_reqcomplete(&g_ci.eplist[CI_EP0_IN], req, -ESHUTDOWN);
    }

  for (pipe = 2; pipe < PP502X_CI_NPIPE; pipe++)
    {
      ci_cancelrequests(&g_ci.eplist[pipe], -ESHUTDOWN);
    }

  if (g_ci.driver != NULL)
    {
      CLASS_DISCONNECT(g_ci.driver, &g_ci.usbdev);
    }
}

/****************************************************************************
 * Name: ci_interrupt
 *
 * Description:
 *   USB interrupt handler.  A SETUP packet is taken before the
 *   completions, so that a stale completion bit of endpoint 0 is dropped.
 *
 ****************************************************************************/

static int ci_interrupt(int irq, FAR void *context, FAR void *arg)
{
  uint32_t status;
  uint32_t done;
  unsigned int pipe;

  if (!g_ci.running)
    {
      return OK;
    }

  g_ci.lastevent = clock_systime_ticks();
  status = ci_getreg(CI_USBSTS) & CI_USBINTR_ENABLE;
  ci_putreg(status, CI_USBSTS);

  if ((status & CI_USBSTS_URI) != 0)
    {
      ci_busreset();
      return OK;
    }

  if ((status & (CI_USBSTS_UI | CI_USBSTS_UEI)) != 0)
    {
      if ((ci_getreg(CI_ENDPTSETUPSTAT) & CI_PIPE_MASK(CI_EP0_OUT)) != 0)
        {
          ci_ep0setup();
        }

      done = ci_getreg(CI_ENDPTCOMPLETE);
      ci_putreg(done, CI_ENDPTCOMPLETE);
      g_ci.laststs  = status;
      g_ci.lastcomp = done;

      for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
        {
          if ((done & CI_PIPE_MASK(pipe)) == 0)
            {
              continue;
            }

          if (pipe <= CI_EP0_IN)
            {
              ci_ep0complete(pipe);
            }
          else if (g_ci.eplist[pipe].iso)
            {
              ci_isocomplete(&g_ci.eplist[pipe]);
            }
          else
            {
              ci_epcomplete(&g_ci.eplist[pipe]);
            }
        }
    }

  if ((status & CI_USBSTS_UEI) != 0)
    {
      g_ci.usberrors++;
    }

  if ((status & CI_USBSTS_PCI) != 0 &&
      (ci_getreg(CI_PORTSC1) & CI_PORTSC_PR) == 0)
    {
      ci_speed();
    }

  ci_syncsuspend();

  if ((status & CI_USBSTS_SEI) != 0)
    {
      /* The core stops on a bus error: the chip layer brings it up again */

      g_ci.syserrors++;
      g_ci.fault = true;
      g_ci.lower->event(g_ci.lower, PP502X_CI_EV_FAULT);
    }

  return OK;
}

/****************************************************************************
 * Endpoint operations
 ****************************************************************************/

/****************************************************************************
 * Name: ci_epconfigure
 *
 * Description:
 *   Configure an endpoint, making it usable.  The data toggle is reset and
 *   the endpoint enabled in the same write.
 *
 ****************************************************************************/

static int ci_epconfigure(FAR struct usbdev_ep_s *ep,
                          FAR const struct usb_epdesc_s *desc, bool last)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  FAR struct pp502x_ci_qh_s *qh = &g_ci.mem->qh[privep->pipe];
  uint32_t reg = CI_ENDPTCTRL(privep->pipe >> 1);
  uint32_t type = desc->attr & USB_EP_ATTR_XFERTYPE_MASK;
  uint16_t maxpacket = GETUINT16(desc->mxpacketsize);
  irqstate_t flags;

  if (privep->pipe <= CI_EP0_IN || !g_ci.running)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  ep->maxpacket = maxpacket;
  qh->cap = CI_QH_CAP_MAXPKT(maxpacket) | CI_QH_CAP_ZLT |
            (type == USB_EP_ATTR_XFER_ISOC ? CI_QH_CAP_MULT1 : 0);

  if (CI_PIPE_ISIN(privep->pipe))
    {
      ci_modreg(0xffff0000u, CI_ENDPTCTRL_TXE | CI_ENDPTCTRL_TXR |
                (type << CI_ENDPTCTRL_TXT_SHIFT), reg);
    }
  else
    {
      ci_modreg(0x0000ffffu, CI_ENDPTCTRL_RXE | CI_ENDPTCTRL_RXR |
                (type << CI_ENDPTCTRL_RXT_SHIFT), reg);
    }

  privep->stalled    = false;
  privep->configured = true;
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ci_epdisable
 ****************************************************************************/

static int ci_epdisable(FAR struct usbdev_ep_s *ep)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  uint32_t reg = CI_ENDPTCTRL(privep->pipe >> 1);
  irqstate_t flags;

  if (privep->pipe <= CI_EP0_IN)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  if (g_ci.running)
    {
      ci_modreg(CI_PIPE_ISIN(privep->pipe) ? CI_ENDPTCTRL_TXE :
                CI_ENDPTCTRL_RXE, 0, reg);
    }

  privep->stalled    = true;
  privep->configured = false;
  ci_cancelrequests(privep, -ESHUTDOWN);
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ci_phconfigure and the other operations of the phantom endpoint
 *
 * Description:
 *   The endpoint has no pipe: the host's polls of it get no answer, and
 *   a request submitted to it fails.
 *
 ****************************************************************************/

static int ci_phconfigure(FAR struct usbdev_ep_s *ep,
                          FAR const struct usb_epdesc_s *desc, bool last)
{
  ep->maxpacket = GETUINT16(desc->mxpacketsize);
  return OK;
}

static int ci_phdisable(FAR struct usbdev_ep_s *ep)
{
  return OK;
}

static int ci_phsubmit(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  return -ENODEV;
}

static int ci_phcancel(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  return OK;
}

static int ci_phstall(FAR struct usbdev_ep_s *ep, bool resume)
{
  return OK;
}

/****************************************************************************
 * Name: ci_epallocreq, ci_epfreereq
 ****************************************************************************/

static FAR struct usbdev_req_s *ci_epallocreq(FAR struct usbdev_ep_s *ep)
{
  FAR struct pp502x_ci_req_s *req = kmm_zalloc(sizeof(*req));

  return req != NULL ? &req->req : NULL;
}

static void ci_epfreereq(FAR struct usbdev_ep_s *ep,
                         FAR struct usbdev_req_s *req)
{
  kmm_free(req);
}

/****************************************************************************
 * Name: ci_epallocbuffer, ci_epfreebuffer
 *
 * Description:
 *   The class drivers take the request buffers from here (USBDEV_DMA).  A
 *   buffer starts on a cache line and owns whole lines, so no other data
 *   shares a line with a buffer that the controller writes.
 *
 ****************************************************************************/

static FAR void *ci_epallocbuffer(FAR struct usbdev_ep_s *ep,
                                  uint16_t nbytes)
{
  return kmm_memalign(CI_CACHE_LINE,
                      (nbytes + CI_CACHE_LINE - 1) & ~(CI_CACHE_LINE - 1));
}

static void ci_epfreebuffer(FAR struct usbdev_ep_s *ep, FAR void *buf)
{
  kmm_free(buf);
}

/****************************************************************************
 * Name: ci_ep0submit
 *
 * Description:
 *   The class driver answers the control request in progress.
 *
 ****************************************************************************/

static int ci_ep0submit(FAR struct pp502x_ci_req_s *req)
{
  if (g_ci.ep0state != CI_EP0_DISPATCH || g_ci.ep0req != NULL)
    {
      return -EINVAL;
    }

  req->req.result = -EINPROGRESS;
  req->req.xfrd   = 0;
  g_ci.ep0req     = req;

  if (ci_ep0answer(req->req.buf, req->req.len) < 0)
    {
      g_ci.ep0req = NULL;
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: ci_epsubmit
 ****************************************************************************/

static int ci_epsubmit(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  FAR struct pp502x_ci_req_s *privreq = (FAR struct pp502x_ci_req_s *)req;
  irqstate_t flags;
  int ret = OK;

  if (req == NULL || req->callback == NULL ||
      (req->buf == NULL && req->len != 0))
    {
      return -EINVAL;
    }

  if (req->len > CI_DTD_MAXBYTES)
    {
      return -EMSGSIZE;
    }

  flags = enter_critical_section();

  if (!g_ci.running || g_ci.driver == NULL ||
      g_ci.usbdev.speed == USB_SPEED_UNKNOWN)
    {
      ret = -ESHUTDOWN;
    }
  else if (privep->pipe == CI_EP0_IN)
    {
      ret = ci_ep0submit(privreq);
    }
  else if (privep->pipe == CI_EP0_OUT || !privep->configured)
    {
      ret = privep->pipe == CI_EP0_OUT ? -EINVAL : -ESHUTDOWN;
    }
  else if (privep->iso)
    {
      ret = -EBUSY;
    }
  else
    {
      req->result = -EINPROGRESS;
      req->xfrd   = 0;

      if (ci_rqenqueue(privep, privreq))
        {
          ret = ci_start(privep);
          if (ret < 0)
            {
              ci_rqdequeue(privep);
            }
        }
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: ci_epcancel
 *
 * Description:
 *   Cancel one request.  The request at the head is in the hardware, so the
 *   pipe is flushed and the next request primed.
 *
 ****************************************************************************/

static int ci_epcancel(FAR struct usbdev_ep_s *ep,
                       FAR struct usbdev_req_s *req)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  FAR struct pp502x_ci_req_s *privreq = (FAR struct pp502x_ci_req_s *)req;
  FAR struct pp502x_ci_req_s *prev;
  FAR struct pp502x_ci_req_s *cur;
  irqstate_t flags;

  if (req == NULL || privep->pipe <= CI_EP0_IN)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();

  if (privep->head == privreq)
    {
      if (privep->busy && g_ci.running)
        {
          ci_flushep(privep);
        }

      privep->busy = false;
      privep->zlp  = false;
      ci_rqdequeue(privep);
      ci_advance(privep);
    }
  else
    {
      for (prev = privep->head; prev != NULL; prev = prev->flink)
        {
          cur = prev->flink;
          if (cur == privreq)
            {
              prev->flink = cur->flink;
              if (privep->tail == cur)
                {
                  privep->tail = prev;
                }

              break;
            }
        }

      if (prev == NULL)
        {
          leave_critical_section(flags);
          return -ENOENT;
        }
    }

  ci_reqcomplete(privep, privreq, -ESHUTDOWN);
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ci_epstall
 *
 * Description:
 *   Stall or resume an endpoint.  Resuming resets the data toggle in the
 *   same write.
 *
 ****************************************************************************/

static int ci_epstall(FAR struct usbdev_ep_s *ep, bool resume)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  uint32_t reg = CI_ENDPTCTRL(privep->pipe >> 1);
  uint32_t stall;
  uint32_t toggle;
  irqstate_t flags;

  if (privep->pipe <= CI_EP0_IN)
    {
      stall  = CI_ENDPTCTRL_RXS | CI_ENDPTCTRL_TXS;
      toggle = 0;
    }
  else if (CI_PIPE_ISIN(privep->pipe))
    {
      stall  = CI_ENDPTCTRL_TXS;
      toggle = CI_ENDPTCTRL_TXR;
    }
  else
    {
      stall  = CI_ENDPTCTRL_RXS;
      toggle = CI_ENDPTCTRL_RXR;
    }

  flags = enter_critical_section();
  if (privep->pipe <= CI_EP0_IN && !resume)
    {
      g_ci.ep0state = CI_EP0_IDLE;
    }

  if (g_ci.running)
    {
      if (resume)
        {
          ci_modreg(stall, toggle, reg);
        }
      else
        {
          ci_modreg(0, stall, reg);
        }
    }

  privep->stalled = !resume;
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Device operations
 ****************************************************************************/

/****************************************************************************
 * Name: ci_allocep
 ****************************************************************************/

static FAR struct usbdev_ep_s *ci_allocep(FAR struct usbdev_s *dev,
                                          uint8_t epno, bool in,
                                          uint8_t eptype)
{
  unsigned int pipe;
  irqstate_t flags;

  epno = USB_EPNO(epno);

  /* No pipe is left for the notification endpoint of an ACM function
   * beside mass storage, so that one has none.
   */

  if (epno == PP502X_CI_NEP && in && eptype == USB_EP_ATTR_XFER_INT)
    {
      return &g_ci.phantom;
    }

  if (eptype == USB_EP_ATTR_XFER_CONTROL || epno >= PP502X_CI_NEP)
    {
      return NULL;
    }

  flags = enter_critical_section();

  for (pipe = 2; pipe < PP502X_CI_NPIPE; pipe++)
    {
      if ((epno != 0 && (pipe >> 1) != epno) ||
          CI_PIPE_ISIN(pipe) != in || (g_ci.epavail & (1u << pipe)) == 0)
        {
          continue;
        }

      g_ci.epavail &= ~(1u << pipe);
      leave_critical_section(flags);
      return &g_ci.eplist[pipe].ep;
    }

  leave_critical_section(flags);
  return NULL;
}

/****************************************************************************
 * Name: ci_freeep
 ****************************************************************************/

static void ci_freeep(FAR struct usbdev_s *dev, FAR struct usbdev_ep_s *ep)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  irqstate_t flags;

  if (ep == &g_ci.phantom)
    {
      return;
    }

  flags = enter_critical_section();
  g_ci.epavail |= 1u << privep->pipe;
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: ci_getframe
 ****************************************************************************/

static int ci_getframe(FAR struct usbdev_s *dev)
{
  irqstate_t flags;
  int frame = -ENODEV;

  flags = enter_critical_section();
  if (g_ci.running)
    {
      frame = (ci_getreg(CI_FRINDEX) >> 3) & 0x7ff;
    }

  leave_critical_section(flags);
  return frame;
}

/****************************************************************************
 * Name: ci_wakeup
 ****************************************************************************/

static int ci_wakeup(FAR struct usbdev_s *dev)
{
  irqstate_t flags;

  flags = enter_critical_section();
  if (g_ci.running)
    {
      ci_modreg(0, CI_PORTSC_FPR, CI_PORTSC1);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: ci_selfpowered
 ****************************************************************************/

static int ci_selfpowered(FAR struct usbdev_s *dev, bool selfpowered)
{
  g_ci.selfpowered = selfpowered;
  return OK;
}

/****************************************************************************
 * Name: ci_pullup
 *
 * Description:
 *   The run bit connects the D+ pull-up.  A class driver calls this again
 *   from its disconnect callback, so a request that changes nothing must not
 *   touch the bit: dropping the pull-up in the middle of an enumeration
 *   makes the host start over.
 *
 ****************************************************************************/

static int ci_pullup(FAR struct usbdev_s *dev, bool enable)
{
  irqstate_t flags;

  flags = enter_critical_section();
  g_ci.pullup = enable;

  if (g_ci.running)
    {
      if (enable)
        {
          ci_modreg(0, CI_USBCMD_RS, CI_USBCMD);
        }
      else
        {
          ci_modreg(CI_USBCMD_RS, 0, CI_USBCMD);
        }
    }
  else if (enable)
    {
      g_ci.lower->event(g_ci.lower, PP502X_CI_EV_PULLUP);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pp502x_ci_initialize
 ****************************************************************************/

int pp502x_ci_initialize(FAR struct pp502x_ci_lower_s *lower)
{
  unsigned int pipe;

  memset(&g_ci, 0, sizeof(g_ci));

  g_ci.lower  = lower;
  g_ci.mem    = (FAR struct pp502x_ci_mem_s *)lower->qhmem;
  g_ci.usbdev.ops   = &g_devops;
  g_ci.usbdev.ep0   = &g_ci.eplist[CI_EP0_IN].ep;
  g_ci.usbdev.speed = USB_SPEED_UNKNOWN;
  g_ci.usbdev.dualspeed = (lower->flags & PP502X_CI_FORCEFS) == 0;
  g_ci.epavail = ((1u << PP502X_CI_NPIPE) - 1) & ~3u;

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      FAR struct pp502x_ci_ep_s *privep = &g_ci.eplist[pipe];

      privep->ep.ops   = &g_epops;
      privep->dev      = &g_ci;
      privep->pipe     = pipe;
      privep->ep.eplog = (pipe >> 1) | (CI_PIPE_ISIN(pipe) ? USB_DIR_IN : 0);
      privep->ep.maxpacket = pipe <= CI_EP0_IN ?
                             CONFIG_USBDEV_EP0_MAXSIZE : 512;
    }

  g_ci.phantom.ops      = &g_phantomops;
  g_ci.phantom.eplog    = PP502X_CI_NEP | USB_DIR_IN;
  g_ci.phantom.maxpacket = 64;

  irq_attach(lower->irq, ci_interrupt, NULL);
  return OK;
}

/****************************************************************************
 * Name: pp502x_ci_reset
 ****************************************************************************/

int pp502x_ci_reset(void)
{
  ci_modreg(CI_USBCMD_RS, 0, CI_USBCMD);
  nxsig_usleep(CI_RUNSTOP_MS * 1000);

  ci_modreg(0, CI_USBCMD_RST, CI_USBCMD);
  if (!ci_waitclear(CI_USBCMD, CI_USBCMD_RST, CI_RESET_WAIT_US))
    {
      return -ETIMEDOUT;
    }

  return OK;
}

/****************************************************************************
 * Name: pp502x_ci_start
 ****************************************************************************/

int pp502x_ci_start(void)
{
  FAR const struct pp502x_ci_tuning_s *tuning = &g_ci.lower->tuning;
  unsigned int den;
  unsigned int pipe;
  irqstate_t flags;

  ci_putreg(CI_USBMODE_DEVICE | tuning->usbmode, CI_USBMODE);

  if (tuning->itc != PP502X_CI_KEEP)
    {
      ci_modreg(CI_USBCMD_ITC_MASK, tuning->itc << CI_USBCMD_ITC_SHIFT,
                CI_USBCMD);
    }

  if (tuning->txfill != PP502X_CI_KEEP)
    {
      ci_putreg(tuning->txfill, CI_TXFILLTUNING);
    }

  if (tuning->burst != PP502X_CI_KEEP)
    {
      ci_putreg(tuning->burst, CI_BURSTSIZE);
    }

  /* A zero is accepted: the register is not implemented everywhere */

  den = ci_getreg(CI_DCCPARAMS) & CI_DCCPARAMS_DEN_MASK;
  if (den != 0 && den < PP502X_CI_NEP)
    {
      return -ENODEV;
    }

  flags = enter_critical_section();

  memset(g_ci.mem, 0, offsetof(struct pp502x_ci_mem_s, ep0buf));
  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      g_ci.mem->qh[pipe].next = CI_DTD_TERMINATE;
      g_ci.eplist[pipe].head       = NULL;
      g_ci.eplist[pipe].tail       = NULL;
      g_ci.eplist[pipe].busy       = false;
      g_ci.eplist[pipe].zlp        = false;
      g_ci.eplist[pipe].stalled    = false;
      g_ci.eplist[pipe].configured = pipe <= CI_EP0_IN;
    }

  g_ci.mem->qh[CI_EP0_OUT].cap =
    CI_QH_CAP_MAXPKT(CONFIG_USBDEV_EP0_MAXSIZE) | CI_QH_CAP_ZLT |
    CI_QH_CAP_IOS;
  g_ci.mem->qh[CI_EP0_IN].cap =
    CI_QH_CAP_MAXPKT(CONFIG_USBDEV_EP0_MAXSIZE) | CI_QH_CAP_ZLT;

  ci_putreg(ci_phys(g_ci.mem->qh), CI_ENDPOINTLIST);
  ci_putreg(0, CI_DEVICEADDR);

  if ((g_ci.lower->flags & PP502X_CI_FORCEFS) != 0)
    {
      ci_modreg(0, CI_PORTSC_PFSC, CI_PORTSC1);
    }

  ci_putreg(0xffffffffu, CI_USBSTS);

  g_ci.address      = 0;
  g_ci.config       = 0;
  g_ci.extra        = 0;
  g_ci.sleepma      = 0;
  g_ci.suspended    = false;
  ci_power();
  g_ci.ep0state     = CI_EP0_IDLE;
  g_ci.ep0req       = NULL;
  g_ci.paddrpending = false;
  g_ci.fault        = false;
  g_ci.usbdev.speed = USB_SPEED_UNKNOWN;
  g_ci.starts++;

  g_ci.running = true;
  if (g_ci.pullup)
    {
      ci_modreg(0, CI_USBCMD_RS, CI_USBCMD);
    }

  ci_putreg(CI_USBINTR_ENABLE, CI_USBINTR);
  up_enable_irq(g_ci.lower->irq);

  g_ci.lastevent = clock_systime_ticks();
  work_queue(LPWORK, &g_ci.recwork, ci_recoverwork, NULL,
             MSEC2TICK(CI_EVENT_TIMEOUT_MS));

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: pp502x_ci_stop
 ****************************************************************************/

void pp502x_ci_stop(void)
{
  irqstate_t flags;
  unsigned int pipe;
  FAR struct pp502x_ci_req_s *req;

  flags = enter_critical_section();
  if (g_ci.running)
    {
      ci_modreg(CI_USBCMD_RS, 0, CI_USBCMD);
      ci_putreg(0, CI_USBINTR);
      up_disable_irq(g_ci.lower->irq);
      g_ci.running = false;
    }

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      ci_cancelrequests(&g_ci.eplist[pipe], -ESHUTDOWN);
    }

  req = g_ci.ep0req;
  g_ci.ep0req = NULL;
  if (req != NULL)
    {
      ci_reqcomplete(&g_ci.eplist[CI_EP0_IN], req, -ESHUTDOWN);
    }

  g_ci.running      = false;
  g_ci.ep0state     = CI_EP0_IDLE;
  g_ci.usbdev.speed = USB_SPEED_UNKNOWN;
  g_ci.address      = 0;
  g_ci.config       = 0;
  g_ci.extra        = 0;
  g_ci.sleepma      = 0;
  g_ci.suspended    = false;
  ci_power();
  work_cancel(LPWORK, &g_ci.recwork);
  leave_critical_section(flags);

  if (g_ci.driver != NULL)
    {
      CLASS_DISCONNECT(g_ci.driver, &g_ci.usbdev);
    }
}

/****************************************************************************
 * Name: pp502x_ci_bound, pp502x_ci_fault
 ****************************************************************************/

bool pp502x_ci_bound(void)
{
  return g_ci.driver != NULL;
}

bool pp502x_ci_fault(void)
{
  return g_ci.fault;
}

/****************************************************************************
 * Name: pp502x_ci_isostart
 ****************************************************************************/

int pp502x_ci_isostart(FAR struct usbdev_ep_s *ep, FAR uint8_t *buf,
                       uint32_t slotsize, unsigned int nslots,
                       pp502x_ci_isocb_t cb, FAR void *arg)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  irqstate_t flags;
  unsigned int i;
  int ret;

  if (ep == NULL || privep->pipe <= CI_EP0_IN ||
      CI_PIPE_ISIN(privep->pipe) || buf == NULL || cb == NULL ||
      nslots == 0 || nslots > PP502X_CI_ISO_MAXSLOTS || slotsize == 0 ||
      slotsize > 0xffff || (slotsize % PP502X_CI_ISO_SLOTALIGN) != 0 ||
      ((uintptr_t)buf % PP502X_CI_ISO_SLOTALIGN) != 0)
    {
      return -EINVAL;
    }

  flags = enter_critical_section();
  if (!g_ci.running || !privep->configured || privep->iso || privep->busy)
    {
      leave_critical_section(flags);
      return -EBUSY;
    }

  memset(g_ci.isodbg, 0, sizeof(g_ci.isodbg));
  g_ci.isowin    = clock_systime_ticks();
  g_ci.isowinerr = 0;

  privep->iso       = true;
  privep->isohead   = 0;
  privep->isonslots = nslots;
  privep->isoslot   = slotsize;
  privep->isobuf    = buf;
  privep->isocb     = cb;
  privep->isoarg    = arg;
  for (i = 0; i < nslots; i++)
    {
      ci_cacheprep(buf + i * slotsize, slotsize, false);
      ci_isoarm(privep, i);
    }

  ret = ci_isoprime(privep);
  if (ret < 0)
    {
      privep->iso = false;
    }
  else
    {
      g_ci.isostats.active = true;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Name: pp502x_ci_isostop
 ****************************************************************************/

void pp502x_ci_isostop(FAR struct usbdev_ep_s *ep)
{
  FAR struct pp502x_ci_ep_s *privep = (FAR struct pp502x_ci_ep_s *)ep;
  irqstate_t flags;

  if (ep == NULL || privep->pipe <= CI_EP0_IN)
    {
      return;
    }

  flags = enter_critical_section();
  if (privep->iso)
    {
      privep->iso = false;
      if (g_ci.running)
        {
          ci_flushep(privep);
        }

      privep->busy = false;
    }

  g_ci.isostats.active = false;
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_ci_isostats
 ****************************************************************************/

void pp502x_ci_isostats(FAR struct pp502x_ci_isostats_s *stats)
{
  irqstate_t flags = enter_critical_section();

  *stats = g_ci.isostats;
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_ci_isodbg
 ****************************************************************************/

void pp502x_ci_isodbg(FAR uint32_t *words)
{
  irqstate_t flags = enter_critical_section();

  memcpy(words, g_ci.isodbg, sizeof(g_ci.isodbg));
  leave_critical_section(flags);
}

/****************************************************************************
 * Name: pp502x_ci_getstats
 ****************************************************************************/

int pp502x_ci_getstats(FAR struct pp502x_ci_stats_s *stats)
{
  irqstate_t flags;
  unsigned int pipe;

  memset(stats, 0, sizeof(struct pp502x_ci_stats_s));

  flags = enter_critical_section();

  stats->bound       = g_ci.driver != NULL;
  stats->cable       = g_ci.lower->cable(g_ci.lower);
  stats->running     = g_ci.running;
  stats->pullup      = g_ci.pullup;
  stats->fault       = g_ci.fault;
  stats->speed       = g_ci.usbdev.speed;
  stats->address     = g_ci.address;
  stats->config      = g_ci.config;
  stats->busresets   = g_ci.busresets;
  stats->setups      = g_ci.setups;
  stats->starts      = g_ci.starts;
  stats->tderrors    = g_ci.tderrors;
  stats->usberrors   = g_ci.usberrors;
  stats->syserrors   = g_ci.syserrors;
  stats->primeerrors = g_ci.primeerrors;
  stats->timeouts    = g_ci.timeouts;
  stats->recovers    = g_ci.recovers;
  stats->reprimes    = g_ci.reprimes;
  stats->unaligned   = g_ci.unaligned;
  stats->ma          = g_ci.ma;
  stats->extra       = g_ci.extra;
  stats->sleepma     = g_ci.sleepma;
  stats->suspended   = g_ci.suspended;
  memcpy(stats->setup, g_ci.lastsetup, sizeof(stats->setup));

  for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
    {
      stats->submits[pipe]   = g_ci.submits[pipe];
      stats->completes[pipe] = g_ci.completes[pipe];
      stats->busy[pipe]      = g_ci.eplist[pipe].busy;
      stats->queued[pipe]    = g_ci.eplist[pipe].head != NULL;
    }

  if (g_ci.running)
    {
      stats->usbcmd        = ci_getreg(CI_USBCMD);
      stats->usbsts        = ci_getreg(CI_USBSTS);
      stats->usbintr       = ci_getreg(CI_USBINTR);
      stats->portsc        = ci_getreg(CI_PORTSC1);
      stats->usbmode       = ci_getreg(CI_USBMODE);
      stats->dccparams     = ci_getreg(CI_DCCPARAMS);
      stats->frindex       = ci_getreg(CI_FRINDEX);
      stats->endptstat     = ci_getreg(CI_ENDPTSTATUS);
      stats->endptcomplete = ci_getreg(CI_ENDPTCOMPLETE);
      stats->id            = ci_getreg(CI_ID);
      stats->hwgeneral     = ci_getreg(CI_HWGENERAL);
      stats->hwhost        = ci_getreg(CI_HWHOST);
      stats->hwdevice      = ci_getreg(CI_HWDEVICE);
      stats->hwtxbuf       = ci_getreg(CI_HWTXBUF);
      stats->hwrxbuf       = ci_getreg(CI_HWRXBUF);
      stats->dcivers       = ci_getreg(CI_DCIVERSION);
      stats->txfill        = ci_getreg(CI_TXFILLTUNING);
      stats->burst         = ci_getreg(CI_BURSTSIZE);

      for (pipe = 0; pipe < PP502X_CI_NPIPE; pipe++)
        {
          stats->qhtoken[pipe]  = g_ci.mem->qh[pipe].token;
          stats->qhnext[pipe]   = g_ci.mem->qh[pipe].next;
          stats->qhcur[pipe]    = g_ci.mem->qh[pipe].cur;
          stats->dtdtoken[pipe] = g_ci.mem->dtd[pipe].token;
        }
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: usbdev_register
 *
 * Description:
 *   Bind the class driver.  The block is powered and started by the chip
 *   layer when the cable is present; nothing is enabled here.
 *
 ****************************************************************************/

int usbdev_register(FAR struct usbdevclass_driver_s *driver)
{
  int ret;

  if (driver == NULL || driver->ops->bind == NULL ||
      driver->ops->unbind == NULL || driver->ops->disconnect == NULL ||
      driver->ops->setup == NULL)
    {
      return -EINVAL;
    }

  if (g_ci.lower == NULL)
    {
      return -ENODEV;
    }

  if (g_ci.driver != NULL)
    {
      return -EBUSY;
    }

  g_ci.driver = driver;

  ret = CLASS_BIND(driver, &g_ci.usbdev);
  if (ret < 0)
    {
      g_ci.driver = NULL;
      return ret;
    }

  g_ci.lower->event(g_ci.lower, PP502X_CI_EV_BOUND);
  return OK;
}

/****************************************************************************
 * Name: usbdev_unregister
 *
 * Description:
 *   The chip layer stops and powers down the block first, which reports the
 *   disconnect to the class driver, and then the class driver is unbound.
 *
 ****************************************************************************/

int usbdev_unregister(FAR struct usbdevclass_driver_s *driver)
{
  if (driver != g_ci.driver)
    {
      return -EINVAL;
    }

  g_ci.lower->event(g_ci.lower, PP502X_CI_EV_UNBOUND);

  CLASS_UNBIND(driver, &g_ci.usbdev);
  g_ci.driver = NULL;
  g_ci.pullup = false;
  return OK;
}
