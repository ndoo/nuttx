/****************************************************************************
 * boards/arm/pp502x/apple-ipod-video/src/pp502x_cp15test.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Test only, never part of a series: board_reset() through the DEV_RS
 * system bit for the nsh reboot command, and /dev/panic, whose write makes
 * a kernel thread (the low priority work queue) call PANIC().
 *
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/fs/fs.h>
#include <nuttx/irq.h>
#include <nuttx/wqueue.h>

#include "arm_internal.h"
#include "chip.h"
#include "apple_ipod_video.h"

#define PP502X_DEV_RS_SYSTEM  (1 << 2)

static struct work_s g_panic_work;

static void pp502x_panic_worker(FAR void *arg)
{
  PANIC();
}

static ssize_t pp502x_panic_write(FAR struct file *filep,
                                  FAR const char *buffer, size_t buflen)
{
  work_queue(LPWORK, &g_panic_work, pp502x_panic_worker, NULL, 0);
  return buflen;
}

static const struct file_operations g_panic_fops =
{
  .write = pp502x_panic_write,
};

int pp502x_cp15test_register(void)
{
  return register_driver("/dev/panic", &g_panic_fops, 0222, NULL);
}

#ifdef CONFIG_BOARDCTL_RESET
int board_reset(int status)
{
  up_irq_save();
  modifyreg32(PP502X_DEV_RS, 0, PP502X_DEV_RS_SYSTEM);
  for (; ; )
    {
    }

  return 0;
}
#endif
