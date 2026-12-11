/*
 * cache_logdump.c - Dump the MTK ram_console kernel log into the CACHE
 * partition at boot time, entirely from kernel context.
 *
 * Why: on this board recovery is locked by the vendor and adb does not come
 * up when the kernel hangs at the logo.  The kernel printk log (ram_console)
 * lives in DRAM at 0x83F00000 and is lost on power cut.  This module
 * periodically snapshots that buffer and raw-writes it into the CACHE
 * partition at a fixed offset.  After a hang, use the MTK flash tool to
 * read back the CACHE partition and skip CACHE_LOG_OFFSET to recover dmesg.
 *
 * Layout written at CACHE_LOG_OFFSET (all little endian):
 *   magic[8] = "CLDUMP01"
 *   u32 len            valid log bytes (<= LOG_BYTES)
 *   u32 seq            dump sequence number
 *   u32 start_off      ram_console console-buffer offset within snapshot
 *   u32 log_start      ram_console current write position
 *   u8  data[LOG_BYTES] raw snapshot of the ram_console DRAM region
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/errno.h>

/* CONFIG_MTK_RAM_CONSOLE_DRAM_ADDR / _DRAM_SIZE from closed_port_defconfig */
#define RC_PHYS        (0x83F00000UL)
#define RC_SIZE        (0x10000)      /* 64 KiB ram_console DRAM region */
#define LOG_BYTES      RC_SIZE

/* Write 1 MiB into CACHE, safely past the filesystem superblock/header. */
#define CACHE_LOG_OFFSET   (0x100000ULL)

#define DUMP_MAGIC  "CLDUMP01"
#define DUMP_INTERVAL_MS   2000
#define DUMP_FIRST_MS      4000       /* let eMMC partition table settle */

/* raw writer exported by mt_dump.c (MT6580 eMMC host driver) */
extern int cache_log_raw_write(unsigned char *buf, unsigned int len,
			       unsigned long long offset);

static void __iomem *rc_va;
static unsigned char *dump_buf;
static struct delayed_work dump_work;
static u32 dump_seq;

static void cache_dump_workfn(struct work_struct *work)
{
	unsigned char *p = dump_buf;
	int ret;
	u32 payload_len = LOG_BYTES;

	if (!rc_va || !dump_buf)
		goto resched;

	/* Snapshot the ram_console DRAM region (header + console ring buffer). */
	memcpy_fromio(p + 24, rc_va, LOG_BYTES);

	/* Header: magic + len + seq + two reserved words. */
	memcpy(p, DUMP_MAGIC, 8);
	*(u32 *)(p + 8)  = payload_len;
	*(u32 *)(p + 12) = dump_seq++;
	*(u32 *)(p + 16) = 0;   /* console offset (parsed on host) */
	*(u32 *)(p + 20) = 0;   /* log start (parsed on host) */

	ret = cache_log_raw_write(dump_buf, 24 + LOG_BYTES, CACHE_LOG_OFFSET);
	if (ret)
		pr_warn("cache_logdump: raw write failed (%d)\n", ret);
	else if (dump_seq <= 3 || dump_seq % 15 == 0)
		pr_info("cache_logdump: dumped %d bytes to CACHE+0x%llx (seq %u)\n",
			24 + LOG_BYTES, CACHE_LOG_OFFSET, dump_seq - 1);

resched:
	schedule_delayed_work(&dump_work, msecs_to_jiffies(DUMP_INTERVAL_MS));
}

static int __init cache_logdump_init(void)
{
	rc_va = ioremap(RC_PHYS, RC_SIZE);
	if (!rc_va) {
		pr_err("cache_logdump: ioremap 0x%lx failed\n", RC_PHYS);
		return -ENOMEM;
	}

	dump_buf = kzalloc(24 + LOG_BYTES, GFP_KERNEL);
	if (!dump_buf) {
		iounmap(rc_va);
		rc_va = NULL;
		return -ENOMEM;
	}

	INIT_DELAYED_WORK(&dump_work, cache_dump_workfn);
	schedule_delayed_work(&dump_work, msecs_to_jiffies(DUMP_FIRST_MS));

	pr_info("cache_logdump: init OK, src=0x%lx size=0x%x -> CACHE+0x%llx\n",
		RC_PHYS, RC_SIZE, CACHE_LOG_OFFSET);
	return 0;
}

static void __exit cache_logdump_exit(void)
{
	cancel_delayed_work_sync(&dump_work);
	kfree(dump_buf);
	if (rc_va)
		iounmap(rc_va);
}

module_init(cache_logdump_init);
module_exit(cache_logdump_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Dump MTK kernel log to CACHE partition for post-mortem");
