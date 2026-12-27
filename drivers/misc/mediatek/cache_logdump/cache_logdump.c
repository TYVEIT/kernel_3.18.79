/*
 * cache_logdump.c - Dump the pstore/ramoops console log into the CACHE
 * partition at boot time, entirely from kernel context.
 *
 * Why: on this board recovery is locked by the vendor and adb does not come
 * up when the kernel hangs at the logo.  The kernel console log is kept in
 * the pstore/ramoops console zone at 0x83F10000 (CONFIG_PSTORE_MEM_ADDR)
 * and is lost on power cut.  This module periodically snapshots that ring
 * buffer, linearises it into plain text and raw-writes it into the CACHE
 * partition at a fixed offset.  After a hang, use the MTK flash tool to
 * read back the CACHE partition and skip CACHE_LOG_OFFSET to get dmesg.
 *
 * Layout written at CACHE_LOG_OFFSET (all little endian, 512-byte aligned):
 *   magic[8] = "CLDUMP02"
 *   u32 len            valid text bytes (<= RING_BUF_SIZE)
 *   u32 seq            dump sequence number
 *   u32 start          ramoops ring start offset at snapshot time
 *   u32 size           ramoops ring valid size at snapshot time
 *   u8  data[...]      linearised console text, zero padded to 512 bytes
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/errno.h>

/* CONFIG_MTK_RAM_CONSOLE_DRAM_ADDR (0x83F00000) only holds the MTK
 * ram_console header/reboot-reason struct.  The actual 64 KiB console text
 * is written by printk -> pstore_bconsole_write() into the ramoops console
 * zone at CONFIG_PSTORE_MEM_ADDR (0x83F10000).
 */
#define RC_PHYS        (CONFIG_PSTORE_MEM_ADDR)
#define RC_SIZE        (CONFIG_PSTORE_CONSOLE_SIZE)

/* struct persistent_ram_buffer in fs/pstore/ram_core.c */
#define RING_HDR_SIZE  12
#define RING_BUF_SIZE  (RC_SIZE - RING_HDR_SIZE)
#define RING_SIG       0x43474244UL   /* "DBGC" */

#define HDR_SIZE       24
#define DUMP_LEN       ((HDR_SIZE + RING_BUF_SIZE + 511) & ~511UL)

/* Write into CACHE, safely past the filesystem superblock/header. */
#define CACHE_LOG_OFFSET   (0x100000ULL)

#define DUMP_MAGIC  "CLDUMP02"
#define DUMP_INTERVAL_MS   2000
#define DUMP_FIRST_MS      4000       /* let eMMC partition table settle */

/* raw writer exported by mt_dump.c (MT6580 eMMC host driver).
 * Requires len to be a multiple of 512 bytes.
 */
extern int cache_log_raw_write(unsigned char *buf, unsigned int len,
			       unsigned long long offset);

static void __iomem *rc_va;
static unsigned char *dump_buf;
static struct delayed_work dump_work;
static u32 dump_seq;

static void cache_dump_workfn(struct work_struct *work)
{
	unsigned char hdr[RING_HDR_SIZE];
	unsigned char *p = dump_buf;
	u32 sig, start, size, off, first;
	int ret;

	if (!rc_va || !dump_buf)
		goto resched;

	/* Read the ramoops ring header (sig, start, size) once so the
	 * snapshot is self-consistent. */
	memcpy_fromio(hdr, rc_va, RING_HDR_SIZE);
	sig   = le32_to_cpu(*(u32 *)(hdr + 0));
	start = le32_to_cpu(*(u32 *)(hdr + 4));
	size  = le32_to_cpu(*(u32 *)(hdr + 8));

	if (sig != RING_SIG || start >= RING_BUF_SIZE || size > RING_BUF_SIZE) {
		memset(p + HDR_SIZE, 0, DUMP_LEN - HDR_SIZE);
		size = start = 0;
	} else {
		/* Linearise the ring: oldest byte is at (start - size) mod cap. */
		off = (start - size + RING_BUF_SIZE) % RING_BUF_SIZE;
		first = min_t(u32, size, RING_BUF_SIZE - off);
		memcpy_fromio(p + HDR_SIZE, rc_va + RING_HDR_SIZE + off, first);
		if (size > first)
			memcpy_fromio(p + HDR_SIZE + first, rc_va + RING_HDR_SIZE,
				      size - first);
		memset(p + HDR_SIZE + size, 0, DUMP_LEN - HDR_SIZE - size);
	}

	/* Header: magic + len + seq + ring start/size. */
	memcpy(p, DUMP_MAGIC, 8);
	*(u32 *)(p + 8)  = size;
	*(u32 *)(p + 12) = dump_seq++;
	*(u32 *)(p + 16) = start;
	*(u32 *)(p + 20) = size;

	ret = cache_log_raw_write(dump_buf, DUMP_LEN, CACHE_LOG_OFFSET);
	if (ret)
		pr_warn("cache_logdump: raw write failed (%d)\n", ret);
	else if (dump_seq <= 3 || dump_seq % 15 == 0)
		pr_info("cache_logdump: dumped %u text bytes to CACHE+0x%llx (seq %u)\n",
			size, CACHE_LOG_OFFSET, dump_seq - 1);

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

	dump_buf = kzalloc(DUMP_LEN, GFP_KERNEL);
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
MODULE_DESCRIPTION("Dump pstore console kernel log to CACHE partition for post-mortem");
