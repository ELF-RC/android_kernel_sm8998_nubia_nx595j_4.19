// SPDX-License-Identifier: GPL-2.0-only
#define pr_fmt(fmt) "nx595j-bootlog: " fmt

#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/kmsg_dump.h>
#include <linux/mm.h>
#include <linux/mount.h>
#include <linux/of.h>
#include <linux/reboot.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#define BOOTLOG_SLOTS		4
#define BOOTLOG_MAGIC		"NX595JL1"
#define BOOTLOG_MODE		(FMODE_READ | FMODE_WRITE | FMODE_EXCL)
#define BOOTLOG_INTERVAL_MS	200

/* One session per slot. Keep record zero and roll over the remaining pages. */
struct bootlog_record {
	char magic[8];
	__le64 boot;
	__le32 index;
	__le32 length;
	__le32 crc;
	__le32 reserved;
	u8 text[];
};

#define BOOTLOG_TEXT_SIZE	(SZ_4K - sizeof(struct bootlog_record))

struct nx595j_bootlog {
	struct block_device *bdev;
	struct page *page;
	struct delayed_work work;
	struct notifier_block reboot;
	struct kmsg_dumper cursor;
	u64 boot;
	u32 slot_blocks;
	u32 slot;
	u32 index;
	size_t used;
	bool stopping;
	/* A multiline printk record can grow when each line gets a prefix. */
	char line[SZ_32K];
};

static bool bootlog_enabled __initdata = true;

static int __init nx595j_bootlog_setup(char *value)
{
	return !kstrtobool(value, &bootlog_enabled);
}
__setup("nx595j_bootlog=", nx595j_bootlog_setup);

static int bootlog_io(struct nx595j_bootlog *log, u32 block, unsigned int opf)
{
	struct bio *bio;
	int rc;

	bio = bio_alloc(GFP_NOIO, 1);
	if (!bio)
		return -ENOMEM;

	bio_set_dev(bio, log->bdev);
	bio->bi_iter.bi_sector = (sector_t)block * (SZ_4K >> SECTOR_SHIFT);
	bio->bi_opf = opf;
	if (bio_add_page(bio, log->page, SZ_4K, 0) == SZ_4K)
		rc = submit_bio_wait(bio);
	else
		rc = -EIO;
	bio_put(bio);
	return rc;
}

static u32 bootlog_crc(const struct bootlog_record *record, size_t len)
{
	u32 crc;

	crc = crc32_le(~0U, (const u8 *)record,
		       offsetof(struct bootlog_record, crc));
	return ~crc32_le(crc, record->text, len);
}

static int __init bootlog_select_slot(struct nx595j_bootlog *log)
{
	struct bootlog_record *record = page_address(log->page);
	u64 newest = 0;
	bool unknown = false;
	u32 slot, len;
	int rc;

	for (slot = 0; slot < BOOTLOG_SLOTS; slot++) {
		rc = bootlog_io(log, slot * log->slot_blocks, REQ_OP_READ);
		if (rc)
			return rc;
		if (!memchr_inv(record, 0, SZ_4K))
			continue;
		if (memcmp(record->magic, BOOTLOG_MAGIC, sizeof(record->magic))) {
			unknown = true;
			continue;
		}

		len = le32_to_cpu(record->length);
		if (record->index || !len || len > BOOTLOG_TEXT_SIZE ||
		    le32_to_cpu(record->crc) != bootlog_crc(record, len))
			continue;
		if (le64_to_cpu(record->boot) > newest) {
			newest = le64_to_cpu(record->boot);
			log->slot = (slot + 1) % BOOTLOG_SLOTS;
		}
	}
	/* A recognized partition can recover from a damaged slot header. */
	if (!newest && unknown)
		return -EUCLEAN;
	if (newest == U64_MAX)
		return -EOVERFLOW;

	log->boot = newest + 1;
	return 0;
}

static int bootlog_flush(struct nx595j_bootlog *log)
{
	struct bootlog_record *record = page_address(log->page);
	u32 block = log->slot * log->slot_blocks;
	int rc;

	if (!log->used)
		return 0;
	if (bdev_read_only(log->bdev))
		return -EROFS;
	if (log->index == U32_MAX)
		return -EOVERFLOW;
	if (log->index)
		block += 1 + (log->index - 1) % (log->slot_blocks - 1);

	memcpy(record->magic, BOOTLOG_MAGIC, sizeof(record->magic));
	record->boot = cpu_to_le64(log->boot);
	record->index = cpu_to_le32(log->index);
	record->length = cpu_to_le32(log->used);
	record->crc = cpu_to_le32(bootlog_crc(record, log->used));
	record->reserved = 0;
	memset(record->text + log->used, 0, BOOTLOG_TEXT_SIZE - log->used);

	/* Each record is recoverable on its own after an unclean reset. */
	rc = bootlog_io(log, block, REQ_OP_WRITE | REQ_FUA);
	if (!rc) {
		log->used = 0;
		log->index++;
	}
	return rc;
}

static int bootlog_append(struct nx595j_bootlog *log, const char *text,
			  size_t len)
{
	struct bootlog_record *record = page_address(log->page);
	size_t chunk;
	int rc;

	while (len) {
		chunk = min(len, BOOTLOG_TEXT_SIZE - log->used);
		memcpy(record->text + log->used, text, chunk);
		log->used += chunk;
		text += chunk;
		len -= chunk;
		if (log->used == BOOTLOG_TEXT_SIZE) {
			rc = bootlog_flush(log);
			if (rc)
				return rc;
		}
	}

	return 0;
}

static int bootlog_drain(struct nx595j_bootlog *log)
{
	struct kmsg_dumper tail;
	u64 seq;
	size_t len;
	int rc;

	/* Take a finite snapshot so log floods cannot hold up init or reboot. */
	kmsg_dump_rewind(&tail);
	while (log->cursor.cur_seq < tail.next_seq) {
		seq = log->cursor.cur_seq;
		if (!kmsg_dump_get_line(&log->cursor, true, log->line,
					sizeof(log->line), &len))
			break;

		if (log->cursor.cur_seq > seq + 1) {
			char gap[80];
			size_t gap_len;

			gap_len = scnprintf(gap, sizeof(gap),
					    "[nx595j-bootlog: %llu printk records lost]\n",
					    log->cursor.cur_seq - seq - 1);
			rc = bootlog_append(log, gap, gap_len);
			if (rc)
				return rc;
		}
		rc = bootlog_append(log, log->line, len);
		if (rc)
			return rc;
	}

	return bootlog_flush(log);
}

static void bootlog_close(struct nx595j_bootlog *log)
{
	blkdev_put(log->bdev, BOOTLOG_MODE);
	__free_page(log->page);
	log->bdev = NULL;
}

static void bootlog_work(struct work_struct *work)
{
	struct nx595j_bootlog *log =
		container_of(to_delayed_work(work), struct nx595j_bootlog, work);
	int rc;

	if (READ_ONCE(log->stopping))
		return;

	rc = bootlog_drain(log);
	if (rc) {
		pr_err("stopping after a write error: %d\n", rc);
		bootlog_close(log);
		return;
	}

	if (!READ_ONCE(log->stopping))
		queue_delayed_work(system_freezable_wq, &log->work,
				   msecs_to_jiffies(BOOTLOG_INTERVAL_MS));
}

static int bootlog_reboot(struct notifier_block *notifier,
			  unsigned long action, void *cmd)
{
	struct nx595j_bootlog *log =
		container_of(notifier, struct nx595j_bootlog, reboot);
	int rc;

	if (xchg(&log->stopping, true))
		return NOTIFY_DONE;
	cancel_delayed_work_sync(&log->work);
	if (!log->bdev)
		return NOTIFY_DONE;

	if (action == SYS_RESTART)
		pr_notice("restart target: %s\n", cmd ? (const char *)cmd : "default");
	rc = bootlog_drain(log);
	if (rc)
		pr_err("final write failed: %d\n", rc);
	bootlog_close(log);
	return NOTIFY_DONE;
}

static int __init nx595j_bootlog_init(void)
{
	struct nx595j_bootlog *log;
	struct device_node *node, *ufs;
	struct block_device *bdev;
	struct device *parent;
	loff_t size;
	dev_t devt;
	int rc;

	BUILD_BUG_ON(sizeof(struct bootlog_record) != 32);
	if (!bootlog_enabled || !of_machine_is_compatible("nubia,nx595j"))
		return 0;

	node = of_find_compatible_node(NULL, NULL, "nubia,nx595j-bootlog");
	ufs = of_parse_phandle(node, "nubia,storage", 0);
	of_node_put(node);
	if (!ufs)
		return -ENODEV;

	/* The built-in UFS driver and SCSI partition scan are asynchronous. */
	wait_for_device_probe();
	devt = name_to_dev_t("PARTLABEL=nx595j-bootlog");
	if (!devt) {
		rc = -ENODEV;
		goto put_ufs;
	}

	log = kvzalloc(sizeof(*log), GFP_KERNEL);
	if (!log) {
		rc = -ENOMEM;
		goto put_ufs;
	}

	bdev = blkdev_get_by_dev(devt, BOOTLOG_MODE, log);
	if (IS_ERR(bdev)) {
		rc = PTR_ERR(bdev);
		goto free_log;
	}
	log->bdev = bdev;

	parent = disk_to_dev(bdev->bd_disk);
	while (parent && parent->of_node != ufs)
		parent = parent->parent;

	size = i_size_read(bdev->bd_inode);
	if (!parent || !bdev->bd_part || !bdev->bd_part->partno ||
	    !bdev->bd_part->info ||
	    strcmp(bdev->bd_part->info->volname, "nx595j-bootlog") ||
	    size < SZ_16M || size > SZ_64M || bdev_read_only(bdev) ||
	    bdev_logical_block_size(bdev) > SZ_4K) {
		rc = -EINVAL;
		goto put_bdev;
	}

	log->page = alloc_page(GFP_KERNEL);
	if (!log->page) {
		rc = -ENOMEM;
		goto put_bdev;
	}
	log->slot_blocks = size / (SZ_4K * BOOTLOG_SLOTS);
	rc = bootlog_select_slot(log);
	if (rc)
		goto free_page;

	kmsg_dump_rewind(&log->cursor);
	log->cursor.active = true;
	pr_info("recording boot %llu on %pg\n", log->boot, bdev);
	rc = bootlog_drain(log);
	if (rc)
		goto free_page;

	INIT_DELAYED_WORK(&log->work, bootlog_work);
	log->reboot.notifier_call = bootlog_reboot;
	log->reboot.priority = INT_MIN;
	register_reboot_notifier(&log->reboot);
	queue_delayed_work(system_freezable_wq, &log->work,
			   msecs_to_jiffies(BOOTLOG_INTERVAL_MS));
	of_node_put(ufs);
	return 0;

free_page:
	__free_page(log->page);
put_bdev:
	blkdev_put(bdev, BOOTLOG_MODE);
free_log:
	kvfree(log);
put_ufs:
	of_node_put(ufs);
	pr_warn("logging disabled, could not use nx595j-bootlog: %d\n", rc);
	return rc;
}
late_initcall_sync(nx595j_bootlog_init);
