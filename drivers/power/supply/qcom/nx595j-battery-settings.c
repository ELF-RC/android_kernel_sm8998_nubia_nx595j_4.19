// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/module.h>
#include <linux/mount.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <asm/unaligned.h>

#include "nx595j-battery-settings.h"

struct nx595j_misc_slot {
	const char *storage;
	const char *magic;
	unsigned int offset;
	unsigned int min;
	unsigned int max;
	int default_value;
};

/* Retain the two separate 4 KiB records used by earlier NX595J kernels. */
static const struct nx595j_misc_slot nx595j_misc_slots[] = {
	[NX595J_CHARGE_PROTECT] = {
		.storage = "nubia,charge-protect-storage",
		.magic = "NX595J charge protect v1",
		.offset = SZ_8K + SZ_4K,
		.max = 1,
	},
	[NX595J_CHARGE_FULL_DESIGN] = {
		.storage = "nubia,charge-full-storage",
		.magic = "NX595J charge full v1",
		.offset = SZ_8K,
		.min = 100,
		.max = S16_MAX,
		.default_value = NX595J_DEFAULT_DESIGN_CAPACITY_MAH,
	},
};

static int nx595j_misc_io(struct block_device *bdev, struct page *page,
			 unsigned int offset, unsigned int opf)
{
	struct bio *bio;
	int rc = -EIO;

	bio = bio_alloc(GFP_KERNEL, 1);
	if (!bio)
		return -ENOMEM;

	bio_set_dev(bio, bdev);
	bio->bi_iter.bi_sector = offset >> SECTOR_SHIFT;
	bio->bi_opf = opf;
	if (bio_add_page(bio, page, SZ_4K, 0) == SZ_4K)
		rc = submit_bio_wait(bio);
	bio_put(bio);

	return rc;
}

static int nx595j_battery_setting_rw(struct device *dev,
				    enum nx595j_battery_setting setting,
				    bool write, int *value)
{
	const struct nx595j_misc_slot *slot;
	struct block_device *bdev;
	struct device_node *ufs;
	struct device *parent;
	struct page *page;
	fmode_t mode = FMODE_READ | (write ? FMODE_WRITE : 0);
	dev_t part;
	size_t magic_len;
	u32 stored;
	u8 *data;
	bool blank;
	int rc;

	if ((unsigned int)setting >= ARRAY_SIZE(nx595j_misc_slots))
		return -EINVAL;
	slot = &nx595j_misc_slots[setting];
	if (write && ((unsigned int)*value < slot->min ||
		      (unsigned int)*value > slot->max))
		return -EINVAL;

	part = name_to_dev_t("PARTLABEL=misc");
	if (!part)
		return write ? -ENODEV : -EPROBE_DEFER;

	ufs = of_parse_phandle(dev->of_node, slot->storage, 0);
	if (!ufs)
		return -EINVAL;

	bdev = blkdev_get_by_dev(part, mode, NULL);
	if (IS_ERR(bdev)) {
		of_node_put(ufs);
		return PTR_ERR(bdev);
	}

	/* Only accept the internal UFS misc partition on this board. */
	parent = disk_to_dev(bdev->bd_disk);
	while (parent && parent->of_node != ufs)
		parent = parent->parent;
	of_node_put(ufs);
	rc = -EINVAL;
	if (!parent || i_size_read(bdev->bd_inode) != SZ_1M ||
	    bdev_logical_block_size(bdev) > SZ_4K)
		goto put_bdev;
	if (write && bdev_read_only(bdev)) {
		rc = -EROFS;
		goto put_bdev;
	}

	rc = -ENOMEM;
	page = alloc_page(GFP_KERNEL);
	if (!page)
		goto put_bdev;

	rc = nx595j_misc_io(bdev, page, slot->offset, REQ_OP_READ);
	if (rc)
		goto free_page;

	data = page_address(page);
	magic_len = strlen(slot->magic) + 1;
	stored = slot->default_value;
	blank = !memchr_inv(data, 0, SZ_4K);
	if (!blank) {
		/* The original one-byte protection value was zero padded. */
		stored = get_unaligned_le32(data + magic_len);
		if (memcmp(data, slot->magic, magic_len) || stored > slot->max ||
		    memchr_inv(data + magic_len + sizeof(stored), 0,
			       SZ_4K - magic_len - sizeof(stored))) {
			rc = -EEXIST;
			goto free_page;
		}
	}

	if (!write) {
		/* Ignore implausibly small values from older capacity settings. */
		*value = stored < slot->min ? slot->default_value : stored;
	} else if (stored != *value || (blank && setting == NX595J_CHARGE_FULL_DESIGN)) {
		memcpy(data, slot->magic, magic_len);
		put_unaligned_le32(*value, data + magic_len);
		rc = nx595j_misc_io(bdev, page, slot->offset,
				    REQ_OP_WRITE | REQ_PREFLUSH | REQ_FUA);
	}

free_page:
	__free_page(page);
put_bdev:
	blkdev_put(bdev, mode);
	return rc;
}

int nx595j_battery_setting_read(struct device *dev,
			       enum nx595j_battery_setting setting, int *value)
{
	return nx595j_battery_setting_rw(dev, setting, false, value);
}
EXPORT_SYMBOL_GPL(nx595j_battery_setting_read);

int nx595j_battery_setting_write(struct device *dev,
				enum nx595j_battery_setting setting, int value)
{
	return nx595j_battery_setting_rw(dev, setting, true, &value);
}
EXPORT_SYMBOL_GPL(nx595j_battery_setting_write);

MODULE_DESCRIPTION("Nubia NX595J persistent battery settings");
MODULE_LICENSE("GPL");
