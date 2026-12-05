// SPDX-License-Identifier: GPL-2.0-only
/*
 * Texas Instruments TAS2555 SmartAmp codec
 *
 * Copyright (c) 2016 Texas Instruments Inc.
 *
 * DSP format and power sequence adapted from the NX595J 4.4 driver.
 */

#include <asm/unaligned.h>
#include <linux/crc8.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define TAS2555_FIRMWARE	"tas2555_uCDSP.bin"
#define TAS2555_SAMPLE_RATE	48000
#define TAS2555_PAGE_SIZE	128
#define TAS2555_PAGE_SELECT	0
#define TAS2555_BOOK_SELECT	127

#define TAS2555_REG(book, page, reg)	(((book) << 15) | ((page) << 7) | (reg))
#define TAS2555_RESET		TAS2555_REG(0, 0, 1)
#define TAS2555_REVISION	TAS2555_REG(0, 0, 3)
#define TAS2555_POWER1		TAS2555_REG(0, 0, 4)
#define TAS2555_POWER2		TAS2555_REG(0, 0, 5)
#define TAS2555_SPK_CTRL	TAS2555_REG(0, 0, 6)
#define TAS2555_HARD_MUTE	TAS2555_REG(0, 0, 7)
#define TAS2555_SAR_ADC2	TAS2555_REG(0, 0, 21)
#define TAS2555_CRC_RESULT	TAS2555_REG(0, 0, 32)
#define TAS2555_CRC_RESET	TAS2555_REG(0, 0, 33)
#define TAS2555_DSP_MODE	TAS2555_REG(0, 0, 34)
#define TAS2555_SAFE_GUARD	TAS2555_REG(0, 0, 37)
#define TAS2555_CLK_ERR1	TAS2555_REG(0, 0, 44)
#define TAS2555_CLK_ERR2	TAS2555_REG(0, 0, 45)
#define TAS2555_CLK_ERR3	TAS2555_REG(0, 0, 46)
#define TAS2555_POWER_FLAGS	TAS2555_REG(0, 0, 100)
#define TAS2555_FAULT_FLAGS	TAS2555_REG(0, 0, 104)
#define TAS2555_PLL_CLKIN	TAS2555_REG(0, 1, 116)
#define TAS2555_RECOVER		TAS2555_REG(0, 2, 9)
#define TAS2555_GLITCH		TAS2555_REG(0, 2, 12)
#define TAS2555_SOFT_MUTE	TAS2555_REG(100, 0, 7)

#define TAS2555_FW_DRIVER_FIELD	0x010bc000
#define TAS2555_FW_BLOCK_CRC	0x0200
#define TAS2555_BLOCK_PROGRAM	1
#define TAS2555_BLOCK_COEFF	3
#define TAS2555_BLOCK_PRE	4
#define TAS2555_BLOCK_POST_PWR	6
#define TAS2555_SAFE_PATTERN	0x5a

struct tas2555_cursor {
	const u8 *pos;
	const u8 *end;
	bool checksums;
};

struct tas2555_block {
	const u8 *commands;
	size_t size;
	u32 type;
	bool has_p_crc;
	bool has_y_crc;
	u8 p_crc;
	u8 y_crc;
};

struct tas2555_blocks {
	struct tas2555_cursor cursor;
	unsigned int count;
};

struct tas2555_profile {
	struct tas2555_block pll;
	struct tas2555_blocks blocks;
};

struct tas2555 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	struct mutex lock;
	const struct firmware *firmware;
	struct tas2555_blocks program;
	struct tas2555_profile profiles[2];
	u8 *io_buf;
	u8 crc_table[CRC8_TABLE_SIZE];
	int book;
	int page;
	unsigned int profile;
	bool initialized;
	bool powered;
};

static const struct reg_sequence tas2555_defaults[] = {
	{ TAS2555_RECOVER, 0x23 },
	{ TAS2555_GLITCH, 0x27 },
	{ TAS2555_SAR_ADC2, 0x05 },
	{ TAS2555_CLK_ERR2, 0x39 },
	{ TAS2555_CLK_ERR3, 0x11 },
	{ TAS2555_SAFE_GUARD, TAS2555_SAFE_PATTERN },
};

static const struct reg_sequence tas2555_startup[] = {
	{ TAS2555_POWER2, 0xa0 },
	{ TAS2555_POWER2, 0xa3 },
	{ TAS2555_POWER1, 0xf8, 2000 },
	{ TAS2555_POWER1, 0x78, 2000 },
	{ TAS2555_POWER1, 0xf8, 2000 },
	{ TAS2555_CLK_ERR1, 0x03 },
};

static const struct reg_sequence tas2555_unmute[] = {
	{ TAS2555_HARD_MUTE, 0x00 },
	{ TAS2555_SOFT_MUTE, 0x00 },
};

static const struct reg_sequence tas2555_shutdown[] = {
	{ TAS2555_CLK_ERR1, 0x00 },
	{ TAS2555_SOFT_MUTE, 0x01, 10000 },
	{ TAS2555_HARD_MUTE, 0x03 },
	{ TAS2555_PLL_CLKIN, 0x0f },
	{ TAS2555_POWER1, 0x60, 2000 },
	{ TAS2555_POWER2, 0x00 },
	{ TAS2555_POWER1, 0x00 },
};

static const u8 *tas2555_take(struct tas2555_cursor *cursor, size_t size)
{
	const u8 *data = cursor->pos;

	if (size > cursor->end - data)
		return NULL;
	cursor->pos += size;
	return data;
}

/* Names are fixed-width; the following description is NUL-terminated. */
static int tas2555_skip_name(struct tas2555_cursor *cursor)
{
	const u8 *end;

	if (!tas2555_take(cursor, 64))
		return -EINVAL;
	end = memchr(cursor->pos, 0, cursor->end - cursor->pos);
	if (!end)
		return -EINVAL;
	cursor->pos = end + 1;
	return 0;
}

static int tas2555_count(struct tas2555_cursor *cursor)
{
	const u8 *data = tas2555_take(cursor, sizeof(u16));

	if (!data)
		return -EINVAL;
	return get_unaligned_be16(data);
}

static int tas2555_parse_block(struct tas2555_cursor *cursor,
			      struct tas2555_block *block)
{
	const u8 *header, *size;
	u32 commands;

	header = tas2555_take(cursor, cursor->checksums ? 8 : 4);
	size = tas2555_take(cursor, sizeof(u32));
	if (!header || !size)
		return -EINVAL;
	commands = get_unaligned_be32(size);
	if (commands > (cursor->end - cursor->pos) / 4)
		return -EINVAL;

	*block = (struct tas2555_block) {
		.type = get_unaligned_be32(header),
		.size = (size_t)commands * 4,
	};
	if (cursor->checksums) {
		block->has_p_crc = header[4];
		block->p_crc = header[5];
		block->has_y_crc = header[6];
		block->y_crc = header[7];
	}
	block->commands = tas2555_take(cursor, block->size);
	return 0;
}

static int tas2555_parse_blocks(struct tas2555_cursor *cursor,
			       struct tas2555_blocks *blocks)
{
	struct tas2555_block block;
	int count, ret, i;

	ret = tas2555_skip_name(cursor);
	if (ret)
		return ret;
	count = tas2555_count(cursor);
	if (count < 0)
		return count;
	blocks->cursor = *cursor;
	blocks->count = count;
	for (i = 0; i < count; i++) {
		ret = tas2555_parse_block(cursor, &block);
		if (ret)
			return ret;
	}
	return 0;
}

static int tas2555_parse_pll(struct tas2555_cursor *cursor,
			    struct tas2555_block *pll)
{
	int ret = tas2555_skip_name(cursor);

	return ret ? ret : tas2555_parse_block(cursor, pll);
}

static int tas2555_parse_firmware(struct tas2555 *tas,
				  const struct firmware *firmware)
{
	struct tas2555_cursor cursor = {
		.pos = firmware->data,
		.end = firmware->data + firmware->size,
	};
	struct tas2555_cursor plls, pll_cursor;
	struct tas2555_blocks blocks, program;
	struct tas2555_block pll;
	struct tas2555_profile profiles[ARRAY_SIZE(tas->profiles)];
	const u8 *header, *device, *config;
	int pll_count, count, i, j, ret;

	header = tas2555_take(&cursor, 20);
	if (!header || memcmp(header, "5552", 4) ||
	    get_unaligned_be32(header + 4) != firmware->size)
		return -EINVAL;
	if (get_unaligned_be32(header + 12) >= TAS2555_FW_DRIVER_FIELD) {
		header = tas2555_take(&cursor, sizeof(u32));
		if (!header)
			return -EINVAL;
		cursor.checksums = get_unaligned_be32(header) >= TAS2555_FW_BLOCK_CRC;
	}
	if (!tas2555_take(&cursor, sizeof(u32)) || tas2555_skip_name(&cursor))
		return -EINVAL;
	device = tas2555_take(&cursor, 8);
	if (!device || get_unaligned_be32(device) || get_unaligned_be32(device + 4))
		return -EINVAL;

	pll_count = tas2555_count(&cursor);
	if (pll_count <= 0)
		return -EINVAL;
	plls = cursor;
	for (i = 0; i < pll_count; i++) {
		ret = tas2555_parse_pll(&cursor, &pll);
		if (ret)
			return ret;
	}

	count = tas2555_count(&cursor);
	if (count <= 0)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (tas2555_skip_name(&cursor))
			return -EINVAL;
		ret = tas2555_parse_blocks(&cursor, &blocks);
		if (ret)
			return ret;
		if (i == 0)
			program = blocks;
	}

	/* The factory mixer uses tuning program 0, profiles 0 (music) and 1 (voice). */
	count = tas2555_count(&cursor);
	if (count < (int)ARRAY_SIZE(profiles))
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (tas2555_skip_name(&cursor))
			return -EINVAL;
		config = tas2555_take(&cursor, 6);
		if (!config || config[1] >= pll_count)
			return -EINVAL;
		ret = tas2555_parse_blocks(&cursor, &blocks);
		if (ret)
			return ret;
		if (i >= ARRAY_SIZE(profiles))
			continue;
		if (config[0] != 0 ||
		    get_unaligned_be32(config + 2) != TAS2555_SAMPLE_RATE)
			return -EINVAL;
		pll_cursor = plls;
		for (j = 0; j <= config[1]; j++) {
			ret = tas2555_parse_pll(&pll_cursor, &pll);
			if (ret)
				return ret;
		}
		profiles[i].pll = pll;
		profiles[i].blocks = blocks;
	}
	tas->program = program;
	memcpy(tas->profiles, profiles, sizeof(profiles));
	return 0;
}

static int tas2555_select(struct tas2555 *tas, unsigned int book,
			  unsigned int page)
{
	int ret;

	if (tas->book != book) {
		ret = regmap_write(tas->regmap, TAS2555_PAGE_SELECT, 0);
		if (ret)
			return ret;
		tas->page = 0;
		ret = regmap_write(tas->regmap, TAS2555_BOOK_SELECT, book);
		if (ret)
			return ret;
		tas->book = book;
	}
	if (tas->page != page) {
		ret = regmap_write(tas->regmap, TAS2555_PAGE_SELECT, page);
		if (ret)
			return ret;
		tas->page = page;
	}
	return 0;
}

static int tas2555_write(struct tas2555 *tas, unsigned int reg, u8 value)
{
	int ret = tas2555_select(tas, reg >> 15, (reg >> 7) & 0xff);

	return ret ? ret : regmap_write(tas->regmap, reg & 0x7f, value);
}

static int tas2555_read(struct tas2555 *tas, unsigned int reg,
			unsigned int *value)
{
	int ret = tas2555_select(tas, reg >> 15, (reg >> 7) & 0xff);

	return ret ? ret : regmap_read(tas->regmap, reg & 0x7f, value);
}

static int tas2555_write_sequence(struct tas2555 *tas,
				  const struct reg_sequence *seq,
				  size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = tas2555_write(tas, seq[i].reg, seq[i].def);
		if (ret)
			return ret;
		if (seq[i].delay_us)
			usleep_range(seq[i].delay_us, seq[i].delay_us + 500);
	}
	return 0;
}

static int tas2555_check_yram(struct tas2555 *tas, u8 book, u8 page,
			       unsigned int reg, unsigned int len, u8 *crc)
{
	unsigned int start, end, i;
	int ret;

	/* Only the coefficient ranges in book 0x8c contribute to the Y CRC. */
	if (book != 0x8c || page < 42 || page > 53)
		return 0;
	start = max(reg, page == 42 ? 88U : 8U);
	end = min(reg + len, page == 53 ? 56U : TAS2555_PAGE_SIZE);
	if (start >= end)
		return 0;
	ret = regmap_bulk_read(tas->regmap, start, tas->io_buf, end - start);
	if (ret)
		return ret;
	for (i = 0; i < end - start; i++)
		*crc += tas->crc_table[tas->io_buf[i]];
	return 0;
}

static int tas2555_write_block(struct tas2555 *tas,
			       const struct tas2555_block *block)
{
	const u8 *pos = block->commands;
	const u8 *end = pos + block->size;
	unsigned int p_crc, len;
	u8 book, page, reg, y_crc = 0;
	const u8 *data;
	size_t bytes;
	int ret;

	if (block->has_p_crc) {
		ret = tas2555_write(tas, TAS2555_CRC_RESET, 1);
		if (ret)
			return ret;
	}

	while (pos < end) {
		book = pos[0];
		page = pos[1];
		reg = pos[2];
		data = pos + 3;
		len = 1;
		pos += 4;

		if (reg == 0x81) {
			msleep((book << 8) | page);
			continue;
		}
		if (reg == 0x85) {
			len = (book << 8) | page;
			bytes = ALIGN(len + 3, 4);
			if (!len || bytes > end - pos)
				return -EINVAL;
			book = pos[0];
			page = pos[1];
			reg = pos[2];
			data = pos + 3;
			pos += bytes;
		}
		if (!reg || reg + len > TAS2555_PAGE_SIZE ||
		    (!page && reg + len > TAS2555_BOOK_SELECT))
			return -EINVAL;

		ret = tas2555_select(tas, book, page);
		if (ret)
			return ret;
		memcpy(tas->io_buf, data, len);
		ret = regmap_bulk_write(tas->regmap, reg, tas->io_buf, len);
		if (ret)
			return ret;
		if (block->has_y_crc) {
			ret = tas2555_check_yram(tas, book, page, reg, len, &y_crc);
			if (ret)
				return ret;
		}
	}
	if (block->has_p_crc) {
		ret = tas2555_read(tas, TAS2555_CRC_RESULT, &p_crc);
		if (ret)
			return ret;
		if (p_crc != block->p_crc) {
			dev_dbg(tas->dev, "DSP block %u P CRC %02x, expected %02x\n",
				block->type, p_crc, block->p_crc);
			return -EAGAIN;
		}
	}
	if (block->has_y_crc && y_crc != block->y_crc) {
		dev_dbg(tas->dev, "DSP block %u Y CRC %02x, expected %02x\n",
			block->type, y_crc, block->y_crc);
		return -EAGAIN;
	}
	return 0;
}

static int tas2555_load_block(struct tas2555 *tas,
			      const struct tas2555_block *block)
{
	int retry, ret;

	for (retry = 0; retry < 6; retry++) {
		ret = tas2555_write_block(tas, block);
		if (ret != -EAGAIN)
			return ret;
	}
	dev_err(tas->dev, "DSP block %u failed checksum verification\n", block->type);
	return -EIO;
}

static int tas2555_load_blocks(struct tas2555 *tas,
			       const struct tas2555_blocks *blocks, u32 type)
{
	struct tas2555_cursor cursor = blocks->cursor;
	struct tas2555_block block;
	unsigned int i;
	int ret;

	for (i = 0; i < blocks->count; i++) {
		ret = tas2555_parse_block(&cursor, &block);
		if (ret)
			return ret;
		if (block.type != type)
			continue;
		ret = tas2555_load_block(tas, &block);
		if (ret)
			return ret;
	}
	return 0;
}

static void tas2555_hw_reset(struct tas2555 *tas)
{
	gpiod_set_value_cansleep(tas->reset, 1);
	usleep_range(10000, 10500);
	gpiod_set_value_cansleep(tas->reset, 0);
	usleep_range(2000, 2500);
	tas->book = -1;
	tas->page = -1;
	tas->initialized = false;
	tas->powered = false;
}

static int tas2555_get_firmware(struct tas2555 *tas)
{
	const struct firmware *firmware;
	int ret;

	if (tas->firmware)
		return 0;
	ret = request_firmware(&firmware, TAS2555_FIRMWARE, tas->dev);
	if (ret)
		return ret;
	ret = tas2555_parse_firmware(tas, firmware);
	if (ret) {
		release_firmware(firmware);
		return ret;
	}
	tas->firmware = firmware;
	dev_info(tas->dev, "Loaded %s\n", TAS2555_FIRMWARE);
	return 0;
}

static int tas2555_power_off(struct tas2555 *tas)
{
	int ret;

	if (!tas->powered)
		return 0;
	ret = tas2555_write_sequence(tas, tas2555_shutdown,
				     ARRAY_SIZE(tas2555_shutdown));
	if (ret)
		tas2555_hw_reset(tas);
	tas->powered = false;
	return ret;
}

static int tas2555_reset_and_identify(struct tas2555 *tas)
{
	struct gpio_desc *reset;
	unsigned int revision;
	int ret;

	if (!tas->reset) {
		reset = devm_gpiod_get(tas->dev, "reset", GPIOD_OUT_HIGH);
		if (IS_ERR(reset))
			return PTR_ERR(reset);
		tas->reset = reset;
	}
	tas2555_hw_reset(tas);
	ret = tas2555_read(tas, TAS2555_REVISION, &revision);
	if (ret)
		return ret;
	dev_dbg(tas->dev, "TAS2555 revision 0x%02x\n", revision);
	return 0;
}

static int tas2555_power_on(struct tas2555 *tas, unsigned int profile_id)
{
	const struct tas2555_profile *profile = &tas->profiles[profile_id];
	unsigned int value, pll_clkin;
	int ret;

	ret = tas2555_get_firmware(tas);
	if (ret)
		return ret;
	if (!tas->initialized) {
		ret = tas2555_reset_and_identify(tas);
		if (ret)
			return ret;
		ret = tas2555_write(tas, TAS2555_RESET, 1);
		if (ret)
			goto reset;
		usleep_range(1000, 1500);
		ret = tas2555_write_sequence(tas, tas2555_defaults,
					     ARRAY_SIZE(tas2555_defaults));
		if (ret)
			goto reset;
		ret = tas2555_load_blocks(tas, &tas->program, TAS2555_BLOCK_PROGRAM);
		if (ret)
			goto reset;
		tas->initialized = true;
	}

	ret = tas2555_read(tas, TAS2555_SAFE_GUARD, &value);
	if (ret || value != TAS2555_SAFE_PATTERN) {
		ret = ret ?: -EIO;
		goto reset;
	}
	ret = tas2555_read(tas, TAS2555_DSP_MODE, &value);
	if (ret || (value & 0x03)) {
		ret = ret ?: -EIO;
		goto reset;
	}
	ret = tas2555_load_block(tas, &profile->pll);
	if (ret)
		goto reset;
	ret = tas2555_load_blocks(tas, &profile->blocks, TAS2555_BLOCK_PRE);
	if (ret)
		goto reset;
	ret = tas2555_read(tas, TAS2555_PLL_CLKIN, &pll_clkin);
	if (ret)
		goto reset;

	/* Apply Nubia's speaker setting before enabling the Class-D stage. */
	ret = tas2555_write(tas, TAS2555_SPK_CTRL, 0x7a);
	if (ret)
		goto reset;
	ret = tas2555_write(tas, TAS2555_HARD_MUTE, 0x03);
	if (ret)
		goto reset;
	ret = tas2555_write(tas, TAS2555_CLK_ERR1, 0);
	if (ret)
		goto reset;
	ret = tas2555_write(tas, TAS2555_PLL_CLKIN, pll_clkin);
	if (ret)
		goto reset;
	ret = tas2555_write_sequence(tas, tas2555_startup,
				     ARRAY_SIZE(tas2555_startup));
	if (ret)
		goto reset;
	ret = tas2555_load_blocks(tas, &profile->blocks, TAS2555_BLOCK_POST_PWR);
	if (ret)
		goto reset;
	ret = tas2555_load_blocks(tas, &profile->blocks, TAS2555_BLOCK_COEFF);
	if (ret)
		goto reset;
	ret = tas2555_write_sequence(tas, tas2555_unmute,
				     ARRAY_SIZE(tas2555_unmute));
	if (ret)
		goto reset;

	tas->powered = true;
	return 0;

reset:
	if (!tas2555_read(tas, TAS2555_POWER_FLAGS, &value))
		dev_info(tas->dev, "Power status at load failure: %#x\n", value);
	if (!tas2555_read(tas, TAS2555_FAULT_FLAGS, &value))
		dev_info(tas->dev, "Fault status at load failure: %#x\n", value);
	tas2555_hw_reset(tas);
	return ret;
}

static int tas2555_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tas2555 *tas = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&tas->lock);
	if (mute)
		ret = tas2555_power_off(tas);
	else if (!tas->powered)
		ret = tas2555_power_on(tas, tas->profile);
	mutex_unlock(&tas->lock);
	if (ret)
		dev_err(tas->dev, "Failed to %s amplifier: %d\n",
			mute ? "mute" : "enable", ret);
	return ret;
}

static int tas2555_config_get(struct snd_kcontrol *control,
			      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(control);
	struct tas2555 *tas = snd_soc_component_get_drvdata(component);

	mutex_lock(&tas->lock);
	value->value.integer.value[0] = tas->profile;
	mutex_unlock(&tas->lock);
	return 0;
}

static int tas2555_config_put(struct snd_kcontrol *control,
			      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(control);
	struct tas2555 *tas = snd_soc_component_get_drvdata(component);
	unsigned long profile = value->value.integer.value[0];
	int ret = 0;

	if (profile >= ARRAY_SIZE(tas->profiles))
		return -EINVAL;

	mutex_lock(&tas->lock);
	if (tas->profile == profile)
		goto out;
	if (tas->powered) {
		ret = tas2555_power_off(tas);
		if (!ret)
			ret = tas2555_power_on(tas, profile);
		if (ret)
			goto out;
	}
	tas->profile = profile;
	ret = 1;
out:
	mutex_unlock(&tas->lock);
	return ret;
}

static const struct snd_kcontrol_new tas2555_controls[] = {
	SOC_SINGLE_EXT("Configuration", SND_SOC_NOPM, 0, 1, 0,
		       tas2555_config_get, tas2555_config_put),
};

static const struct snd_soc_dapm_widget tas2555_widgets[] = {
	SND_SOC_DAPM_DAC("TAS2555 DAC", "ASI1 Playback", SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("TAS2555 OUT"),
};

static const struct snd_soc_dapm_route tas2555_routes[] = {
	{ "TAS2555 OUT", NULL, "TAS2555 DAC" },
};

static const struct snd_soc_component_driver tas2555_component = {
	.controls = tas2555_controls,
	.num_controls = ARRAY_SIZE(tas2555_controls),
	.dapm_widgets = tas2555_widgets,
	.num_dapm_widgets = ARRAY_SIZE(tas2555_widgets),
	.dapm_routes = tas2555_routes,
	.num_dapm_routes = ARRAY_SIZE(tas2555_routes),
	.non_legacy_dai_naming = 1,
};

static const struct snd_soc_dai_ops tas2555_dai_ops = {
	.mute_stream = tas2555_mute_stream,
};

static struct snd_soc_dai_driver tas2555_dai = {
	.name = "tas2555 ASI1",
	.playback = {
		.stream_name = "ASI1 Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &tas2555_dai_ops,
};

static const struct regmap_config tas2555_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TAS2555_PAGE_SIZE - 1,
};

static void tas2555_release(void *data)
{
	struct tas2555 *tas = data;

	mutex_lock(&tas->lock);
	tas2555_power_off(tas);
	release_firmware(tas->firmware);
	mutex_unlock(&tas->lock);
}

static void tas2555_i2c_shutdown(struct i2c_client *client)
{
	struct tas2555 *tas = i2c_get_clientdata(client);

	mutex_lock(&tas->lock);
	tas2555_power_off(tas);
	mutex_unlock(&tas->lock);
}

static int tas2555_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct tas2555 *tas;
	int ret;

	tas = devm_kzalloc(dev, sizeof(*tas), GFP_KERNEL);
	if (!tas)
		return -ENOMEM;
	tas->dev = dev;
	/* QUP can DMA directly from I2C buffers; firmware and stack may be vmapped. */
	tas->io_buf = devm_kmalloc(dev, TAS2555_PAGE_SIZE, GFP_KERNEL);
	if (!tas->io_buf)
		return -ENOMEM;
	mutex_init(&tas->lock);
	crc8_populate_msb(tas->crc_table, 0x4d);
	tas->regmap = devm_regmap_init_i2c(client, &tas2555_regmap);
	if (IS_ERR(tas->regmap))
		return PTR_ERR(tas->regmap);

	i2c_set_clientdata(client, tas);
	ret = devm_add_action_or_reset(dev, tas2555_release, tas);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &tas2555_component,
					       &tas2555_dai, 1);
}

static const struct of_device_id tas2555_of_match[] = {
	{ .compatible = "ti,tas2555" },
	{ }
};
MODULE_DEVICE_TABLE(of, tas2555_of_match);

static const struct i2c_device_id tas2555_ids[] = {
	{ "tas2555", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tas2555_ids);

static struct i2c_driver tas2555_driver = {
	.driver = {
		.name = "tas2555",
		.of_match_table = tas2555_of_match,
	},
	.probe = tas2555_probe,
	.shutdown = tas2555_i2c_shutdown,
	.id_table = tas2555_ids,
};
module_i2c_driver(tas2555_driver);

MODULE_DESCRIPTION("TI TAS2555 SmartAmp codec");
MODULE_LICENSE("GPL v2");
MODULE_FIRMWARE(TAS2555_FIRMWARE);
