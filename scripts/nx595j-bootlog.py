#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Read kernel messages from a raw NX595J boot-log partition image."""

import argparse
import struct
import sys
import zlib


BLOCK_SIZE = 4096
SLOTS = 4
MIN_SIZE = 16 * 1024**2
MAX_SIZE = 512 * 1024**2
HEADER = struct.Struct("<8sQIIII")
CRC_OFFSET = 24
MAGIC = b"NX595JL1"


def read_record(image, block):
    image.seek(block * BLOCK_SIZE)
    page = image.read(BLOCK_SIZE)
    if len(page) != BLOCK_SIZE:
        raise OSError(f"short read at block {block}")
    magic, boot, index, length, crc, _ = HEADER.unpack_from(page)
    if magic != MAGIC or not boot or not 0 < length <= BLOCK_SIZE - HEADER.size:
        return None
    text = page[HEADER.size:HEADER.size + length]
    if zlib.crc32(text, zlib.crc32(page[:CRC_OFFSET])) != crc:
        return None
    return boot, index, text


def read_boots(image, slot_blocks):
    boots = {}
    for slot in range(SLOTS):
        first_block = slot * slot_blocks
        record = read_record(image, first_block)
        if record and record[1] == 0:
            boots[record[0]] = first_block
    return boots


def write_boot(image, start, slot_blocks, boot, output):
    records = {}
    for position in range(slot_blocks):
        record = read_record(image, start + position)
        if not record or record[0] != boot:
            continue
        _, index, text = record
        expected = 1 + (index - 1) % (slot_blocks - 1) if index else 0
        if expected == position:
            records[index] = text

    next_index = 0
    for index, text in sorted(records.items()):
        if index != next_index:
            output.write(
                f"[nx595j-bootlog: missing records {next_index}-{index - 1}]\n".encode()
            )
        output.write(text)
        next_index = index + 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", help="complete raw partition image")
    parser.add_argument("--layout-size", type=int, metavar="BYTES",
                        help="original partition size when reading logs from before a resize")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--list", action="store_true", help="list saved boot numbers")
    selection.add_argument("--boot", type=int, help="extract a boot number (default: newest)")
    args = parser.parse_args()

    try:
        with open(args.image, "rb") as image:
            size = image.seek(0, 2)
            if not MIN_SIZE <= size <= MAX_SIZE:
                parser.error("expected a complete 16 to 512 MiB partition image")
            if args.layout_size is not None:
                if not MIN_SIZE <= args.layout_size <= size:
                    parser.error("--layout-size must be between 16 MiB and the image size")
                size = args.layout_size
            slot_blocks = size // (BLOCK_SIZE * SLOTS)
            boots = read_boots(image, slot_blocks)
            if not boots:
                parser.error("no valid boot logs found")
            if args.list:
                for boot in sorted(boots):
                    print(boot)
                return
            boot = max(boots) if args.boot is None else args.boot
            if boot not in boots:
                parser.error(f"boot {boot} is not present")
            write_boot(image, boots[boot], slot_blocks, boot, sys.stdout.buffer)
    except OSError as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
