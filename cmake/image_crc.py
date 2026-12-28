#!/usr/bin/env python3
# Copyright 2026 Husarion S.A.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Stamp the release key, its HMAC tag and the image CRC into the ELF and
write the .bin from it. lib/self_test checks the CRC at start-up and
lib/firmware_id the tag.

The key comes from ROSBOT_FW_RELEASE_KEY (32 hex digits), set only by the
release workflow. Without it the key and tag stay zero, which the firmware
treats as a build that is not a release."""

import argparse
import hashlib
import hmac
import os
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

FLASH_BASE = 0x08000000
KEY_SIZE = 16
ID_SIZE = KEY_SIZE + 32


def stm32_crc32(data: bytes) -> int:
    """Must match self_test::stm32Crc32 (lib/self_test/self_test_math.hpp)."""
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", data):
        crc ^= word
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) if crc & 0x80000000 else crc << 1
            crc &= 0xFFFFFFFF
    return crc


def symbol_address(nm: str, elf: Path, name: str) -> int:
    out = subprocess.run([nm, str(elf)], check=True, capture_output=True, text=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return int(parts[0], 16)
    sys.exit(f"image_crc: symbol {name} not found in {elf}")


def check_contiguous(objdump: str, elf: Path) -> None:
    """A gap between flash sections is 0 in the .bin but left erased (0xFF)
    by a debugger that loads the ELF, so the CRC would differ."""
    out = subprocess.run([objdump, "-h", str(elf)], check=True, capture_output=True,
                         text=True).stdout.splitlines()
    end = None
    for header, flags in zip(out, out[1:]):
        parts = header.split()
        if len(parts) < 7 or not parts[0].isdigit() or "LOAD" not in flags:
            continue
        size, lma = int(parts[2], 16), int(parts[4], 16)
        if size == 0 or lma < FLASH_BASE:
            continue
        if end is not None and lma != end:
            sys.exit(f"image_crc: {lma - end} B gap before {parts[1]}; pad the "
                     "previous section in the linker script")
        end = lma + size


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--objcopy", required=True)
    parser.add_argument("--nm", required=True)
    parser.add_argument("--objdump", required=True)
    parser.add_argument("elf", type=Path)
    parser.add_argument("bin", type=Path)
    args = parser.parse_args()

    check_contiguous(args.objdump, args.elf)
    subprocess.run([args.objcopy, "-O", "binary", str(args.elf), str(args.bin)], check=True)
    image = args.bin.read_bytes()
    crc_offset = symbol_address(args.nm, args.elf, "_image_crc") - FLASH_BASE
    if crc_offset != len(image) - 4 or crc_offset % 4:
        sys.exit(f"image_crc: CRC word at 0x{crc_offset:x} is not the last word of the "
                 f"{len(image)} B image")

    id_offset = symbol_address(args.nm, args.elf, "_image_id") - FLASH_BASE
    if id_offset + ID_SIZE != crc_offset:
        sys.exit(f"image_crc: .image_id at 0x{id_offset:x} does not end at the CRC word")

    key = release_key()
    tag_offset = id_offset + KEY_SIZE
    image = bytearray(image)
    image[id_offset:tag_offset] = key
    tag = bytes(32)
    if any(key):
        # Must match lib/firmware_id: HMAC over the digest of everything before the tag.
        tag = hmac.new(key, hashlib.sha256(image[:tag_offset]).digest(), hashlib.sha256).digest()
    image[tag_offset:crc_offset] = tag
    crc = stm32_crc32(bytes(image[:crc_offset]))

    with tempfile.TemporaryDirectory() as tmp:
        id_bin = Path(tmp) / "id.bin"
        id_bin.write_bytes(key + tag)
        word = Path(tmp) / "crc.bin"
        word.write_bytes(struct.pack("<I", crc))
        subprocess.run([args.objcopy, f"--update-section=.image_id={id_bin}",
                        f"--update-section=.image_crc={word}", str(args.elf)], check=True)
    subprocess.run([args.objcopy, "-O", "binary", str(args.elf), str(args.bin)], check=True)
    digest = hashlib.sha256(args.bin.read_bytes()).hexdigest()
    kind = "release" if any(key) else "development"
    print(f"image CRC 0x{crc:08x} over {crc_offset} B, {kind} build, sha256 {digest}")


def release_key() -> bytes:
    text = os.environ.get("ROSBOT_FW_RELEASE_KEY", "")
    if not text:
        return bytes(KEY_SIZE)
    try:
        key = bytes.fromhex(text)
    except ValueError:
        key = b""
    if len(key) != KEY_SIZE:
        sys.exit(f"image_crc: ROSBOT_FW_RELEASE_KEY must be {KEY_SIZE * 2} hex digits")
    return key


if __name__ == "__main__":
    main()
