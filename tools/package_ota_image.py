#!/usr/bin/env python3
"""Wraps a raw ESP-IDF app .bin in a ZCL OTA Upgrade image container.

This device's OTA client (main/zb_main.c) only understands the simplest
valid container: a 56-byte mandatory header with no optional fields,
followed by one 6-byte sub-element header (tag 0x0000, "Upgrade Image"),
then the raw app .bin. That's exactly what this script writes - no
optional fields, no multi-element images.

The container header format (magic, field offsets/sizes below) matches the
ZCL OTA Upgrade cluster's file format as implemented by zigbee-herdsman
(Zigbee2MQTT's OTA stack) and Espressif's own esp-zigbee-sdk OTA client
example, so an image built by this script is valid input for both the
device and for Z2M's local OTA override index.

Usage:
    python3 tools/package_ota_image.py \\
        --input build/pool_heater_esp.bin \\
        --output pool_heater_esp_v2.zigbee \\
        --file-version 0x00000002

--manufacturer-id/--image-type default to the values in main/app_config.h
(APP_OTA_MANUFACTURER_ID/APP_OTA_IMAGE_TYPE) - only override these if you've
changed those constants too, and keep both sides in sync either way.
--file-version must be strictly greater than the value currently running on
the device (main/app_config.h's APP_OTA_FILE_VERSION at the time that image
was built) - Z2M/zigbee-herdsman won't offer an image that isn't newer than
what the device reports.
"""
import argparse
import struct
import sys

OTA_MAGIC = 0x0BEEF11E
HEADER_VERSION = 0x0100
HEADER_LENGTH = 56  # mandatory header only, no optional fields
FIELD_CONTROL = 0x0000  # no optional fields present
STACK_VERSION_ZIGBEE_PRO = 2
HEADER_STRING_LEN = 32
ELEMENT_TAG_UPGRADE_IMAGE = 0x0000
ELEMENT_HEADER_LEN = 6  # tag (u16) + length (u32)

# Must match main/app_config.h's APP_OTA_MANUFACTURER_ID/APP_OTA_IMAGE_TYPE.
DEFAULT_MANUFACTURER_ID = 0x8001
DEFAULT_IMAGE_TYPE = 0x0001


def build_image(raw_app_bytes: bytes, manufacturer_id: int, image_type: int, file_version: int,
                 header_string: str) -> bytes:
    if not (0 <= manufacturer_id <= 0xFFFF):
        raise ValueError("manufacturer-id must fit in 16 bits")
    if not (0 <= image_type <= 0xFFFF):
        raise ValueError("image-type must fit in 16 bits")
    if not (0 <= file_version <= 0xFFFFFFFF):
        raise ValueError("file-version must fit in 32 bits")

    header_string_bytes = header_string.encode("ascii", errors="replace")[:HEADER_STRING_LEN]
    header_string_bytes = header_string_bytes.ljust(HEADER_STRING_LEN, b"\x00")

    total_image_size = HEADER_LENGTH + ELEMENT_HEADER_LEN + len(raw_app_bytes)

    header = struct.pack(
        "<IHHHHHIH32sI",
        OTA_MAGIC,
        HEADER_VERSION,
        HEADER_LENGTH,
        FIELD_CONTROL,
        manufacturer_id,
        image_type,
        file_version,
        STACK_VERSION_ZIGBEE_PRO,
        header_string_bytes,
        total_image_size,
    )
    assert len(header) == HEADER_LENGTH, f"header is {len(header)} bytes, expected {HEADER_LENGTH}"

    element_header = struct.pack("<HI", ELEMENT_TAG_UPGRADE_IMAGE, len(raw_app_bytes))

    return header + element_header + raw_app_bytes


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", required=True, help="raw ESP-IDF app .bin (e.g. build/pool_heater_esp.bin)")
    parser.add_argument("--output", required=True, help="output path for the packaged OTA image")
    parser.add_argument("--file-version", required=True, type=lambda s: int(s, 0),
                         help="new firmware version, as a 32-bit int (e.g. 0x00000002 or 2) - "
                              "must be greater than the version currently running on the device")
    parser.add_argument("--manufacturer-id", type=lambda s: int(s, 0), default=DEFAULT_MANUFACTURER_ID,
                         help=f"must match APP_OTA_MANUFACTURER_ID in main/app_config.h (default 0x{DEFAULT_MANUFACTURER_ID:04x})")
    parser.add_argument("--image-type", type=lambda s: int(s, 0), default=DEFAULT_IMAGE_TYPE,
                         help=f"must match APP_OTA_IMAGE_TYPE in main/app_config.h (default 0x{DEFAULT_IMAGE_TYPE:04x})")
    parser.add_argument("--header-string", default="PoolCtrl TempPump OTA",
                         help="free-form 32-byte descriptive string embedded in the image header")
    args = parser.parse_args()

    with open(args.input, "rb") as f:
        raw_app_bytes = f.read()

    if not raw_app_bytes:
        print(f"error: {args.input} is empty", file=sys.stderr)
        return 1
    if raw_app_bytes[0] != 0xE9:
        # ESP-IDF app images start with this magic byte - esp_ota_write()
        # rejects anything else, so catch an obviously-wrong input file here
        # instead of letting the device discover it mid-transfer.
        print(f"error: {args.input} doesn't look like an ESP-IDF app image "
              f"(first byte is 0x{raw_app_bytes[0]:02x}, expected 0xe9)", file=sys.stderr)
        return 1

    image = build_image(raw_app_bytes, args.manufacturer_id, args.image_type, args.file_version, args.header_string)

    with open(args.output, "wb") as f:
        f.write(image)

    print(f"Wrote {args.output}: {len(image)} bytes "
          f"(header {HEADER_LENGTH}, element header {ELEMENT_HEADER_LEN}, app image {len(raw_app_bytes)})")
    print(f"  manufacturer_id=0x{args.manufacturer_id:04x} image_type=0x{args.image_type:04x} "
          f"file_version=0x{args.file_version:08x}")
    print("Now update zigbee2mqtt/ota/index.json with this file's path and the same "
          "manufacturerCode/imageType/fileVersion - see zigbee2mqtt/ota/README.md.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
