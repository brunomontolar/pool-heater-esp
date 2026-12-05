# OTA updates for this device

This device's OTA client (see `main/zb_main.c`'s OTA Upgrade cluster section)
lets you push new firmware over the existing Zigbee mesh through
Zigbee2MQTT, instead of connecting it to a PC via USB. Z2M serves images for
custom/non-certified devices like this one through a **local override
index** rather than its public zigbee-OTA GitHub index, since this device
has no officially assigned Zigbee manufacturer code.

**The very first flash of this OTA-capable firmware still has to happen over
USB** - OTA can only update a device that already has this OTA client code
running. Everything after that first flash can go over Zigbee.

## One-time Z2M setup

Z2M needs to know where your local override index lives. In Z2M's
`configuration.yaml`:

```yaml
ota:
  zigbee_ota_override_index_location: ota/override_index.json
```

**Verify this exact config key against your installed Z2M version's own
docs/config schema before relying on it** - it wasn't independently
confirmed against zigbee2mqtt.io for this writeup (unreachable at the time),
only against the underlying zigbee-herdsman mechanism it calls into
(`setOtaConfiguration()`). The path is relative to Z2M's data directory
unless given as an absolute path or full URL.

Create `<Z2M data dir>/ota/override_index.json` (same relative path you set
above) as a JSON array - one entry per device/image. Start with:

```json
[
  { "url": "ota/pool_heater_esp_v1.0.1.zigbee" }
]
```

`url` can be a path relative to Z2M's data directory, an absolute path, or
an `http(s)://` URL. With just a `url` and no other fields, Z2M reads and
parses that file's own embedded header (magic number, manufacturer code,
image type, file version - the same header `tools/package_ota_image.py`
writes) to figure out which device it's for and whether it's newer than
what a given device currently reports. That keeps a single source of truth
(the packaged image's own header) instead of duplicating version/manufacturer
metadata by hand in this JSON file.

## Releasing a new firmware version

1. Bump `APP_OTA_FILE_VERSION` in `main/app_config.h` to a higher value than
   the one the *currently-deployed* firmware was built with.
2. `idf.py build` as usual - this produces the raw app image, normally at
   `build/pool_heater_esp.bin`.
3. Wrap it in the ZCL OTA container:
   ```sh
   python3 tools/package_ota_image.py \
       --input build/pool_heater_esp.bin \
       --output pool_heater_esp_v1.0.1.zigbee \
       --file-version 0x00000002
   ```
   `--file-version` here must match what you set in step 1.
4. Copy the resulting `.zigbee` file into `<Z2M data dir>/ota/` (or
   wherever your `override_index.json` entry's `url` points).
5. Either restart Z2M, or trigger it to re-read the override index (check
   your Z2M version's own mechanism for this - some versions pick it up on
   the next OTA check without a restart).
6. From Home Assistant/Z2M, trigger an OTA check/update for the device the
   same way you would for any other Zigbee device Z2M manages.

## Why only one OTA slot, and what that means for safety

`partitions.csv` has one extra `ota_0` app slot alongside `factory` -
matching Espressif's own esp-zigbee-sdk OTA client example, not a
three-slot rotation. There is deliberately **no automatic rollback-on-boot-
failure** configured (also matching that reference example): if a pushed
update is corrupt/mismatched it fails its checksum and never applies, but if
it's valid-but-functionally-broken (e.g. a bug that crashes before rejoining
Zigbee), the device has no network path left to self-heal - recovering from
that specific case still needs a USB reflash. Test a new image in a
low-stakes way (e.g. with `auto_control` switched off first) before trusting
it unattended.
