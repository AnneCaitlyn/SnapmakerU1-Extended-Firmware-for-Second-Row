# Second-row mod

This experimental mod adds 1 to 4 extra physical toolheads to Extended
Firmware. Build it with:

```bash
./dev.sh make build PROFILE=extended-secondrow
```

The feature is disabled after installation. In **Firmware Config**, run
**Second row: detect heads**, check `extended/second_row.cfg`, then choose the
wiring level under **Second row toolheads (T4-T7)**.

## Contents

- `11-patch-klipper/`: changes the PAXX 12 2.2.0 Klipper host tree from the
  fixed 4-tool assumptions to the configured physical-tool count.
- `50-feature-second-row/`: generates the `T4`-`T7` and rack-lift Klipper
  configs at boot, exposes the settings in Firmware Config, stores Pico A and
  Pico B firmware in the image, and adds feeder, priming, flow calibration, and
  wiping support for the rear-right station.
- `12-feature-max-speed/`: regenerates the second-row tool-change config after
  Firmware Config changes the PAXX Max Speed tier.
- `13-feature-firmware-upgrade/`: schedules guarded `T4`-`T7` updates before
  firmware image upgrades.

The mod does not add heads to the stock touchscreen, Snapmaker apps, or
HelixScreen. Klipper and the web UIs can use the configured extra tools.
The mod also restarts HelixScreen when it misses printer discovery after
Klipper starts.

Build artifacts use `extended-second-row` in place of the `extended-secondrow`
profile name. Additional mods follow it, for example
`U1_extended-second-row-afc_<version>_upgrade.bin`.

## Pico firmware

The root filesystem includes `u1-klipper-2.2.0-rp2350.uf2` for lift Pico A and
`u1-klipper-2.2.0-rp2350-b.uf2` for feeder and control Pico B. Both are built
from Snapmaker `u1-klipper` revision `ec74215` with the RP2350 port at upstream
Klipper revision `14c105b86`. Variant B has no initial GPIO drive.

Build either variant with:

```bash
FORK_REV=ec74215 VARIANT=A bash overlays/mods/secondrow/50-feature-second-row/lift/build_firmware.sh
FORK_REV=ec74215 VARIANT=B bash overlays/mods/secondrow/50-feature-second-row/lift/build_firmware.sh
```

The build needs Git, `make`, Python 3, `gcc-arm-none-eabi`, and
`libnewlib-arm-none-eabi`.

## Safety and limits

This feature moves the bed, carriage, tool rack, and motor-driven lift. Check
the configured holder positions, lift travel, switch pins, lock angles, and
motor direction with the rack unloaded before enabling it on a printer. A
missing head or Pico prevents Klipper from starting while the generated
configs are enabled.

Feeder support stays disabled by default. The targeted updater also requires
independent HUB power and per-head BOOT wiring; its dry-run mode does not
change hardware.

The Klipper patch is specific to the PAXX 12 stock 2.2.0 base. Future firmware
updates must verify and rebase the patch before building this profile.

## Test

```bash
python3 overlays/mods/secondrow/50-feature-second-row/test/second_row_test.py
```
