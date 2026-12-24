#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later

import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest


HERE = pathlib.Path(__file__).resolve().parent
SHARE = HERE.parent / "root/usr/local/share/second-row"
GENERATOR = SHARE / "make_second_row_tools_cfg.py"
SETTINGS = SHARE / "second_row.example.cfg"
RACK_TEMPLATE = SHARE / "rack_lift.cfg"
CONFIG_COMMAND = HERE.parent / "root/usr/local/bin/second-row-config"
UPDATE_COMMAND = HERE.parent / "root/usr/local/bin/second-row-update"


class SecondRowGeneratorTest(unittest.TestCase):
    def run_generator(self, directory, settings, level=4, speed_config=None):
        tools = directory / "second_row_tools.cfg"
        rack = directory / "rack_lift.cfg"
        args = [
            sys.executable,
            "-I",
            str(GENERATOR),
            f"--settings={settings}",
            f"--level={level}",
            "--head-fw=test-head-firmware",
            f"--rack-lift={rack}",
            f"--rack-lift-template={RACK_TEMPLATE}",
        ]
        if speed_config:
            args.append(f"--toolchange-speed-config={speed_config}")
        args.append(str(tools))
        result = subprocess.run(
            args,
            capture_output=True,
            text=True,
        )
        return result, tools, rack

    def test_level_four_generates_all_example_hardware(self):
        with tempfile.TemporaryDirectory() as temp:
            result, tools_path, rack_path = self.run_generator(pathlib.Path(temp), SETTINGS)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

            tools = tools_path.read_text()
            rack = rack_path.read_text()
            self.assertIn("max_physical_extruder_num: 7", tools)
            for tool in range(4, 7):
                self.assertIn(f"[extruder{tool}]", tools)
                self.assertIn(f"[park_detector extruder{tool}]", tools)
            self.assertIn("[gcode_button sr_row_down]", tools)
            self.assertIn("[gcode_button sr_row_up]", tools)
            self.assertIn("[servo sr_lock_upper]", tools)
            self.assertIn("[servo sr_lock_lower]", tools)
            self.assertIn("[servo sr_wiper]", tools)
            self.assertIn("[gcode_macro SR_PRIME]", tools)
            self.assertIn("[gcode_macro SR_FLOW_CALIBRATE_T4]", tools)
            self.assertIn("REPLACE_WITH_LIFT_PICO_CHIP_ID", rack)

    def test_paxx_tool_change_speeds_override_settings(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = pathlib.Path(temp)
            speed_config = directory / "10_max_speed.cfg"
            speed_config.write_text(
                "[extruder]\n"
                "fast_move_speed: 550\n"
                "slow_move_speed: 45\n"
                "grab_speed: 30\n"
                "switch_accel: 7000\n"
            )

            result, tools_path, _ = self.run_generator(
                directory, SETTINGS, speed_config=speed_config
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            tools = tools_path.read_text()
            self.assertIn("fast_move_speed: 550", tools)
            self.assertIn("slow_move_speed: 45", tools)
            self.assertIn("grab_speed: 30", tools)
            self.assertIn("switch_accel: 7000", tools)

    def test_feeders_generate_second_pico_and_automatic_load_macros(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = pathlib.Path(temp)
            settings = directory / "feeders.cfg"
            settings.write_text(
                SETTINGS.read_text()
                .replace("feeders: false", "feeders: true")
                .replace(
                    "feeder_chip_id: REPLACE_WITH_FEEDER_PICO_CHIP_ID",
                    "feeder_chip_id: FEEDER0002",
                )
            )

            result, tools_path, _ = self.run_generator(directory, settings)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            tools = tools_path.read_text()
            self.assertIn("[mcu hub2]", tools)
            self.assertIn("[filament_feed left2]", tools)
            self.assertIn("[filament_feed right2]", tools)
            self.assertIn("[filament_entangle_detect e6_filament]", tools)
            self.assertIn("AUTO_FEEDING EXTRUDER={tool} LOAD=1", tools)
            self.assertIn("AUTO_FEEDING EXTRUDER={tool} UNLOAD=1", tools)

    def test_bad_settings_fail_without_output(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = pathlib.Path(temp)
            settings = directory / "bad.cfg"
            settings.write_text(
                "[second_row]\n"
                "level: 1\n"
                "lift_chip_id: lift\n"
                "[head 4]\n"
                "chip_id: head\n"
                "park_position:\n"
                "idle_y: 184.6\n"
            )

            result, tools_path, rack_path = self.run_generator(directory, settings)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("park_position must be X,Y", result.stdout + result.stderr)
            self.assertFalse(tools_path.exists())
            self.assertFalse(rack_path.exists())

    @unittest.skipIf(os.name == "nt", "Windows symlink privileges are required")
    def test_runtime_command_links_and_disables_generated_configs(self):
        with tempfile.TemporaryDirectory() as temp:
            prefix = pathlib.Path(temp)
            share = prefix / "usr/local/share/second-row"
            config = prefix / "oem/printer_data/config/extended"
            klipper = config / "klipper"
            firmware = prefix / "home/lava/firmware_MCU/VERSION"
            share.mkdir(parents=True)
            klipper.mkdir(parents=True)
            firmware.parent.mkdir(parents=True)
            for name in ("make_second_row_tools_cfg.py", "rack_lift.cfg", "second_row.example.cfg"):
                shutil.copy2(SHARE / name, share / name)
            firmware.write_text("test-head-firmware\n")
            (config / "second_row.cfg").write_text(
                "[second_row]\n"
                "level: 0\n"
                "lift_chip_id: lift-id\n"
                "\n"
                "[head 4]\n"
                "chip_id: head-id\n"
                "park_position: 69.8,266.8\n"
                "idle_y: 184.6\n"
                "park_switch: lift:gpio0\n"
            )
            env = os.environ.copy()
            env["SECOND_ROW_PREFIX"] = str(prefix)

            enabled = subprocess.run(
                [sys.executable, "-I", str(CONFIG_COMMAND), "level", "1"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(enabled.returncode, 0, enabled.stdout + enabled.stderr)
            for name in ("second_row_tools.cfg", "rack_lift.cfg"):
                self.assertTrue((klipper / name).is_file())

            status = subprocess.run(
                [sys.executable, "-I", str(CONFIG_COMMAND), "status"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(status.stdout.strip(), "level1")

            disabled = subprocess.run(
                [sys.executable, "-I", str(CONFIG_COMMAND), "disable"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(disabled.returncode, 0, disabled.stdout + disabled.stderr)
            self.assertFalse((klipper / "second_row_tools.cfg").exists())
            self.assertFalse((klipper / "rack_lift.cfg").exists())

    def test_updater_preflight_and_pending_marker(self):
        with tempfile.TemporaryDirectory() as temp:
            prefix = pathlib.Path(temp)
            config = prefix / "oem/printer_data/config/extended"
            by_id = prefix / "dev/serial/by-id"
            firmware = prefix / "home/lava/firmware_MCU"
            klippy = prefix / "home/lava/klipper/klippy/klippy.py"
            config.mkdir(parents=True)
            by_id.mkdir(parents=True)
            firmware.mkdir(parents=True)
            klippy.parent.mkdir(parents=True)
            (config / "second_row.cfg").write_text(
                "[second_row]\n"
                "hub_boot_control: true\n"
                "hub_power_control: relay\n"
                "hub2_chip_id: HUB0002\n"
                "hub_power_pin: hub2:gpio6\n"
                "hub_power_on_level: 0\n"
                "hub_power_off_ms: 10000\n"
                "hub_boot_active_level: 0\n"
                "hub_boot_idle_level: 1\n"
                "hub_boot_4_pin: hub2:gpio0\n"
                "hub_auto_update_on_upgrade: true\n"
                "\n"
                "[head 4]\n"
                "chip_id: HEAD0004\n"
            )
            (by_id / "usb-Klipper_stm32f105xc-old_HEAD0004-if00").write_text("")
            (firmware / "at32f415.bin").write_bytes(b"firmware")
            klippy.write_text("")
            env = os.environ.copy()
            env["SECOND_ROW_PREFIX"] = str(prefix)

            preflight = subprocess.run(
                [
                    sys.executable,
                    "-I",
                    str(UPDATE_COMMAND),
                    "--tool",
                    "4",
                    "--firmware",
                    str(firmware / "at32f415.bin"),
                ],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(preflight.returncode, 0, preflight.stdout + preflight.stderr)
            self.assertIn("DRY RUN: hardware is unchanged", preflight.stdout)
            generated = (prefix / "run/second-row-update/hub-update.cfg").read_text()
            self.assertIn("[output_pin sr_hub_boot4]", generated)
            self.assertIn("pin: hub2:gpio0", generated)
            self.assertIn("value: 0", generated)

            marked = subprocess.run(
                [sys.executable, "-I", str(UPDATE_COMMAND), "--mark-upgrade"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(marked.returncode, 0, marked.stdout + marked.stderr)
            marker = config / ".second-row-firmware-update"
            self.assertTrue(marker.exists())

            canceled = subprocess.run(
                [sys.executable, "-I", str(UPDATE_COMMAND), "--cancel-pending"],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(canceled.returncode, 0, canceled.stdout + canceled.stderr)
            self.assertFalse(marker.exists())


if __name__ == "__main__":
    unittest.main()
