#!/usr/bin/env python3
"""Offline corruption checks for the release UF2 validator."""
import json
import struct
import unittest
from pathlib import Path
from build_firmware import FLASH_START, RECEIVER_STACK_TOP, RP2350_ARM_S_FAMILY, SETTINGS_START, build_variant, cargo_executable, usb_identity, validate_uf2


def block(address, number=0, total=1):
    data = bytearray(512)
    struct.pack_into("<8I", data, 0, 0x0A324655, 0x9E5D5157, 0x2000,
                     address, 256, number, total, RP2350_ARM_S_FAMILY)
    struct.pack_into("<I", data, 32, RECEIVER_STACK_TOP)
    struct.pack_into("<I", data, 508, 0x0AB16F30)
    return bytes(data)


class Uf2Validation(unittest.TestCase):
    def test_basic_build_cannot_replace_the_full_receiver_artifact(self):
        standard_dir, standard_features, standard_drm, *_ = build_variant({})
        basic_dir, basic_features, basic_drm, *_ = build_variant({"LIONEL_BASIC_RECEIVER": "1"})
        self.assertEqual(standard_dir, "")
        self.assertEqual(standard_drm, "receive")
        self.assertIn("freedv", standard_features)
        self.assertIn("drm-sd", standard_features)
        self.assertNotIn("drm-hf-audio", standard_features)
        self.assertNotIn("drm-journaline", standard_features)
        self.assertNotIn("basic-receiver", standard_features)
        self.assertEqual(basic_dir, "lionel-basic")
        self.assertEqual(basic_drm, "off")
        self.assertIn("basic-receiver", basic_features)
        self.assertNotIn("drm-sd", basic_features)
        self.assertNotIn("freedv", basic_features)

    def test_overclocked_default_and_explicit_builds(self):
        for env in ({}, {"LIONEL_DRM": "receive"}, {"LIONEL_DRM": "audio"}):
            self.assertEqual(build_variant(env)[3], "288")
        self.assertEqual(build_variant({"LIONEL_CLOCK_MHZ": "288"})[0], "lionel-288mhz")
        with self.assertRaises(ValueError):
            build_variant({"LIONEL_CLOCK_MHZ": "150"})

    def test_full_receiver_always_includes_drm(self):
        with self.assertRaises(ValueError):
            build_variant({"LIONEL_DRM": "off"})
        directory, features, *_ = build_variant({"LIONEL_JS8_SOURCE": "/src/js8call"})
        self.assertEqual(directory, "lionel-js8")
        self.assertIn("drm-sd", features)

    def test_drm_builds_also_link_freedv(self):
        for drm, drm_feature in (("receive", "drm-sd"), ("audio", "drm-hf-audio")):
            with self.subTest(drm=drm):
                directory, features, *_ = build_variant({"LIONEL_DRM": drm})
                self.assertEqual(directory, f"drm-{drm}")
                self.assertIn(drm_feature, features)
                self.assertIn("freedv", features)

    def test_journaline_has_a_separate_output_directory(self):
        for drm, directory, audio in (({}, "drm-receive-journaline", False),
                                      ({"LIONEL_DRM": "audio"}, "drm-audio-journaline", True)):
            with self.subTest(drm=drm):
                result, features, *_ = build_variant({**drm, "LIONEL_DRM_JOURNALINE": "1"})
                self.assertEqual(result, directory)
                self.assertIn("drm-journaline", features)
                self.assertEqual("drm-hf-audio" in features, audio)
        for options in ({"LIONEL_DRM_JOURNALINE": "yes"},
                        {"LIONEL_BASIC_RECEIVER": "1", "LIONEL_DRM_JOURNALINE": "1"}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                build_variant(options)

    def test_cargo_executable_uses_reported_path(self):
        manifest = Path("/workspace/firmware/Cargo.toml")
        artifact = {"reason": "compiler-artifact", "manifest_path": str(manifest),
                    "target": {"name": "lionel", "kind": ["bin"]},
                    "executable": "/tmp/custom-target/thumbv8m.main-none-eabihf/release/lionel"}
        self.assertEqual(cargo_executable(json.dumps(artifact), manifest), Path(artifact["executable"]))
        with self.assertRaises(RuntimeError):
            cargo_executable(json.dumps(artifact), Path("/other/Cargo.toml"))

    def test_usb_identity_requires_a_valid_complete_pair(self):
        self.assertEqual(usb_identity({}), (0xc0de, 0x091a))
        self.assertEqual(usb_identity({"LIONEL_USB_VID": "0x1234", "LIONEL_USB_PID": "42"}), (0x1234, 42))
        for values in ({"LIONEL_USB_VID": "12"},
                       {"LIONEL_USB_VID": "0", "LIONEL_USB_PID": "1"},
                       {"LIONEL_USB_VID": "65535", "LIONEL_USB_PID": "1"},
                       {"LIONEL_USB_VID": "0x10000", "LIONEL_USB_PID": "1"},
                       {"LIONEL_USB_VID": "1 ", "LIONEL_USB_PID": "1"}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                usb_identity(values)

    def test_valid_nonoverlapping_flash(self):
        image = block(FLASH_START, 0, 2) + block(FLASH_START + 256, 1, 2)
        self.assertEqual(validate_uf2(image)["blocks"], 2)

    def test_rejects_settings_wrong_family_duplicate_overlap_and_truncation(self):
        good = block(FLASH_START)
        bad_family = bytearray(good)
        struct.pack_into("<I", bad_family, 28, 0x12345678)
        bad_stack = bytearray(good)
        struct.pack_into("<I", bad_stack, 32, 0x20080000)
        for image in [block(SETTINGS_START), bytes(bad_family), bytes(bad_stack), good[:-1],
                      block(FLASH_START, 0, 2) * 2,
                      block(FLASH_START, 0, 2) + block(FLASH_START + 128, 1, 2)]:
            with self.subTest(image_length=len(image)):
                with self.assertRaises(ValueError):
                    validate_uf2(image)


if __name__ == "__main__":
    unittest.main()
