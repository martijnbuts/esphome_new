"""Tests for the code generation of usb_hid."""

from collections.abc import Callable
from pathlib import Path

import pytest
import yaml

from esphome.components import usb_hid
from esphome.core import CORE

ESPHOME_DIR = Path(usb_hid.__file__).parents[2]


def test_only_configured_automations_are_built(
    generate_main: Callable[[str], str],
) -> None:
    main_cpp = generate_main("tests/component_tests/usb_hid/usb_hid.yaml")

    assert "add_on_key_press_automation(" in main_cpp
    assert "add_on_mouse_move_automation(" in main_cpp
    assert "add_on_key_release_automation(" not in main_cpp
    assert "add_on_mouse_wheel_automation(" not in main_cpp
    assert "USE_USB_HID_MEDIA_KEYS" not in {define.name for define in CORE.defines}


@pytest.mark.parametrize("key", ["on_media_key_press", "on_media_key_release"])
def test_media_keys_are_built_when_used(
    generate_main: Callable[[str], str], tmp_path: Path, key: str
) -> None:
    config = tmp_path / "media.yaml"
    config.write_text(
        "esphome: {name: test}\n"
        "esp32: {board: esp32-s3-devkitc-1, framework: {type: esp-idf}}\n"
        f"usb_hid: {{{key}: [{{delay: 1s}}]}}\n"
    )
    main_cpp = generate_main(str(config))

    assert f"add_{key}_automation(" in main_cpp
    assert "USE_USB_HID_MEDIA_KEYS" in {define.name for define in CORE.defines}


def test_driver_version_matches_idf_component_yml() -> None:
    manifest = yaml.safe_load((ESPHOME_DIR / "idf_component.yml").read_text())
    version = manifest["dependencies"]["espressif/usb_host_hid"]["version"]

    assert version == usb_hid.USB_HOST_HID_VERSION
