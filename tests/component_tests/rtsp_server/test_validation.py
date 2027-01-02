"""Tests for the cameras rtsp_server accepts."""

from typing import Any

import pytest

from esphome import config_validation as cv
from esphome.components import rtsp_server
from esphome.components.const import CONF_JPEG_QUALITY, CONF_PIXEL_FORMAT
from esphome.const import CONF_RESOLUTION
import esphome.final_validate as fv
from esphome.types import ConfigType


def _esp32_camera(**options: Any) -> ConfigType:
    return {
        "esp32_camera": {
            CONF_PIXEL_FORMAT: "JPEG",
            CONF_JPEG_QUALITY: 10,
            CONF_RESOLUTION: "640X480",
            **options,
        }
    }


def _usb_uvc(resolution: list[int] | str) -> ConfigType:
    return {"usb_uvc": {CONF_RESOLUTION: resolution}}


def _validate(full_config: ConfigType) -> None:
    token = fv.full_config.set(full_config)
    try:
        rtsp_server.FINAL_VALIDATE_SCHEMA({})
    finally:
        fv.full_config.reset(token)


@pytest.mark.parametrize(
    "full_config",
    [
        _esp32_camera(),
        _usb_uvc([640, 480]),
        _usb_uvc([1920, 1080]),
        _usb_uvc("auto"),
    ],
)
def test_accepts_camera(full_config: ConfigType) -> None:
    _validate(full_config)


@pytest.mark.parametrize(
    ("full_config", "match"),
    [
        ({}, "requires a camera, add an 'esp32_camera:' or 'usb_uvc:' block"),
        (_esp32_camera(**{CONF_PIXEL_FORMAT: "GRAYSCALE"}), "cannot stream"),
        (
            _esp32_camera(**{CONF_PIXEL_FORMAT: "RGB565", CONF_JPEG_QUALITY: 0}),
            "set 'jpeg_quality'",
        ),
        (_esp32_camera(**{CONF_RESOLUTION: "2560X1920"}), "got 2560x1920"),
        (_usb_uvc([2048, 1536]), "lower 'resolution' in 'usb_uvc:'"),
    ],
)
def test_rejects_camera(full_config: ConfigType, match: str) -> None:
    with pytest.raises(cv.Invalid, match=match):
        _validate(full_config)
