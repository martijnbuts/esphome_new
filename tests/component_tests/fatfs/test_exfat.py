"""Tests for the exfat option of the fatfs filesystem platform."""

import asyncio
import os
from pathlib import Path

import pytest

from esphome.components.esp32 import KEY_ESP32, KEY_SDKCONFIG_OPTIONS
from esphome.components.fatfs.filesystem import (
    CONF_EXFAT,
    _copy_fatfs_with_exfat,
    _enable_exfat,
    _validate_exfat,
)
import esphome.config_validation as cv
from esphome.const import Toolchain
from esphome.core import CORE, EsphomeError

FFCONF = """#define FF_USE_TRIM\t\t1
#define FF_LBA64\t\t0
#define FF_MIN_GPT\t\t0x10000000
#define FF_FS_EXFAT\t\t0
/* FF_FS_EXFAT 0 */
"""
FFCONF_EXFAT = """#define FF_USE_TRIM\t\t1
#define FF_LBA64\t\t1
#define FF_MIN_GPT\t\t0x100000000
#define FF_FS_EXFAT\t\t1
/* FF_FS_EXFAT 0 */
"""


@pytest.fixture
def source(tmp_path: Path) -> Path:
    source = tmp_path / "idf" / "fatfs"
    (source / "src").mkdir(parents=True)
    (source / "test_apps").mkdir()
    (source / "test_apps" / "main.c").touch()
    (source / "src" / "ff.c").write_text("old", encoding="utf-8")
    (source / "src" / "ffconf.h").write_text(FFCONF, encoding="utf-8")
    return source


def _files(path: Path) -> dict[str, str]:
    return {
        file.relative_to(path).as_posix(): file.read_text(encoding="utf-8")
        for file in path.rglob("*")
        if file.is_file()
    }


def test_copy_changes_only_the_exfat_settings(source: Path, tmp_path: Path) -> None:
    dest = tmp_path / "build" / "exfat" / "fatfs"
    _copy_fatfs_with_exfat(source, dest)
    assert _files(dest) == {
        "src/ff.c": "old",
        "src/ffconf.h": FFCONF_EXFAT,
    }
    assert (source / "src" / "ffconf.h").read_text(encoding="utf-8") == FFCONF


def test_copy_follows_the_source(source: Path, tmp_path: Path) -> None:
    """A changed ESP-IDF checkout is picked up, and unchanged files are not written again."""
    dest = tmp_path / "build" / "exfat" / "fatfs"
    _copy_fatfs_with_exfat(source, dest)
    os.utime(dest / "src" / "ffconf.h", (0, 0))
    (dest / "src" / "removed.c").touch()
    (source / "src" / "ff.c").write_text("new", encoding="utf-8")
    _copy_fatfs_with_exfat(source, dest)
    assert (dest / "src" / "ff.c").read_text(encoding="utf-8") == "new"
    assert not (dest / "src" / "removed.c").exists()
    assert (dest / "src" / "ffconf.h").stat().st_mtime == 0


@pytest.mark.parametrize("line", ["FF_FS_EXFAT", "FF_LBA64", "FF_MIN_GPT"])
def test_unknown_ffconf_fails(source: Path, tmp_path: Path, line: str) -> None:
    (source / "src" / "ffconf.h").write_text(
        FFCONF.replace(f"#define {line}", "#define OTHER"), encoding="utf-8"
    )
    with pytest.raises(EsphomeError, match="Cannot turn on exFAT"):
        _copy_fatfs_with_exfat(source, tmp_path / "fatfs")


@pytest.mark.parametrize("exfat", [True, False])
def test_exfat_needs_the_esp_idf_toolchain(exfat: bool) -> None:
    CORE.toolchain = Toolchain.PLATFORMIO
    config = {CONF_EXFAT: exfat}
    if not exfat:
        assert _validate_exfat(config) == config
        return
    with pytest.raises(cv.Invalid, match="toolchain: esp-idf") as err:
        _validate_exfat(config)
    assert err.value.path == [CONF_EXFAT]


def test_exfat_passes_with_the_esp_idf_toolchain() -> None:
    CORE.toolchain = Toolchain.ESP_IDF
    _validate_exfat({CONF_EXFAT: True})


def test_exfat_needs_long_file_names() -> None:
    CORE.data[KEY_ESP32] = {KEY_SDKCONFIG_OPTIONS: {"CONFIG_FATFS_LFN_NONE": True}}
    with pytest.raises(EsphomeError, match="needs long file names"):
        asyncio.run(_enable_exfat())
