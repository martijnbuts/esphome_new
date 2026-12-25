"""Tests for the exfat option of the fatfs filesystem platform."""

from pathlib import Path

import pytest

from esphome.components.fatfs.filesystem import (
    CONF_EXFAT,
    _copy_fatfs_with_exfat,
    _validate_exfat,
)
import esphome.config_validation as cv
from esphome.const import Toolchain
from esphome.core import CORE, EsphomeError

FFCONF = "#define FF_LBA64\t\t0\n#define FF_FS_EXFAT\t\t0\n/* FF_FS_EXFAT 0 */\n"


@pytest.fixture
def source(tmp_path: Path) -> Path:
    source = tmp_path / "idf" / "fatfs"
    (source / "src").mkdir(parents=True)
    (source / "test_apps").mkdir()
    (source / "src" / "ffconf.h").write_text(FFCONF, encoding="utf-8")
    return source


def test_copy_turns_on_only_exfat(source: Path, tmp_path: Path) -> None:
    dest = tmp_path / "build" / "exfat" / "fatfs"
    _copy_fatfs_with_exfat(source, dest, "6.1.1")
    assert (dest / "src" / "ffconf.h").read_text(encoding="utf-8") == FFCONF.replace(
        "#define FF_FS_EXFAT\t\t0", "#define FF_FS_EXFAT\t\t1"
    )
    assert not (dest / "test_apps").exists()
    assert (source / "src" / "ffconf.h").read_text(encoding="utf-8") == FFCONF


@pytest.mark.parametrize(
    ("version", "copied_again"), [("6.1.1", False), ("6.2.0", True)]
)
def test_copy_is_kept_until_the_idf_version_changes(
    source: Path, tmp_path: Path, version: str, copied_again: bool
) -> None:
    dest = tmp_path / "build" / "exfat" / "fatfs"
    _copy_fatfs_with_exfat(source, dest, "6.1.1")
    (dest / "old").touch()
    _copy_fatfs_with_exfat(source, dest, version)
    assert (dest / "old").exists() is not copied_again


def test_unknown_ffconf_fails_every_time(source: Path, tmp_path: Path) -> None:
    (source / "src" / "ffconf.h").write_text("", encoding="utf-8")
    dest = tmp_path / "build" / "exfat" / "fatfs"
    for _ in range(2):
        with pytest.raises(EsphomeError, match="Cannot turn on exFAT"):
            _copy_fatfs_with_exfat(source, dest, "6.1.1")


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
