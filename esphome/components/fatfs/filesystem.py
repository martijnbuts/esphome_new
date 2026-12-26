from dataclasses import dataclass, field
from pathlib import Path
import re

import esphome.codegen as cg
from esphome.components import esp32, filesystem
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.core import (
    CORE,
    ID,
    CoroPriority,
    EsphomeError,
    core_data_accessor,
    coroutine_with_priority,
)
from esphome.helpers import copy_file_if_changed, write_file_if_changed
from esphome.types import ConfigType

from . import DOMAIN

CODEOWNERS = ["@clydebarrow"]

fatfs_ns = cg.esphome_ns.namespace("fatfs")
FatFs = fatfs_ns.class_("FatFs", filesystem.Filesystem)

CONF_EXFAT = "exfat"

_TEST_DIRS = ("host_test", "test_apps")

# Media sold or formatted as exFAT can have a GPT partition table, which FatFs reads only with 64-bit block numbers.
# Formatting keeps making an MBR, which more devices read, on media of any size.
_EXFAT_SETTINGS = {
    "FF_FS_EXFAT": "1",
    "FF_LBA64": "1",
    "FF_MIN_GPT": "0x100000000",
}


def _validate_exfat(config: ConfigType) -> ConfigType:
    if config[CONF_EXFAT] and not CORE.using_toolchain_esp_idf:
        raise cv.Invalid("exFAT needs 'toolchain: esp-idf'", path=[CONF_EXFAT])
    return config


CONFIG_SCHEMA = cv.All(
    filesystem.filesystem_schema(FatFs).extend(
        {cv.Optional(CONF_EXFAT, default=False): cv.boolean}
    ),
    cv.only_on_esp32,
    _validate_exfat,
)
FINAL_VALIDATE_SCHEMA = filesystem.final_validate_filesystem


@dataclass
class FatfsData:
    filesystems: list[ID] = field(default_factory=list)
    exfat: bool = False


_get_data = core_data_accessor(DOMAIN, FatfsData)


@coroutine_with_priority(CoroPriority.FINAL)
async def _set_lock_count() -> None:
    # FatFs refuses a second writer of a file, and removing or renaming an open file, only with one lock
    # entry per open file and directory on all its drives
    count = sum(sum(filesystem.pool_sizes(fs_id)) for fs_id in _get_data().filesystems)
    esp32.add_idf_sdkconfig_option("CONFIG_FATFS_FS_LOCK", count)


def _copy_fatfs_with_exfat(source: Path, dest: Path) -> None:
    """Make dest a copy of ESP-IDF's fatfs component with exFAT on, writing only files that differ."""
    config_header = Path("src", "ffconf.h")
    text = (source / config_header).read_text(encoding="utf-8")
    for name, value in _EXFAT_SETTINGS.items():
        text, count = re.subn(
            rf"^(#define\s+{name}\s+)\w+",
            rf"\g<1>{value}",
            text,
            flags=re.MULTILINE,
        )
        if count != 1:
            raise EsphomeError(f"Cannot turn on exFAT in {source / config_header}")
    write_file_if_changed(dest / config_header, text)
    keep = {config_header}
    for path in source.rglob("*"):
        name = path.relative_to(source)
        if name in keep or name.parts[0] in _TEST_DIRS or not path.is_file():
            continue
        copy_file_if_changed(path, dest / name)
        keep.add(name)
    for path in list(dest.rglob("*")):
        if path.is_file() and path.relative_to(dest) not in keep:
            path.unlink()


@coroutine_with_priority(CoroPriority.FINAL)
async def _enable_exfat() -> None:
    # ESP-IDF has no option for exFAT, so the build uses a copy of its fatfs component
    from esphome.espidf.toolchain import _get_idf_path

    if esp32.is_idf_sdkconfig_option_enabled("CONFIG_FATFS_LFN_NONE"):
        raise EsphomeError(
            f"'{CONF_EXFAT}' needs long file names; remove CONFIG_FATFS_LFN_NONE from sdkconfig_options"
        )
    dest = CORE.relative_build_path("exfat", "fatfs")
    _copy_fatfs_with_exfat(_get_idf_path() / "components" / "fatfs", dest)
    esp32.add_idf_component(name="fatfs", path=str(dest))


async def to_code(config: ConfigType) -> None:
    esp32.require_fatfs()
    # Use ESPHome's time zone for file times; see __wrap_get_fattime() in fatfs.cpp
    cg.add_build_flag("-Wl,--wrap=get_fattime")
    var = await filesystem.new_filesystem(config)
    await cg.register_component(var, config)
    data = _get_data()
    if not data.filesystems:
        CORE.add_job(_set_lock_count)
    data.filesystems.append(config[CONF_ID])
    if config[CONF_EXFAT] and not data.exfat:
        data.exfat = True
        # The exFAT code in ff.c does not compile without this option
        esp32.add_idf_sdkconfig_option("CONFIG_FATFS_USE_LABEL", True)
        CORE.add_job(_enable_exfat)
