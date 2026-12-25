from dataclasses import dataclass, field
from pathlib import Path
import re
import shutil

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
from esphome.helpers import rmtree
from esphome.types import ConfigType

from . import DOMAIN

CODEOWNERS = ["@clydebarrow"]

fatfs_ns = cg.esphome_ns.namespace("fatfs")
FatFs = fatfs_ns.class_("FatFs", filesystem.Filesystem)

CONF_EXFAT = "exfat"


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


def _copy_fatfs_with_exfat(source: Path, dest: Path, version: str) -> None:
    """Copy ESP-IDF's fatfs component to dest with exFAT on; does nothing if dest is up to date."""
    stamp = dest / ".esphome_exfat"
    if stamp.is_file() and stamp.read_text(encoding="utf-8") == version:
        return
    if dest.exists():
        rmtree(dest)
    shutil.copytree(
        source, dest, ignore=shutil.ignore_patterns("host_test", "test_apps")
    )
    header = dest / "src" / "ffconf.h"
    text, count = re.subn(
        r"^(#define\s+FF_FS_EXFAT\s+)0\b",
        r"\g<1>1",
        header.read_text(encoding="utf-8"),
        flags=re.MULTILINE,
    )
    if count != 1:
        raise EsphomeError(f"Cannot turn on exFAT in the FatFs of ESP-IDF {version}")
    header.write_text(text, encoding="utf-8")
    stamp.write_text(version, encoding="utf-8")


@coroutine_with_priority(CoroPriority.FINAL)
async def _enable_exfat() -> None:
    # ESP-IDF has no option for exFAT, so the build uses a copy of its fatfs component
    from esphome.espidf.toolchain import _get_idf_path

    version = str(esp32.idf_version())
    dest = CORE.relative_build_path("exfat", "fatfs")
    _copy_fatfs_with_exfat(_get_idf_path() / "components" / "fatfs", dest, version)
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
