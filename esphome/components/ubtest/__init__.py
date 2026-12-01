"""TEMPORARY hardware test harness for usb_bluetooth. Not part of any pull request."""

import esphome.codegen as cg
from esphome.components import logger, usb_bluetooth
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

DEPENDENCIES = ["usb_bluetooth", "logger"]

CONF_USB_BLUETOOTH_ID = "usb_bluetooth_id"
CONF_RUN = "run"
CONF_RESTARTS = "restarts"
CONF_REPLUGS = "replugs"
CONF_QUICK_REPLUGS = "quick_replugs"
CONF_DOWNLOAD_INTERRUPTS = "download_interrupts"

ubtest_ns = cg.esphome_ns.namespace("ubtest")
UBTest = ubtest_ns.class_("UBTest", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(UBTest),
        cv.GenerateID(CONF_USB_BLUETOOTH_ID): cv.use_id(usb_bluetooth.USBBluetooth),
        cv.Required(CONF_RUN): cv.uint32_t,
        cv.Optional(CONF_RESTARTS, default=10): cv.int_range(min=1, max=100),
        cv.Optional(CONF_REPLUGS, default=10): cv.int_range(min=0, max=100),
        cv.Optional(CONF_QUICK_REPLUGS, default=10): cv.int_range(min=0, max=100),
        cv.Optional(CONF_DOWNLOAD_INTERRUPTS, default=0): cv.int_range(min=0, max=50),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_bluetooth(await cg.get_variable(config[CONF_USB_BLUETOOTH_ID])))
    cg.add(var.set_run(config[CONF_RUN]))
    cg.add(
        var.set_counts(
            config[CONF_RESTARTS],
            config[CONF_REPLUGS],
            config[CONF_QUICK_REPLUGS],
            config[CONF_DOWNLOAD_INTERRUPTS],
        )
    )
    logger.request_log_listener()
    cg.add_build_flag("-Wl,--wrap=__assert_func")
    cg.add_build_flag("-Wl,--wrap=_esp_error_check_failed")
    cg.add_build_flag("-Wl,--wrap=ext_hub_request")
