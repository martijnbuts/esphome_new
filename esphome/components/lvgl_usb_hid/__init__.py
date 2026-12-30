"""USB mouse and keyboard as LVGL input (cursor, click, scroll, keys, typing)."""

import esphome.codegen as cg
from esphome.components.usb_hid import USBHID
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["lvgl", "usb_hid"]
DOMAIN = "lvgl_usb_hid"

CONF_HIDE_AFTER = "hide_after"
CONF_KEYBOARD = "keyboard"
CONF_POINTER = "pointer"
CONF_USB_HID_ID = "usb_hid_id"

lvgl_usb_hid_ns = cg.esphome_ns.namespace("lvgl_usb_hid")
LvglUsbHid = lvgl_usb_hid_ns.class_("LvglUsbHid", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(LvglUsbHid),
        cv.GenerateID(CONF_USB_HID_ID): cv.use_id(USBHID),
        cv.Optional(CONF_POINTER, default=True): cv.boolean,
        cv.Optional(CONF_KEYBOARD, default=True): cv.boolean,
        # The cursor hides when the mouse has not moved this long; the next motion shows it
        cv.Optional(
            CONF_HIDE_AFTER, default="10s"
        ): cv.positive_time_period_milliseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    parent = await cg.get_variable(config[CONF_USB_HID_ID])
    var = cg.new_Pvariable(config[CONF_ID], parent)
    await cg.register_component(var, config)
    cg.add(var.set_pointer(config[CONF_POINTER]))
    cg.add(var.set_keyboard(config[CONF_KEYBOARD]))
    cg.add(var.set_hide_after(config[CONF_HIDE_AFTER].total_milliseconds))
