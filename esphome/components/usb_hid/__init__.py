"""USB keyboards and mice (USB HID boot protocol)."""

from esphome import automation
import esphome.codegen as cg
from esphome.components import esp32, key_provider
import esphome.config_validation as cv
from esphome.types import ConfigType

CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["esp32"]
# usb_host installs the USB host library, services its events and limits the variants
AUTO_LOAD = ["key_provider", "usb_host"]
DOMAIN = "usb_hid"

# Keep in sync with esphome/idf_component.yml
USB_HOST_HID_VERSION = "1.3.0"

CONF_ON_GAMEPAD = "on_gamepad"
CONF_ON_KEY_PRESS = "on_key_press"
CONF_ON_KEY_RELEASE = "on_key_release"
CONF_ON_MEDIA_KEY_PRESS = "on_media_key_press"
CONF_ON_MEDIA_KEY_RELEASE = "on_media_key_release"
CONF_ON_MOUSE_BUTTON_PRESS = "on_mouse_button_press"
CONF_ON_MOUSE_BUTTON_RELEASE = "on_mouse_button_release"
CONF_ON_MOUSE_MOVE = "on_mouse_move"
CONF_ON_MOUSE_WHEEL = "on_mouse_wheel"

usb_hid_ns = cg.esphome_ns.namespace("usb_hid")
USBHID = usb_hid_ns.class_("USBHID", cg.Component, key_provider.KeyProvider)
GamepadState = usb_hid_ns.struct("GamepadState")

_AUTOMATION_LISTS = (
    automation.AutomationList(
        CONF_ON_GAMEPAD,
        "USB_HID_ON_GAMEPAD_COUNT",
        [(cg.uint8, "number"), (GamepadState, "x")],
    ),
    automation.AutomationList(
        CONF_ON_KEY_PRESS,
        "USB_HID_ON_KEY_PRESS_COUNT",
        [(cg.uint8, "x"), (cg.uint8, "modifiers")],
    ),
    automation.AutomationList(
        CONF_ON_KEY_RELEASE,
        "USB_HID_ON_KEY_RELEASE_COUNT",
        [(cg.uint8, "x"), (cg.uint8, "modifiers")],
    ),
    automation.AutomationList(
        CONF_ON_MEDIA_KEY_PRESS,
        "USB_HID_ON_MEDIA_KEY_PRESS_COUNT",
        [(cg.uint16, "x")],
    ),
    automation.AutomationList(
        CONF_ON_MEDIA_KEY_RELEASE,
        "USB_HID_ON_MEDIA_KEY_RELEASE_COUNT",
        [(cg.uint16, "x")],
    ),
    automation.AutomationList(
        CONF_ON_MOUSE_MOVE,
        "USB_HID_ON_MOUSE_MOVE_COUNT",
        [(cg.int_, "x"), (cg.int_, "y")],
    ),
    automation.AutomationList(
        CONF_ON_MOUSE_WHEEL, "USB_HID_ON_MOUSE_WHEEL_COUNT", [(cg.int_, "x")]
    ),
    automation.AutomationList(
        CONF_ON_MOUSE_BUTTON_PRESS,
        "USB_HID_ON_MOUSE_BUTTON_PRESS_COUNT",
        [(cg.uint8, "x")],
    ),
    automation.AutomationList(
        CONF_ON_MOUSE_BUTTON_RELEASE,
        "USB_HID_ON_MOUSE_BUTTON_RELEASE_COUNT",
        [(cg.uint8, "x")],
    ),
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(USBHID),
        cv.Optional(CONF_ON_GAMEPAD): automation.validate_automation(),
        cv.Optional(CONF_ON_KEY_PRESS): automation.validate_automation(),
        cv.Optional(CONF_ON_KEY_RELEASE): automation.validate_automation(),
        cv.Optional(CONF_ON_MEDIA_KEY_PRESS): automation.validate_automation(),
        cv.Optional(CONF_ON_MEDIA_KEY_RELEASE): automation.validate_automation(),
        cv.Optional(CONF_ON_MOUSE_MOVE): automation.validate_automation(),
        cv.Optional(CONF_ON_MOUSE_WHEEL): automation.validate_automation(),
        cv.Optional(CONF_ON_MOUSE_BUTTON_PRESS): automation.validate_automation(),
        cv.Optional(CONF_ON_MOUSE_BUTTON_RELEASE): automation.validate_automation(),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    esp32.add_idf_component(name="espressif/usb_host_hid", ref=USB_HOST_HID_VERSION)
    if CONF_ON_MEDIA_KEY_PRESS in config or CONF_ON_MEDIA_KEY_RELEASE in config:
        cg.add_define("USE_USB_HID_MEDIA_KEYS")
        cg.add_define("USE_USB_HID_OTHER_REPORTS")
    if CONF_ON_GAMEPAD in config:
        cg.add_define("USE_USB_HID_GAMEPADS")
        cg.add_define("USE_USB_HID_OTHER_REPORTS")
    var = await cg.new_component(config)
    await automation.build_automation_lists(var, config, _AUTOMATION_LISTS)
