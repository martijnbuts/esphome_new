import esphome.codegen as cg
from esphome.components.const import CONF_PID
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_NAME
from esphome.types import ConfigType

CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["usb_host"]
DOMAIN = "usb_devices"

CONF_USB_DEVICES_ID = "usb_devices_id"
ICON_USB = "mdi:usb"

usb_devices_ns = cg.esphome_ns.namespace("usb_devices")
USBDevices = usb_devices_ns.class_("USBDevices", cg.PollingComponent)

# The text sensors of the device slots, registered by the text_sensor platform
register_device_text_sensor = cg.slot_list(
    "USB_DEVICES_SLOT_COUNT", "register_device_text_sensor", DOMAIN
)

CONF_NAMES = "names"
CONF_VID = "vid"

NAME_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_VID): cv.hex_uint16_t,
        cv.Required(CONF_PID): cv.hex_uint16_t,
        cv.Required(CONF_NAME): cv.All(cv.string_strict, cv.Length(min=1, max=63)),
    }
)

# update_interval is the fallback rescan; connects and disconnects are picked up immediately
CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(USBDevices),
        # Names for devices that send no name strings, or whose own name is not wanted
        cv.Optional(CONF_NAMES): cv.ensure_list(NAME_SCHEMA),
    }
).extend(cv.polling_component_schema("60s"))


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    if names := config.get(CONF_NAMES):
        cg.add(var.init_names(len(names)))
        for entry in names:
            cg.add(var.add_name(entry[CONF_VID], entry[CONF_PID], entry[CONF_NAME]))
