"""TEST ONLY: a USB webcam (UVC, MJPEG) as a camera entity, with espressif/usb_host_uvc."""

import esphome.codegen as cg
from esphome.components import esp32, usb_host
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.core.entity_helpers import setup_entity
from esphome.types import ConfigType

CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["usb_host", "psram"]
AUTO_LOAD = ["camera"]
DOMAIN = "usb_uvc"

CONF_VID = "vid"
CONF_PID = "pid"
CONF_WIDTH = "width"
CONF_HEIGHT = "height"
CONF_FRAMERATE = "framerate"
CONF_IDLE_FRAMERATE = "idle_framerate"
CONF_FRAME_BUFFER_COUNT = "frame_buffer_count"

usb_uvc_ns = cg.esphome_ns.namespace("usb_uvc")
UVCCamera = usb_uvc_ns.class_("UVCCamera", cg.Component, cg.EntityBase)

CONFIG_SCHEMA = cv.ENTITY_BASE_SCHEMA.extend(
    {
        cv.GenerateID(): cv.declare_id(UVCCamera),
        # 0 takes any camera
        cv.Optional(CONF_VID, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_PID, default=0): cv.hex_uint16_t,
        cv.Optional(CONF_WIDTH, default=640): cv.int_range(min=16, max=4096),
        cv.Optional(CONF_HEIGHT, default=480): cv.int_range(min=16, max=4096),
        cv.Optional(CONF_FRAMERATE, default=15): cv.int_range(min=1, max=60),
        # Still image for Home Assistant when nobody streams, in frames per second; 0 turns it off
        cv.Optional(CONF_IDLE_FRAMERATE, default=0.1): cv.float_range(min=0, max=1),
        cv.Optional(CONF_FRAME_BUFFER_COUNT, default=3): cv.int_range(min=2, max=4),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    cg.add_define("USE_CAMERA")
    # Same commit as usb_host, so the driver uses the patched espressif/usb
    esp32.add_idf_component(
        name="espressif/usb_host_uvc",
        repo=usb_host.ESP_USB_REPO,
        ref=usb_host.ESP_USB_REF,
        path="host/class/uvc/usb_host_uvc",
    )
    idle = config[CONF_IDLE_FRAMERATE]
    var = cg.new_Pvariable(
        config[CONF_ID],
        config[CONF_VID],
        config[CONF_PID],
        config[CONF_WIDTH],
        config[CONF_HEIGHT],
        config[CONF_FRAMERATE],
        config[CONF_FRAME_BUFFER_COUNT],
        int(1000 / idle) if idle else 0,
    )
    await setup_entity(var, config, "camera")
    await cg.register_component(var, config)
