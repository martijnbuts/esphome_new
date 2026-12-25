"""The microphone of a Bluetooth headset or speaker (Hands-Free Profile) on a usb_bluetooth dongle."""

import esphome.codegen as cg
from esphome.components import audio, microphone
from esphome.components.esp32 import add_idf_sdkconfig_option
import esphome.config_validation as cv
from esphome.const import (
    CONF_BITS_PER_SAMPLE,
    CONF_ID,
    CONF_NUM_CHANNELS,
    CONF_SAMPLE_RATE,
)
from esphome.types import ConfigType

from .. import (
    CONF_USB_BLUETOOTH_ID,
    DOMAIN as DOMAIN,
    USBBluetooth,
    require_a2dp,
    usb_bluetooth_ns,
)

AUTO_LOAD = ["audio"]
DEPENDENCIES = ["usb_bluetooth"]

USBBluetoothMicrophone = usb_bluetooth_ns.class_(
    "USBBluetoothMicrophone",
    microphone.Microphone,
    cg.Component,
    cg.Parented.template(USBBluetooth),
)


def _set_stream_limits(config: ConfigType) -> ConfigType:
    audio.set_stream_limits(
        min_bits_per_sample=16,
        max_bits_per_sample=16,
        min_channels=1,
        max_channels=1,
        min_sample_rate=8000,
        max_sample_rate=8000,
    )(config)
    return config


CONFIG_SCHEMA = cv.All(
    microphone.MICROPHONE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(USBBluetoothMicrophone),
            cv.GenerateID(CONF_USB_BLUETOOTH_ID): cv.use_id(USBBluetooth),
            # Fixed by the CVSD voice codec
            cv.Optional(CONF_SAMPLE_RATE, default=8000): cv.one_of(8000, int=True),
            cv.Optional(CONF_NUM_CHANNELS, default=1): cv.one_of(1, int=True),
            cv.Optional(CONF_BITS_PER_SAMPLE, default="16bit"): cv.All(
                cv.float_with_unit("bits", "bit"), cv.one_of(16, int=True)
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _set_stream_limits,
)


def _final_validate(config: ConfigType) -> ConfigType:
    require_a2dp(config[CONF_USB_BLUETOOTH_ID], "The microphone platform")
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    cg.add_define("USE_USB_BLUETOOTH_MICROPHONE")
    add_idf_sdkconfig_option("CONFIG_BT_HFP_ENABLE", True)
    add_idf_sdkconfig_option("CONFIG_BT_HFP_AG_ENABLE", True)
    add_idf_sdkconfig_option("CONFIG_BT_HFP_CLIENT_ENABLE", False)
    add_idf_sdkconfig_option("CONFIG_BT_HFP_AUDIO_DATA_PATH_HCI", True)
    add_idf_sdkconfig_option("CONFIG_BT_HFP_USE_EXTERNAL_CODEC", True)
    add_idf_sdkconfig_option("CONFIG_BT_HFP_WBS_ENABLE", False)
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_USB_BLUETOOTH_ID])
    await microphone.register_microphone(var, config)
