"""Bench only: a simulated USB audio driver and the cases that run on it."""
import esphome.codegen as cg
from esphome.components import microphone, speaker
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["usb_audio"]
UacSim = cg.esphome_ns.namespace("uac_sim").class_("UacSim", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(UacSim),
        cv.Required("speaker"): cv.use_id(speaker.Speaker),
        cv.Required("microphone"): cv.use_id(microphone.Microphone),
    }
).extend(cv.COMPONENT_SCHEMA)

FUNCS = "install uninstall device_open device_close get_device_info get_device_alt_param device_start device_stop device_suspend device_resume device_read device_write device_set_mute device_set_volume"


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_speaker(await cg.get_variable(config["speaker"])))
    cg.add(var.set_microphone(await cg.get_variable(config["microphone"])))
    for f in FUNCS.split():
        cg.add_build_flag(f"-Wl,--wrap=uac_host_{f}")
