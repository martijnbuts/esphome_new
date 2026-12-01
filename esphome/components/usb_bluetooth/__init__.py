"""A USB Bluetooth dongle (HCI over USB) as a usb_host client."""

from esphome import automation
import esphome.codegen as cg
from esphome.components.const import CONF_FIRMWARE, CONF_MANUFACTURER
from esphome.components.esp32 import (
    VARIANT_ESP32H4,
    VARIANT_ESP32P4,
    VARIANT_ESP32S2,
    VARIANT_ESP32S3,
    VARIANT_ESP32S31,
    add_idf_sdkconfig_option,
    only_on_variant,
)
from esphome.components.usb_host import (
    CONF_INTERFACE_DESCRIPTION,
    CONF_MAX_TRANSFER_REQUESTS,
    CONF_PID,
    CONF_PRODUCT,
    CONF_VID,
    USBClient,
    get_max_packet_size,
    register_usb_client,
    validate_usb_clients,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PLATFORM
from esphome.core import CORE
import esphome.final_validate as fv
from esphome.types import ConfigType

from . import realtek

DOMAIN = "usb_bluetooth"
CODEOWNERS = ["@martijnbuts"]
DEPENDENCIES = ["esp32"]
# watchdog: esp32_ble holds off the task watchdog while Bluedroid starts on the dongle
AUTO_LOAD = ["usb_host", "watchdog"]
MULTI_CONF = True

CONF_BLUEDROID = "bluedroid"
CONF_A2DP_SPEAKER = "a2dp_speaker"
CONF_USB_BLUETOOTH_ID = "usb_bluetooth_id"
CONF_ON_SPEAKER_VOLUME = "on_speaker_volume"
CONF_PAUSE_BLE_SCAN = "pause_ble_scan"
CONF_FIRMWARE_CONFIG = "firmware_config"

# A Realtek download fragment is an HCI command of 3 + 1 + 252 bytes, sent as one control
# transfer behind the 8 byte setup packet: more than the 256 byte transfer buffers hold.
FIRMWARE_MIN_PACKET_SIZE = 512
# The event read stays queued all the time, and is queued again from its own callback before
# that one's slot is free; the next command can be sent before the last one's slot is free.
MIN_TRANSFER_REQUESTS = 4
# With Bluedroid an ACL read is queued too, and three slots are kept free for Bluedroid's sends
# (RESERVED_SLOTS in usb_bluetooth.cpp), with room for ACL data in flight
MIN_TRANSFER_REQUESTS_BLUEDROID = 8

usb_bluetooth_ns = cg.esphome_ns.namespace("usb_bluetooth")
USBBluetooth = usb_bluetooth_ns.class_("USBBluetooth", USBClient)
BleScanPause = usb_bluetooth_ns.enum("BleScanPause", is_class=True)
BLE_SCAN_PAUSE = {
    "never": BleScanPause.BLE_SCAN_PAUSE_NEVER,
    "connecting": BleScanPause.BLE_SCAN_PAUSE_CONNECTING,
    "streaming": BleScanPause.BLE_SCAN_PAUSE_STREAMING,
}
RealtekImage = USBBluetooth.class_("RealtekImage")


def uses_a2dp(entry: ConfigType, full_config: ConfigType) -> bool:
    """Whether a usb_bluetooth entry streams to a speaker: it has a2dp_speaker, or a select chooses the speaker."""
    if not entry.get(CONF_BLUEDROID):
        return False
    return CONF_A2DP_SPEAKER in entry or any(
        conf.get(CONF_PLATFORM) == DOMAIN
        and conf.get(CONF_USB_BLUETOOTH_ID) == entry[CONF_ID]
        for conf in full_config.get("select") or []
    )


def require_a2dp(parent_id: object, what: str) -> None:
    """Raise unless the usb_bluetooth entry parent_id streams to a speaker; for its A2DP platforms."""
    full = fv.full_config.get()
    for entry in full.get(DOMAIN) or []:
        if entry[CONF_ID] == parent_id and not uses_a2dp(entry, full):
            raise cv.Invalid(
                f"{what} needs {CONF_A2DP_SPEAKER} or a speaker select on the usb_bluetooth entry '{parent_id}'"
            )


def _read_firmware(config: ConfigType) -> tuple[dict[int, bytes], int]:
    fw = config[CONF_FIRMWARE].read_bytes()
    cfg = (
        config[CONF_FIRMWARE_CONFIG].read_bytes()
        if CONF_FIRMWARE_CONFIG in config
        else None
    )
    return realtek.images(fw, cfg)


def _validate_firmware(config: ConfigType) -> ConfigType:
    if CONF_FIRMWARE_CONFIG in config and CONF_FIRMWARE not in config:
        raise cv.Invalid(f"{CONF_FIRMWARE_CONFIG} needs {CONF_FIRMWARE}")
    if CONF_FIRMWARE in config:
        try:
            _read_firmware(config)
        except realtek.NotFirmware as err:
            raise cv.Invalid(f"{CONF_FIRMWARE}: {err}") from err
    return config


# vid/pid default to 0 (any device): the client then takes the first device with a Bluetooth
# controller interface (class E0, subclass 01, protocol 01) and leaves every other device alone.
CONFIG_SCHEMA = cv.All(
    cv.COMPONENT_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(USBBluetooth),
            cv.Optional(CONF_VID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_PID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_MANUFACTURER): cv.string_strict,
            cv.Optional(CONF_PRODUCT): cv.string_strict,
            cv.Optional(CONF_INTERFACE_DESCRIPTION): cv.string_strict,
            # Realtek firmware: linux-firmware rtl_bt/<chip>_fw.bin and, where the chip has one,
            # <chip>_config.bin. Downloaded into a Realtek controller still running its ROM.
            cv.Optional(CONF_FIRMWARE): cv.file_,
            cv.Optional(CONF_FIRMWARE_CONFIG): cv.file_,
            # The dongle is the controller of ESP-IDF's Bluedroid host, so esp32_ble and everything on top
            # of it (bluetooth_proxy, ble_client, esp32_ble_tracker) runs on the dongle's radio
            cv.Optional(CONF_BLUEDROID, default=False): cv.boolean,
            # A Bluetooth speaker (A2DP sink) to stream to over Classic Bluetooth (BR/EDR), as the
            # usb_bluetooth speaker platform
            cv.Optional(CONF_A2DP_SPEAKER): cv.mac_address,
            # The volume was changed on the speaker itself; x is the level from 0 to 1
            cv.Optional(CONF_ON_SPEAKER_VOLUME): automation.validate_automation({}),
            # When the BLE scan (esp32_ble_tracker, bluetooth_proxy) gives the radio to the speaker: while
            # connecting and searching, while streaming too, or never
            cv.Optional(CONF_PAUSE_BLE_SCAN): cv.enum(BLE_SCAN_PAUSE, lower=True),
        }
    ),
    _validate_firmware,
    only_on_variant(
        supported=[
            VARIANT_ESP32H4,
            VARIANT_ESP32P4,
            VARIANT_ESP32S2,
            VARIANT_ESP32S3,
            VARIANT_ESP32S31,
        ]
    ),
)


def _final_validate(config: ConfigType) -> ConfigType:
    if CONF_FIRMWARE in config and get_max_packet_size() < FIRMWARE_MIN_PACKET_SIZE:
        raise cv.Invalid(
            f"Downloading Realtek firmware sends HCI commands of 256 bytes in one control "
            f"transfer: set usb_host max_packet_size to {FIRMWARE_MIN_PACKET_SIZE} or more"
        )
    full = fv.full_config.get()
    instances = full.get(DOMAIN) or []
    # Checked once, for the first entry: two entries that could match the same device would race for it.
    # Other usb_host clients may match the same device: this client only takes a device's Bluetooth
    # controller interface and leaves devices without one alone.
    if instances and config is instances[0]:
        validate_usb_clients(instances)
    usb_host_config = full.get("usb_host") or {}
    needed = (
        MIN_TRANSFER_REQUESTS_BLUEDROID
        if config.get(CONF_BLUEDROID)
        else MIN_TRANSFER_REQUESTS
    )
    if usb_host_config.get(CONF_MAX_TRANSFER_REQUESTS, needed) < needed:
        raise cv.Invalid(
            f"usb_bluetooth needs usb_host {CONF_MAX_TRANSFER_REQUESTS} of {needed} or more"
        )
    return config


def _final_validate_bluedroid(config: ConfigType) -> ConfigType:
    if CONF_A2DP_SPEAKER in config and not config[CONF_BLUEDROID]:
        raise cv.Invalid(f"{CONF_A2DP_SPEAKER} needs {CONF_BLUEDROID}: true")
    full = fv.full_config.get()
    for key in (CONF_ON_SPEAKER_VOLUME, CONF_PAUSE_BLE_SCAN):
        if key in config and not uses_a2dp(config, full):
            raise cv.Invalid(f"{key} needs {CONF_A2DP_SPEAKER} or a speaker select")
    if not config[CONF_BLUEDROID]:
        return config
    if "esp32_ble" not in full:
        raise cv.Invalid(
            f"{CONF_BLUEDROID} is for esp32_ble, which this configuration does not have"
        )
    if "esp32_hosted" in full:
        raise cv.Invalid(
            f"{CONF_BLUEDROID}: esp32_ble already uses the co-processor of esp32_hosted as its controller"
        )
    if sum(1 for c in full.get(DOMAIN) or [] if c[CONF_BLUEDROID]) > 1:
        raise cv.Invalid(f"Only one usb_bluetooth entry can have {CONF_BLUEDROID}")
    return config


FINAL_VALIDATE_SCHEMA = cv.All(_final_validate, _final_validate_bluedroid)


async def to_code(config: ConfigType) -> None:
    var = await register_usb_client(config)
    if config[CONF_BLUEDROID]:
        cg.add_define("USE_USB_BLUETOOTH_BLUEDROID")
        # esp_bluedroid_enable() holds the main loop until the dongle answers its commands, so the USB
        # library cannot be serviced from the main loop
        cg.add_define("USE_USB_HOST_LIB_TASK")
        cg.add(var.set_bluedroid())
        if uses_a2dp(config, CORE.config):
            cg.add_define("USE_USB_BLUETOOTH_A2DP")
            add_idf_sdkconfig_option("CONFIG_BT_A2DP_ENABLE", True)
            if (speaker := config.get(CONF_A2DP_SPEAKER)) is not None:
                cg.add(var.set_a2dp_speaker(speaker.as_hex))
            else:
                cg.add(var.enable_a2dp())
            pause = config.get(CONF_PAUSE_BLE_SCAN, "connecting")
            if "esp32_ble_tracker" in CORE.config and pause != "never":
                cg.add_define("USE_USB_BLUETOOTH_PAUSE_BLE_SCAN")
                cg.add(var.set_ble_scan_pause(BLE_SCAN_PAUSE[pause]))
            for conf in config.get(CONF_ON_SPEAKER_VOLUME, []):
                await automation.build_callback_automation(
                    var, "add_on_speaker_volume_callback", [(cg.float_, "x")], conf
                )
    if CONF_FIRMWARE in config:
        images, lmp_subver = _read_firmware(config)
        cg.add(
            var.set_realtek_firmware_storage(
                cg.static_storage(config[CONF_ID], RealtekImage, len(images))
            )
        )
        for rom, data in sorted(images.items()):
            # Identical firmware in several entries is stored once
            arr = cg.shared_progmem_array(
                f"{config[CONF_ID].id}_rtl_rom{rom}", cg.uint8, list(data)
            )
            cg.add(var.add_realtek_firmware(lmp_subver, rom, arr, len(data)))
