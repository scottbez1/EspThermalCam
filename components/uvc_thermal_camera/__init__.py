"""USB thermal cameras of the Topdon TC001 / InfiRay P2 Pro family on the ESP32-P4."""

from esphome import automation
import esphome.codegen as cg
from esphome.components import esp32, network
from esphome.components.const import CONF_JPEG_QUALITY
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_ROTATION,
    CONF_THRESHOLD,
    CONF_UPDATE_INTERVAL,
    Framework,
)
from esphome.core import CORE
from esphome.core.entity_helpers import setup_entity
from esphome.types import ConfigType

CODEOWNERS = ["@scottbez1"]
DOMAIN = "uvc_thermal_camera"
DEPENDENCIES = ["esp32", "psram"]
# usb_host installs the USB host library and services it
AUTO_LOAD = ["camera", "usb_host"]

CONF_UVC_THERMAL_CAMERA_ID = "uvc_thermal_camera_id"
CONF_VID = "vid"
CONF_PID = "pid"
CONF_SCALE = "scale"
CONF_MIRROR = "mirror"
CONF_PALETTE = "palette"
CONF_IMAGE_SOURCE = "image_source"
CONF_TEMPERATURE_RANGE = "temperature_range"
CONF_OVERLAY = "overlay"
CONF_CROSSHAIR = "crosshair"
CONF_MARKERS = "markers"
CONF_LABELS = "labels"
CONF_TEMPERATURE_UNIT = "temperature_unit"
CONF_MAX_FRAMERATE = "max_framerate"
CONF_IDLE_FRAMERATE = "idle_framerate"
CONF_ON_FRAME = "on_frame"

SENSOR_WIDTH = 256
SENSOR_HEIGHT = 192

ns = cg.esphome_ns.namespace("uvc_thermal_camera")
UvcThermalCamera = ns.class_("UvcThermalCamera", cg.Component, cg.EntityBase)

ImageSource = ns.enum("ImageSource")
IMAGE_SOURCES = {
    "preview": ImageSource.IMAGE_SOURCE_PREVIEW,
    "radiometric": ImageSource.IMAGE_SOURCE_RADIOMETRIC,
}

# Order must match the Palette enum in palettes.h
PALETTES = [
    "ironbow",
    "inferno",
    "magma",
    "plasma",
    "viridis",
    "jet",
    "hot",
    "rainbow",
    "white_hot",
    "black_hot",
]
Palette = ns.enum("Palette")
PALETTE_ENUM = {name: getattr(Palette, f"PALETTE_ID_{name.upper()}") for name in PALETTES}


def view_size(config: ConfigType) -> tuple[int, int]:
    """Size of the finished picture in pixels."""
    scale16 = round(config[CONF_SCALE] * 16)
    size = SENSOR_WIDTH * scale16 // 16, SENSOR_HEIGHT * scale16 // 16
    return size[::-1] if config[CONF_ROTATION] in (90, 270) else size


def _validate_scale(value: object) -> float:
    value = cv.float_range(min=1.0, max=4.0)(value)
    if (value * 16) % 2 != 0:
        raise cv.Invalid("scale must be a multiple of 0.125")
    return value


def _validate_view(config: ConfigType) -> ConfigType:
    # The JPEG encoder works in blocks of 16x8 pixels
    if view_size(config)[0] % 16 != 0:
        raise cv.Invalid(
            f"With a rotation of {config[CONF_ROTATION]} degrees scale must be a multiple of 0.25",
            path=[CONF_SCALE],
        )
    return config


def _validate_range(config: ConfigType) -> ConfigType:
    if config[CONF_MAX_VALUE] - config[CONF_MIN_VALUE] < 1:
        raise cv.Invalid(
            f"{CONF_MAX_VALUE} must be at least 1 °C above {CONF_MIN_VALUE}"
        )
    return config


def _validate_source(config: ConfigType) -> ConfigType:
    if CONF_TEMPERATURE_RANGE in config and config[CONF_IMAGE_SOURCE] != "radiometric":
        raise cv.Invalid(
            f"{CONF_TEMPERATURE_RANGE} needs '{CONF_IMAGE_SOURCE}: radiometric'; "
            "the camera scales its preview picture by itself",
            path=[CONF_TEMPERATURE_RANGE],
        )
    return config


def _request_high_performance_networking(config: ConfigType) -> ConfigType:
    network.require_high_performance_networking()
    return config


OVERLAY_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_CROSSHAIR, default=True): cv.boolean,
        cv.Optional(CONF_MARKERS, default=True): cv.boolean,
        cv.Optional(CONF_LABELS, default=True): cv.boolean,
        cv.Optional(CONF_TEMPERATURE_UNIT, default="C"): cv.one_of("C", "F", upper=True),
        # Kelvin: how far the extremes have to be from the average to be marked
        cv.Optional(CONF_THRESHOLD, default=2.0): cv.float_range(min=0),
    }
)

CONFIG_SCHEMA = cv.All(
    cv.ENTITY_BASE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(UvcThermalCamera),
            cv.Optional(CONF_VID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_PID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_SCALE, default=1.875): _validate_scale,
            cv.Optional(CONF_ROTATION, default=0): cv.one_of(0, 90, 180, 270, int=True),
            cv.Optional(CONF_MIRROR, default=False): cv.boolean,
            cv.Optional(CONF_PALETTE, default="ironbow"): cv.one_of(
                *PALETTES, lower=True, space="_"
            ),
            cv.Optional(CONF_IMAGE_SOURCE, default="preview"): cv.one_of(
                *IMAGE_SOURCES, lower=True
            ),
            cv.Optional(CONF_TEMPERATURE_RANGE): cv.All(
                cv.Schema(
                    {
                        cv.Required(CONF_MIN_VALUE): cv.temperature,
                        cv.Required(CONF_MAX_VALUE): cv.temperature,
                    }
                ),
                _validate_range,
            ),
            cv.Optional(CONF_OVERLAY, default={}): OVERLAY_SCHEMA,
            cv.Optional(CONF_JPEG_QUALITY, default=80): cv.int_range(min=10, max=100),
            cv.Optional(CONF_MAX_FRAMERATE, default=25): cv.int_range(min=1, max=25),
            cv.Optional(CONF_IDLE_FRAMERATE, default="0.1 fps"): cv.All(
                cv.framerate, cv.Range(min=0, max=1)
            ),
            cv.Optional(
                CONF_UPDATE_INTERVAL, default="1s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_ON_FRAME): automation.validate_automation({}),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_view,
    _validate_source,
    _request_high_performance_networking,
    cv.only_with_framework(Framework.ESP_IDF),
    esp32.only_on_variant(supported=[esp32.VARIANT_ESP32P4]),
)

_CALLBACK_AUTOMATIONS = (
    automation.CallbackAutomation(CONF_ON_FRAME, "add_on_frame_callback"),
)


async def to_code(config: ConfigType) -> None:
    cg.add_define("USE_CAMERA")
    var = cg.new_Pvariable(config[CONF_ID])
    await setup_entity(var, config, "camera")
    await cg.register_component(var, config)

    width, height = view_size(config)
    CORE.data.setdefault(DOMAIN, {})[str(config[CONF_ID])] = (width, height)
    cg.add(var.set_usb_ids(config[CONF_VID], config[CONF_PID]))
    cg.add(
        var.set_view(
            width,
            height,
            round(config[CONF_SCALE] * 16),
            config[CONF_ROTATION],
            config[CONF_MIRROR],
        )
    )
    cg.add(var.set_palette(PALETTE_ENUM[config[CONF_PALETTE]]))
    cg.add(var.set_image_source(IMAGE_SOURCES[config[CONF_IMAGE_SOURCE]]))
    if (temperatures := config.get(CONF_TEMPERATURE_RANGE)) is not None:
        cg.add(
            var.set_temperature_range(
                temperatures[CONF_MIN_VALUE], temperatures[CONF_MAX_VALUE]
            )
        )
    overlay = config[CONF_OVERLAY]
    cg.add(
        var.set_overlay(
            overlay[CONF_CROSSHAIR],
            overlay[CONF_MARKERS],
            overlay[CONF_LABELS],
            overlay[CONF_TEMPERATURE_UNIT] == "F",
            overlay[CONF_THRESHOLD],
        )
    )
    cg.add(var.set_jpeg_quality(config[CONF_JPEG_QUALITY]))
    cg.add(var.set_max_framerate(config[CONF_MAX_FRAMERATE]))
    idle_framerate = config[CONF_IDLE_FRAMERATE]
    cg.add(var.set_idle_interval(int(1000 / idle_framerate) if idle_framerate else 0))
    cg.add(var.set_update_interval(config[CONF_UPDATE_INTERVAL]))
    await automation.build_callback_automations(var, config, _CALLBACK_AUTOMATIONS)

    esp32.add_idf_component(name="espressif/usb_host_uvc", ref="2.6.1")
    # A camera's configuration descriptor can exceed usb_host's 1024 bytes
    esp32.add_idf_sdkconfig_option("CONFIG_USB_HOST_CONTROL_TRANSFER_MAX_SIZE", 4096)
