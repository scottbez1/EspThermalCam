"""USB thermal cameras of the Topdon TC001 / InfiRay P2 Pro family on the ESP32-P4."""

from esphome import automation
import esphome.codegen as cg
from esphome.components import esp32, network, number, select, switch
from esphome.components.const import CONF_JPEG_QUALITY
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_MODE,
    CONF_NAME,
    CONF_RESTORE_MODE,
    CONF_RESTORE_STATE,
    CONF_ROTATION,
    CONF_THRESHOLD,
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_CONFIG,
    UNIT_CELSIUS,
    Framework,
)
from esphome.core import CORE
from esphome.core.entity_helpers import setup_entity
from esphome.types import ConfigType

CODEOWNERS = ["@scottbez1"]
DOMAIN = "uvc_thermal_camera"
DEPENDENCIES = ["esp32", "psram"]
# usb_host installs the USB host library and services it
AUTO_LOAD = ["camera", "number", "select", "switch", "usb_host"]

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
CONF_HISTOGRAM = "histogram"
CONF_TEMPERATURE_UNIT = "temperature_unit"
CONF_MAX_FRAMERATE = "max_framerate"
CONF_IDLE_FRAMERATE = "idle_framerate"
CONF_ON_FRAME = "on_frame"
CONF_CONTROLS = "controls"
CONF_STREAMING = "streaming"
CONF_FIXED_RANGE = "fixed_range"
CONF_RANGE_MIN = "range_min"
CONF_RANGE_MAX = "range_max"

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


Toggle = ns.enum("Toggle")
Choice = ns.enum("Choice")
SettingSwitch = ns.class_("SettingSwitch", switch.Switch, cg.Component)
SettingSelect = ns.class_("SettingSelect", select.Select, cg.Component)
RangeNumber = ns.class_("RangeNumber", number.Number, cg.Component)

TOGGLES = {
    CONF_STREAMING: Toggle.TOGGLE_STREAMING,
    CONF_CROSSHAIR: Toggle.TOGGLE_CROSSHAIR,
    CONF_MARKERS: Toggle.TOGGLE_MARKERS,
    CONF_LABELS: Toggle.TOGGLE_LABELS,
    CONF_FIXED_RANGE: Toggle.TOGGLE_FIXED_RANGE,
}
# The options are in the order of the C++ enums
CHOICES = {
    CONF_PALETTE: (Choice.CHOICE_PALETTE, PALETTES),
    CONF_IMAGE_SOURCE: (Choice.CHOICE_IMAGE_SOURCE, ["Built-in", "Color-mapped"]),
    CONF_TEMPERATURE_UNIT: (Choice.CHOICE_TEMPERATURE_UNIT, ["°C", "°F"]),
}
CONTROL_NAMES = {
    CONF_STREAMING: "Camera Streaming",
    CONF_CROSSHAIR: "Crosshair",
    CONF_MARKERS: "Hot and Cold Markers",
    CONF_LABELS: "Temperature Labels",
    CONF_FIXED_RANGE: "Fixed Color Range",
    CONF_PALETTE: "Palette",
    CONF_IMAGE_SOURCE: "Picture Mode",
    CONF_TEMPERATURE_UNIT: "Overlay Unit",
    CONF_RANGE_MIN: "Color Range Min",
    CONF_RANGE_MAX: "Color Range Max",
}

# Degrees Celsius
RANGE_LIMITS = (-50, 600)
DEFAULT_RANGE = {CONF_MIN_VALUE: 15.0, CONF_MAX_VALUE: 40.0}


def view_size(config: ConfigType) -> tuple[int, int]:
    """Size of the camera's picture in pixels, without the histogram."""
    scale16 = round(config[CONF_SCALE] * 16)
    size = SENSOR_WIDTH * scale16 // 16, SENSOR_HEIGHT * scale16 // 16
    return size[::-1] if config[CONF_ROTATION] in (90, 270) else size


def histogram_height(config: ConfigType) -> int:
    """Rows added below the picture: about a seventh of it, in whole JPEG blocks of 8."""
    return -(-view_size(config)[1] // 56) * 8 if config[CONF_HISTOGRAM] else 0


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
    if (
        CONF_TEMPERATURE_RANGE in config
        and config[CONF_IMAGE_SOURCE] != "radiometric"
        and CONF_IMAGE_SOURCE not in config[CONF_CONTROLS]
    ):
        raise cv.Invalid(
            f"{CONF_TEMPERATURE_RANGE} needs '{CONF_IMAGE_SOURCE}: radiometric'; "
            "the camera scales its preview picture by itself",
            path=[CONF_TEMPERATURE_RANGE],
        )
    return config


def _initially_on(config: ConfigType, key: str) -> bool:
    """The state the rest of the configuration asks for, before it is validated."""
    if key == CONF_FIXED_RANGE:
        return CONF_TEMPERATURE_RANGE in config
    overlay = config.get(CONF_OVERLAY)
    if key == CONF_STREAMING or not isinstance(overlay, dict):
        return True
    try:
        return cv.boolean(overlay.get(key, True))
    except cv.Invalid:
        return True  # The overlay schema reports it


def _create_controls(config: ConfigType) -> ConfigType:
    """Fill in all controls that are not turned off, so that they exist without being listed."""
    if not isinstance(config, dict):
        return config
    controls = config.get(CONF_CONTROLS)
    if controls is None or controls is True:
        controls = {}
    elif controls is False:
        controls = dict.fromkeys(CONTROL_NAMES, False)
    elif not isinstance(controls, dict):
        raise cv.Invalid(
            "Expected a list of controls, or false for none", path=[CONF_CONTROLS]
        )
    # Unknown keys stay in for the schema to report
    result = {key: value for key, value in controls.items() if key not in CONTROL_NAMES}
    for key, name in CONTROL_NAMES.items():
        value = controls.get(key)
        if value is False:
            continue
        if value is None or value is True:
            value = {}
        if isinstance(value, dict):
            value = {CONF_NAME: name, **value}
            if key in TOGGLES and not value.keys() & {
                CONF_RESTORE_MODE,
                CONF_RESTORE_STATE,
            }:
                state = "ON" if _initially_on(config, key) else "OFF"
                value[CONF_RESTORE_MODE] = f"RESTORE_DEFAULT_{state}"
        result[key] = value
    return {**config, CONF_CONTROLS: result}


def _switch_schema(icon: str, **kwargs: str) -> cv.Schema:
    return switch.switch_schema(
        SettingSwitch, icon=icon, block_inverted=True, **kwargs
    ).extend(cv.COMPONENT_SCHEMA)


def _select_schema(icon: str) -> cv.Schema:
    return select.select_schema(
        SettingSelect, icon=icon, entity_category=ENTITY_CATEGORY_CONFIG
    ).extend(cv.COMPONENT_SCHEMA)


def _range_schema(icon: str) -> cv.Schema:
    return (
        number.number_schema(
            RangeNumber,
            icon=icon,
            entity_category=ENTITY_CATEGORY_CONFIG,
            device_class=DEVICE_CLASS_TEMPERATURE,
            unit_of_measurement=UNIT_CELSIUS,
        )
        .extend(
            {cv.Optional(CONF_MODE, default="BOX"): cv.enum(number.NUMBER_MODES, upper=True)}
        )
        .extend(cv.COMPONENT_SCHEMA)
    )


CONTROLS_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_STREAMING): _switch_schema("mdi:cctv"),
        cv.Optional(CONF_CROSSHAIR): _switch_schema(
            "mdi:crosshairs", entity_category=ENTITY_CATEGORY_CONFIG
        ),
        cv.Optional(CONF_MARKERS): _switch_schema(
            "mdi:map-marker-multiple", entity_category=ENTITY_CATEGORY_CONFIG
        ),
        cv.Optional(CONF_LABELS): _switch_schema(
            "mdi:label", entity_category=ENTITY_CATEGORY_CONFIG
        ),
        cv.Optional(CONF_FIXED_RANGE): _switch_schema(
            "mdi:lock", entity_category=ENTITY_CATEGORY_CONFIG
        ),
        cv.Optional(CONF_PALETTE): _select_schema("mdi:palette"),
        cv.Optional(CONF_IMAGE_SOURCE): _select_schema("mdi:image-filter-black-white"),
        cv.Optional(CONF_TEMPERATURE_UNIT): _select_schema("mdi:temperature-celsius"),
        cv.Optional(CONF_RANGE_MIN): _range_schema("mdi:thermometer-low"),
        cv.Optional(CONF_RANGE_MAX): _range_schema("mdi:thermometer-high"),
    }
)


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
    _create_controls,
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
                        cv.Required(CONF_MIN_VALUE): cv.All(
                            cv.temperature, cv.Range(*RANGE_LIMITS)
                        ),
                        cv.Required(CONF_MAX_VALUE): cv.All(
                            cv.temperature, cv.Range(*RANGE_LIMITS)
                        ),
                    }
                ),
                _validate_range,
            ),
            cv.Optional(CONF_OVERLAY, default={}): OVERLAY_SCHEMA,
            cv.Optional(CONF_HISTOGRAM, default=False): cv.boolean,
            cv.Optional(CONF_JPEG_QUALITY, default=80): cv.int_range(min=10, max=100),
            cv.Optional(CONF_MAX_FRAMERATE, default=25): cv.int_range(min=1, max=25),
            cv.Optional(CONF_IDLE_FRAMERATE, default="0.1 fps"): cv.All(
                cv.framerate, cv.Range(min=0, max=1)
            ),
            cv.Optional(
                CONF_UPDATE_INTERVAL, default="1s"
            ): cv.positive_time_period_milliseconds,
            cv.Required(CONF_CONTROLS): CONTROLS_SCHEMA,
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


async def _controls_to_code(hub: cg.MockObj, controls: ConfigType) -> None:
    async def add(var: cg.MockObj, config: ConfigType) -> cg.MockObj:
        await cg.register_component(var, config)
        await cg.register_parented(var, hub)
        return var

    for key, toggle in TOGGLES.items():
        if (config := controls.get(key)) is not None:
            await add(await switch.new_switch(config, toggle), config)
    for key, (choice, options) in CHOICES.items():
        if (config := controls.get(key)) is not None:
            var = await select.new_select(
                config, choice, options=options, fixed_options=True
            )
            await add(var, config)

    # The limits leave room for the other end of the range
    low, high = RANGE_LIMITS
    ends = []
    for key, upper, limits in (
        (CONF_RANGE_MIN, False, (low, high - 1)),
        (CONF_RANGE_MAX, True, (low + 1, high)),
    ):
        if (config := controls.get(key)) is not None:
            var = await number.new_number(
                config, upper, min_value=limits[0], max_value=limits[1], step=0.5
            )
            ends.append(await add(var, config))
    if len(ends) == 2:
        cg.add(ends[0].set_other(ends[1]))
        cg.add(ends[1].set_other(ends[0]))


async def to_code(config: ConfigType) -> None:
    cg.add_define("USE_CAMERA")
    var = cg.new_Pvariable(config[CONF_ID])
    await setup_entity(var, config, "camera")
    await cg.register_component(var, config)

    width, height = view_size(config)
    CORE.data.setdefault(DOMAIN, {})[str(config[CONF_ID])] = (
        width,
        height + histogram_height(config),
    )
    cg.add(var.set_histogram_height(histogram_height(config)))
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
    temperatures = config.get(CONF_TEMPERATURE_RANGE, DEFAULT_RANGE)
    cg.add(
        var.set_temperature_range(
            temperatures[CONF_MIN_VALUE],
            temperatures[CONF_MAX_VALUE],
            CONF_TEMPERATURE_RANGE in config,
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
    await _controls_to_code(var, config[CONF_CONTROLS])

    esp32.add_idf_component(name="espressif/usb_host_uvc", ref="2.6.1")
    # A camera's configuration descriptor can exceed usb_host's 1024 bytes
    esp32.add_idf_sdkconfig_option("CONFIG_USB_HOST_CONTROL_TRANSFER_MAX_SIZE", 4096)
