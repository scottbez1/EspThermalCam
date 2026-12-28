import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_HEIGHT,
    CONF_TYPE,
    CONF_WIDTH,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
)
from esphome.types import ConfigType

from . import (
    CONF_UVC_THERMAL_CAMERA_ID,
    SENSOR_HEIGHT,
    SENSOR_WIDTH,
    UvcThermalCamera,
    ns,
)

DEPENDENCIES = ["uvc_thermal_camera"]

CONF_X = "x"
CONF_Y = "y"
CONF_STATISTIC = "statistic"
TYPE_REGION = "region"
TYPE_FRAMERATE = "framerate"

Measurement = ns.enum("Measurement")
WHOLE_FRAME = {
    "center": Measurement.MEASUREMENT_CENTER,
    "min": Measurement.MEASUREMENT_MIN,
    "max": Measurement.MEASUREMENT_MAX,
    "average": Measurement.MEASUREMENT_AVERAGE,
    "p50": Measurement.MEASUREMENT_P50,
    "p90": Measurement.MEASUREMENT_P90,
}
REGION_STATISTICS = {
    "min": Measurement.MEASUREMENT_REGION_MIN,
    "max": Measurement.MEASUREMENT_REGION_MAX,
    "average": Measurement.MEASUREMENT_REGION_AVERAGE,
}

_HUB_SCHEMA = cv.Schema(
    {cv.GenerateID(CONF_UVC_THERMAL_CAMERA_ID): cv.use_id(UvcThermalCamera)}
)
_TEMPERATURE_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_CELSIUS,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_TEMPERATURE,
    state_class=STATE_CLASS_MEASUREMENT,
).extend(_HUB_SCHEMA)


def _validate_region(config: ConfigType) -> ConfigType:
    for start, size, limit in (
        (CONF_X, CONF_WIDTH, SENSOR_WIDTH),
        (CONF_Y, CONF_HEIGHT, SENSOR_HEIGHT),
    ):
        if config[start] + config[size] > limit:
            raise cv.Invalid(
                f"The region reaches past the {SENSOR_WIDTH}x{SENSOR_HEIGHT} pixels of the sensor",
                path=[size],
            )
    return config


CONFIG_SCHEMA = cv.typed_schema(
    {
        **{name: _TEMPERATURE_SCHEMA for name in WHOLE_FRAME},
        # In sensor pixels, before scale, rotation and mirror
        TYPE_REGION: cv.All(
            _TEMPERATURE_SCHEMA.extend(
                {
                    cv.Required(CONF_X): cv.int_range(min=0, max=SENSOR_WIDTH - 1),
                    cv.Required(CONF_Y): cv.int_range(min=0, max=SENSOR_HEIGHT - 1),
                    cv.Optional(CONF_WIDTH, default=1): cv.int_range(
                        min=1, max=SENSOR_WIDTH
                    ),
                    cv.Optional(CONF_HEIGHT, default=1): cv.int_range(
                        min=1, max=SENSOR_HEIGHT
                    ),
                    cv.Optional(CONF_STATISTIC, default="average"): cv.enum(
                        REGION_STATISTICS, lower=True
                    ),
                }
            ),
            _validate_region,
        ),
        TYPE_FRAMERATE: sensor.sensor_schema(
            unit_of_measurement="fps",
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ).extend(_HUB_SCHEMA),
    },
    lower=True,
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_UVC_THERMAL_CAMERA_ID])
    var = await sensor.new_sensor(config)
    kind = config[CONF_TYPE]
    if kind == TYPE_FRAMERATE:
        cg.add(hub.set_framerate_sensor(var))
    elif kind == TYPE_REGION:
        cg.add(
            hub.add_measurement(
                var,
                config[CONF_STATISTIC],
                config[CONF_X],
                config[CONF_Y],
                config[CONF_WIDTH],
                config[CONF_HEIGHT],
            )
        )
    else:
        cg.add(hub.add_measurement(var, WHOLE_FRAME[kind], 0, 0, 0, 0))
