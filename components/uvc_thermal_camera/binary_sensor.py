import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_CONNECTIVITY, ENTITY_CATEGORY_DIAGNOSTIC
from esphome.types import ConfigType

from . import CONF_UVC_THERMAL_CAMERA_ID, UvcThermalCamera

DEPENDENCIES = ["uvc_thermal_camera"]

CONFIG_SCHEMA = binary_sensor.binary_sensor_schema(
    device_class=DEVICE_CLASS_CONNECTIVITY,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
).extend({cv.GenerateID(CONF_UVC_THERMAL_CAMERA_ID): cv.use_id(UvcThermalCamera)})


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_UVC_THERMAL_CAMERA_ID])
    var = await binary_sensor.new_binary_sensor(config)
    cg.add(hub.set_connected_sensor(var))
