import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.types import ConfigType

from . import CONF_UVC_THERMAL_CAMERA_ID, UvcThermalCamera, ns

DEPENDENCIES = ["uvc_thermal_camera"]

CameraSwitch = ns.class_("CameraSwitch", switch.Switch, cg.Component)

CONFIG_SCHEMA = (
    switch.switch_schema(
        CameraSwitch, icon="mdi:cctv", default_restore_mode="RESTORE_DEFAULT_ON"
    )
    .extend({cv.GenerateID(CONF_UVC_THERMAL_CAMERA_ID): cv.use_id(UvcThermalCamera)})
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config: ConfigType) -> None:
    var = await switch.new_switch(config)
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_UVC_THERMAL_CAMERA_ID])
