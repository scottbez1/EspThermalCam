import esphome.codegen as cg
from esphome.components.image import Image_, add_metadata
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.core import CORE
from esphome.types import ConfigType

from . import CONF_UVC_THERMAL_CAMERA_ID, DOMAIN, UvcThermalCamera, ns

DEPENDENCIES = ["uvc_thermal_camera"]

ThermalImage = ns.class_("ThermalImage", Image_)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_ID): cv.declare_id(ThermalImage),
        cv.GenerateID(CONF_UVC_THERMAL_CAMERA_ID): cv.use_id(UvcThermalCamera),
    }
)


async def to_code(config: ConfigType) -> None:
    hub_id = config[CONF_UVC_THERMAL_CAMERA_ID]
    hub = await cg.get_variable(hub_id)
    width, height = CORE.data[DOMAIN][str(hub_id)]
    add_metadata(config[CONF_ID], width, height, "RGB565", "opaque")
    var = cg.new_Pvariable(config[CONF_ID], width, height)
    cg.add(hub.add_frame_listener(var))
