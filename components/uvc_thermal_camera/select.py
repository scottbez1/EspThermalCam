import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG
from esphome.types import ConfigType

from . import CONF_UVC_THERMAL_CAMERA_ID, PALETTES, UvcThermalCamera, ns

DEPENDENCIES = ["uvc_thermal_camera"]

PaletteSelect = ns.class_("PaletteSelect", select.Select, cg.Component)

CONFIG_SCHEMA = (
    select.select_schema(
        PaletteSelect, icon="mdi:palette", entity_category=ENTITY_CATEGORY_CONFIG
    )
    .extend({cv.GenerateID(CONF_UVC_THERMAL_CAMERA_ID): cv.use_id(UvcThermalCamera)})
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config: ConfigType) -> None:
    var = await select.new_select(config, options=PALETTES, fixed_options=True)
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_UVC_THERMAL_CAMERA_ID])
