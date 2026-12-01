import bpy
from bpy.props import FloatProperty, StringProperty

from .. import __package__ as base_package


def get_preferences_property_group(config):
    class URMocoPreferences(bpy.types.PropertyGroup):
        host: StringProperty(name="Robot host", default=config.get("robot.host"))
        payload: FloatProperty(name="Payload (kg)")

    return URMocoPreferences


class Preferences(bpy.types.AddonPreferences):
    bl_idname = base_package

    def draw(self, context):
        layout = self.layout
        layout.prop(context.window_manager.urmoco_preferences, "host")
