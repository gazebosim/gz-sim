"""Run with blender -b --factory-startup --python-exit-code 1 -P examples/scripts/blender/check_sdf_export.py."""

import os
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as ET

import bpy


export = runpy.run_path(str(Path(__file__).with_name("sdf_exporter.py")))["export_sdf"]
light = bpy.data.objects["Light"]
light.location = (1, 2, 3)
bpy.context.view_layer.update()
tree = bpy.data.objects["Cube"].active_material.node_tree
color = tree.nodes["Principled BSDF"].inputs["Base Color"]
rgb = tree.nodes.new("ShaderNodeRGB")
tree.links.new(rgb.outputs["Color"], color)

with tempfile.TemporaryDirectory() as directory:
    out = Path(directory)
    meshes = out / "meshes"
    meshes.mkdir()
    export(directory)
    sdf = ET.parse(out / "model.sdf")
    assert sdf.find(".//albedo_map") is None
    pose = sdf.findtext(".//light/pose")
    assert list(map(float, pose.split()[:3])) == [1, 2, 3]

    image = bpy.data.images.new("checker.png", width=16, height=16)
    image.filepath_raw = str(out / "checker.png")
    image.file_format = "PNG"
    image.save()
    image.name = "alias"
    texture = tree.nodes.new("ShaderNodeTexImage")
    texture.image = image
    tree.links.new(texture.outputs["Color"], color)
    image.save_render(str(meshes / "LightmapBaked.png"))

    original = Path.cwd()
    try:
        for cwd in (out, meshes):
            os.chdir(cwd)
            export(directory)
            sdf = ET.parse(out / "model.sdf")
            assert (out / sdf.findtext(".//albedo_map")).is_file()
            assert sdf.findtext(".//light_map") == "meshes/LightmapBaked.png"
            assert sdf.findtext(".//visual/cast_shadows") == "0"
    finally:
        os.chdir(original)
