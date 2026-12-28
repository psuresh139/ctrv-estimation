from pathlib import Path
import json
import bpy
import numpy as np

root=Path(__file__).resolve().parent
data=json.loads((root/"replay-data.json").read_text())
assert not bpy.data.libraries
assert not [img for img in bpy.data.images if img.source=="FILE" and not img.packed_file]
for label,key in (("Round 4","stack"),("Guarded","guard")):
    scene=bpy.data.scenes[label]
    bpy.context.window.scene=scene
    assert scene.render.fps==24 and scene.frame_start==1 and scene.frame_end==336
    assert scene.camera and scene.camera.data.lens==29
    assert scene.timeline_markers["First accepted GPS fix"].frame==61
    vehicle=next(obj for obj in scene.objects if obj.name.startswith("True position and heading"))
    for frame,t in ((37,-1.0),(61,0.0),(217,6.5)):
        scene.frame_set(frame)
        with bpy.context.temp_override(scene=scene, view_layer=scene.view_layers[0]):
            graph=bpy.context.evaluated_depsgraph_get()
            graph.update()
            xyz=vehicle.evaluated_get(graph).matrix_world.translation.copy()
            loc=scene.camera.evaluated_get(graph).matrix_world.translation.copy()
        row=data["runs"][key]
        expected=[np.interp(t,row["t"],np.asarray(row["state"])[:,i]) for i in (0,1)]
        np.testing.assert_allclose((xyz.x,xyz.y),expected,atol=1e-4,rtol=0)
        assert abs(np.linalg.norm([loc.x-xyz.x,loc.y-xyz.y])-7.6)<1e-4
        assert abs(loc.z-3.84)<1e-4
    print(f"{label}: matched lens, offsets, fix marker, timeline and recorded poses verified.")
print("Editable project has no linked library or missing image dependencies.")

