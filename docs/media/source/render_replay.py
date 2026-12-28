"""Render a matched CTRV replay using the saved 10 Hz vehicle states."""
import json
import math
import os
from pathlib import Path
import sys

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parent
DATA = json.loads((ROOT / "trace.json").read_text(encoding="utf-8"))
MODE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "preview"
W, H = 1920, 1080
START, END, FPS = DATA["start"], DATA["end"], DATA["fps"]
OLD, NEW = "#75ABFF", "#51DFB1"
WHITE, MUTED = "#EBF2FC", "#ABC1D6"
NAVY, PANEL, GRID = "#0A1322", "#101E30", "#263950"
GOLD, CORAL = "#F8C06F", "#F79782"
ROLES = [("stack", "Round 4", OLD), ("guard", "Guarded", NEW)]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples = 16
scene.cycles.max_bounces = 0
scene.cycles.use_denoising = False
scene.render.resolution_x = W
scene.render.resolution_y = H
scene.render.resolution_percentage = 100
scene.render.fps = FPS
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.render.image_settings.compression = 16
scene.render.dither_intensity = 0.0
scene.render.use_persistent_data = True
scene.render.use_lock_interface = True
scene.view_settings.view_transform = "Standard"
scene.frame_start = 1
scene.frame_end = round((END - START) * FPS)
camera = bpy.data.cameras.new("Orthographic replay")
camera.type = "ORTHO"
camera.ortho_scale = W
view = bpy.data.objects.new("Camera", camera)
scene.collection.objects.link(view)
view.location = (0, 0, 300)
scene.camera = view

if MODE != "cpu":
    cycles = bpy.context.preferences.addons["cycles"].preferences
    cycles.compute_device_type = "OPTIX"
    cycles.refresh_devices()
    for device in cycles.devices:
        device.use = device.type == "OPTIX" and "RTX 3060" in device.name
    active = [device.name for device in cycles.devices if device.use]
    if not active:
        raise RuntimeError("RTX 3060 OptiX adapter not available")
    scene.cycles.device = "GPU"
    print(f"RENDER_DEVICE={', '.join(active)} / OptiX", flush=True)
else:
    print("RENDER_DEVICE=CPU", flush=True)


def linear(value):
    return value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4


MATERIALS = {}
def material(hex_color):
    if hex_color not in MATERIALS:
        rgb = [linear(int(hex_color[i:i + 2], 16) / 255) for i in (1, 3, 5)]
        mat = bpy.data.materials.new(hex_color)
        mat.use_nodes = True
        nodes = mat.node_tree.nodes
        nodes.clear()
        emission = nodes.new("ShaderNodeEmission")
        emission.inputs["Color"].default_value = (*rgb, 1.0)
        output = nodes.new("ShaderNodeOutputMaterial")
        mat.node_tree.links.new(emission.outputs[0], output.inputs["Surface"])
        MATERIALS[hex_color] = mat
    return MATERIALS[hex_color]


def xy(x, y, z):
    return (float(x) - W / 2, H / 2 - float(y), z)


def polygon(name, points, color, depth, parent=None):
    mesh = bpy.data.meshes.new(name)
    vertices = [(x, y, depth) for x, y in points] if parent else [xy(x, y, depth) for x, y in points]
    mesh.from_pydata(vertices, [], [list(range(len(vertices)))])
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    scene.collection.objects.link(obj)
    obj.data.materials.append(material(color))
    if parent:
        obj.parent = parent
    return obj


def rectangle(name, x, y, w, h, color, depth):
    return polygon(name, [(x, y), (x + w, y), (x + w, y + h), (x, y + h)], color, depth)


def stroke(name, points, color, width, depth):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.bevel_depth = width / 2
    curve.bevel_resolution = 1
    spline = curve.splines.new("POLY")
    spline.points.add(len(points) - 1)
    spline.points.foreach_set("co", [coordinate for x, y in points for coordinate in (*xy(x, y, depth), 1)])
    obj = bpy.data.objects.new(name, curve)
    scene.collection.objects.link(obj)
    obj.data.materials.append(material(color))
    return obj


FONTS = {}
def text(name, body, x, baseline, size, color=WHITE, weight="regular", align="LEFT"):
    if weight not in FONTS:
        file = {"regular": "segoeui.ttf", "bold": "segoeuib.ttf", "mono": "consola.ttf"}[weight]
        FONTS[weight] = bpy.data.fonts.load(str(Path(os.environ["WINDIR"]) / "Fonts" / file))
    curve = bpy.data.curves.new(name, "FONT")
    curve.body = body
    curve.size = size
    curve.font = FONTS[weight]
    curve.align_x = align
    obj = bpy.data.objects.new(name, curve)
    scene.collection.objects.link(obj)
    obj.location = xy(x, baseline, 40)
    obj.data.materials.append(material(color))
    return obj


def mark(name, px, py, r, color, depth, ring=False):
    points = [(px + r * math.cos(a), py + r * math.sin(a)) for a in np.linspace(0, 2 * np.pi, 33)]
    if ring:
        return stroke(name, points, color, 2.0, depth)
    return polygon(name, points[:-1], color, depth)


def coordinate(x, y):
    obj = bpy.data.objects.new("Vehicle pose", None)
    scene.collection.objects.link(obj)
    obj.location = xy(x, y, 22)
    return obj


def car(color, scale):
    car_root = coordinate(0, 0)
    def feature(name, data, tone, z):
        polygon(name, [(x * scale, y * scale) for x, y in data], tone, z, parent=car_root)
    for cx in (-1.28, 1.29):
        for cy in (-0.93, 0.93):
            feature("Tire", [(cx-.34, cy-.17), (cx+.34, cy-.17),
                              (cx+.34, cy+.17), (cx-.34, cy+.17)], NAVY, 0.5)
    feature("Body", [(-2.05,-.83),(1.57,-.86),(2.2,-.56),(2.30,-.31),
                      (2.30,.31),(2.2,.56),(1.57,.86),(-2.05,.83),(-2.24,.55),(-2.24,-.55)], color, 1)
    feature("Cabin", [(-1.08,-.57),(.54,-.59),(1.06,-.36),(1.06,.36),
                       (.54,.59),(-1.08,.57),(-1.46,.38),(-1.46,-.38)], "#233B57", 2)
    feature("Roof", [(-.93,-.46),(.35,-.47),(.35,.47),(-.93,.46)], "#45627E", 3)
    for side in (-1, 1):
        feature("Headlamp", [(2.06,side*.52),(2.16,side*.50),
                             (2.16,side*.32),(2.06,side*.32)], WHITE, 2)
    return car_root


def transform(points):
    return (np.asarray(points) - ORIGIN) @ BASIS


runs = DATA["runs"]
cloud = np.concatenate([np.asarray(r["state"])[:, :2] for r in runs.values()])
older = np.asarray(runs["stack"]["state"])
newer = np.asarray(runs["guard"]["state"])
delta = (older[-1,:2] + newer[-1,:2] - older[0,:2] - newer[0,:2]) / 2
ANGLE = math.atan2(delta[1], delta[0])
c, s = math.cos(ANGLE), math.sin(ANGLE)
BASIS = np.array([[c, -s], [s, c]])
ORIGIN = older[np.asarray(runs["stack"]["t"]) == 0][0, :2]
course = transform(DATA["course"])
vector = np.gradient(course, axis=0)
normal = np.column_stack((-vector[:, 1], vector[:, 0])) / np.linalg.norm(vector, axis=1)[:, None]
upper = course + 2 * normal
lower = course - 2 * normal
extent = np.concatenate([upper, lower, transform(cloud)])
center = (extent.max(axis=0) + extent.min(axis=0)) / 2
area_w, area_h = 844, 354
SCALE = min(area_w / (np.ptp(extent[:, 0]) + 9), area_h / (np.ptp(extent[:, 1]) + 9))


def panel_coordinates(points, x):
    return (np.asarray(points) - center) * [SCALE, -SCALE] + [x + 446, 414]


rectangle("Background", 0, 0, W, H, NAVY, 0)
text("Label", "CTRV SIMULATION  /  MATCHED VALIDATION", 54, 39, 22, NEW, "bold")
text("Title", "GPS recovery, side by side", 52, 96, 53, WHITE, "bold")
text("Context", "Early return  •  Seed 6000  •  Persistent −0.4 m/s wheel-speed bias", 55, 131, 26, MUTED)
clock = text("Time", "", 1865, 80, 46, WHITE, "mono", "RIGHT")
status = text("GPS status", "", 1865, 128, 23, GOLD, "bold", "RIGHT")

state_objects = {}
for (key, label, color), x in zip(ROLES, (54, 974)):
    r = runs[key]
    rectangle("Path panel", x, 157, 892, 479, PANEL, 1)
    rectangle("Panel accent", x, 157, 892, 4, color, 2)
    text("Controller", label, x + 24, 204, 37, color, "bold")
    text("Summary", f"{r['duration']:.1f} s route  ·  {r['outside']:.1f} s outside tolerance in first 10 s",
         x + 25, 239, 22, MUTED)
    speed = text("Speed", "", x + 868, 202, 24, WHITE, "mono", "RIGHT")
    for gx in range(x + 28, x + 867, 42):
        stroke("Map grid", [(gx, 258), (gx, 586)], "#1B2D43", 1, 3)
    for gy in range(258, 588, 42):
        stroke("Map grid", [(x + 28, gy), (x + 864, gy)], "#1B2D43", 1, 3)
    u = panel_coordinates(upper, x)
    l = panel_coordinates(lower, x)
    for i in range(len(u) - 1):
        polygon("±2 m path band", [u[i], u[i+1], l[i+1], l[i]], "#2B4058", 4)
    stroke("Reference centerline", panel_coordinates(course, x), "#7C96B1", 1.7, 5)
    actual = panel_coordinates(transform(np.asarray(r["state"])[:, :2]), x)
    estimate = panel_coordinates(transform(r["estimate"]), x)
    stroke("True trace", actual, color, 2.8, 7)
    stroke("Estimated trace", estimate, "#927754", 1.1, 6)
    fix_x, fix_y = panel_coordinates([[0, 0]], x)[0]
    mark("Location of first GPS fix", fix_x, fix_y, 5.5, WHITE, 8, ring=True)
    text("Fix label", "FIRST FIX", fix_x - 25, fix_y - 13, 14, WHITE, "bold")
    stroke("Map scale", [(x + 27, 607), (x + 27 + 10*SCALE, 607)], MUTED, 1.7, 10)
    text("Map scale label", "10 m", x + 35 + 10*SCALE, 612, 17, MUTED)
    text("Map legend", "Colored car  True pose     •     Gold ring  Estimate", x + 864, 613, 20, MUTED, align="RIGHT")
    state_objects[key] = dict(root=car(color, SCALE), estimate=mark("Estimate", 0, 0, 6.5, GOLD, 27, ring=True),
                              actual=actual, estimated=estimate, speed=speed)

chart_objects = {}
for field, title, x in [("track", "Cross-track error", 54), ("position", "Position error", 974)]:
    rectangle("Graph panel", x, 654, 892, 355, PANEL, 1)
    text("Graph title", title + " (m)", x + 24, 696, 29, WHITE, "bold")
    text("Tolerance", "2 m tolerance", x + 865, 696, 20, MUTED, align="RIGHT")
    x0, x1, y0, y1 = x + 58, x + 859, 946, 720
    ymax = max(3.0, math.ceil(max(max(r[field]) for r in runs.values())))
    def map_point(t, error, a=x0, b=x1, floor=y0, top=y1, ceiling=ymax):
        return (a + (t - START) * (b - a) / (END - START), floor - error * (floor - top) / ceiling)

    left, _ = map_point(0, 0)
    right, _ = map_point(10, 0)
    rectangle("Scored time window", left, y1, right - left, y0 - y1, "#172C3E", 2)
    for level in range(int(ymax) + 1):
        _, y = map_point(0, level)
        stroke("Horizontal grid", [(x0, y), (x1, y)], GRID, 1, 3)
        text("Y tick", str(level), x0 - 11, y + 5, 18, MUTED, "mono", "RIGHT")
    _, limit_y = map_point(0, 2)
    for lx in np.arange(x0, x1, 15):
        stroke("Tolerance dash", [(lx, limit_y), (min(lx + 8, x1), limit_y)], MUTED, 1.3, 4)
    for tick in (-2, 0, 2, 4, 6, 8, 10):
        tx, _ = map_point(tick, 0)
        stroke("Time grid", [(tx,y1),(tx,y0)], "#AFC6DD" if tick == 0 else GRID, 1.5 if tick == 0 else 1, 4)
        text("X tick", f"{tick:+d}s" if tick else "FIX", tx, 977, 19, WHITE if tick == 0 else MUTED, "mono", "CENTER")
    dots = {}
    for key, _, color in ROLES:
        r = runs[key]
        points = [map_point(t, error) for t, error in zip(r["t"], r[field], strict=True)]
        stroke("Controller error", points, color, 2.9, 7)
        dots[key] = mark("Live chart point", 0, 0, 5.3, color, 13)
    cursor = stroke("Time cursor", [(0,y1),(0,y0)], WHITE, 1.3, 10)
    chart_objects[field] = (map_point, dots, cursor)

text("Session notes", "Both views share map scale and GPS-relative time. Shading marks the scored 10-second window.",
     55, 1050, 21, MUTED)
text("Validation source", "validation5-5e02d4a", 1864, 1050, 19, MUTED, "mono", "RIGHT")


def update(frame_scene):
    t = START + (frame_scene.frame_current - 1) / FPS
    clock.data.body = f"{t:+05.1f} s"
    status.data.body = "GPS OUTAGE" if t < 0 else "GPS FIX ACCEPTED  |  t = 0"
    status.data.materials[0] = material(GOLD if t < 0 else NEW)
    for key, _, _ in ROLES:
        r = runs[key]
        obj = state_objects[key]
        xp = np.interp(t, r["t"], obj["actual"][:, 0])
        yp = np.interp(t, r["t"], obj["actual"][:, 1])
        ref_x = np.interp(t, r["t"], obj["estimated"][:, 0])
        ref_y = np.interp(t, r["t"], obj["estimated"][:, 1])
        obj["root"].location = xy(xp, yp, 22)
        obj["root"].rotation_euler.z = np.interp(t, r["t"], np.unwrap(np.asarray(r["state"])[:, 3])) - ANGLE
        obj["estimate"].location = (ref_x, -ref_y, 0)
        vel = np.interp(t, r["t"], np.asarray(r["state"])[:, 2])
        obj["speed"].data.body = f"{vel:4.1f} m/s"
    for field, (mapper, dots, cursor) in chart_objects.items():
        cursor.location.x = mapper(t, 0)[0]
        for key, dot in dots.items():
            value = np.interp(t, runs[key]["t"], runs[key][field])
            x, y = mapper(t, value)
            dot.location = (x, -y, 0)


bpy.app.handlers.frame_change_pre.append(update)
if MODE == "preview":
    scene.frame_set(round((6.5 - START) * FPS) + 1)
    scene.render.filepath = str(ROOT / "preview.png")
    bpy.ops.render.render(write_still=True)
else:
    (ROOT / "frames").mkdir(exist_ok=True)
    scene.render.filepath = str(ROOT / "frames" / "ctrv-")
    bpy.ops.render.render(animation=True)

