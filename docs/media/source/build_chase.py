"""Build an editable matched-camera replay from archived CTRV states."""
from pathlib import Path
import json
import math
import sys

import bpy
from mathutils import Vector
import numpy as np

ROOT = Path(__file__).resolve().parent
DATA = json.loads((ROOT / "replay-data.json").read_text())
MODE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "preview"
START, END, FPS = (DATA[k] for k in ("start", "end", "fps"))
COUNT = round((END - START) * FPS)
COURSE = np.asarray(DATA["course"])
ARC = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(COURSE, axis=0), axis=1))]
W, H = 888, 574
BODY_NAMES = {"stack": "Round 4", "guard": "Guarded"}

bpy.ops.wm.read_factory_settings(use_empty=True)
stack = bpy.context.scene
stack.name = "Round 4"
guard = bpy.data.scenes.new("Guarded")
track = bpy.data.collections.new("Shared proving ground")
for scene in (stack, guard):
    scene.collection.children.link(track)

cycles = bpy.context.preferences.addons["cycles"].preferences
cycles.compute_device_type = "OPTIX"
cycles.refresh_devices()
for device in cycles.devices:
    device.use = device.type == "OPTIX" and "RTX 3060" in device.name
active = [device.name for device in cycles.devices if device.use]
if not active:
    raise RuntimeError("RTX 3060 OptiX adapter not found")
print(f"RENDER_DEVICE={', '.join(active)} / OptiX", flush=True)


def material(name, color, roughness=0.5, metal=0.0, emission=0.0,
             noise=None, coat=0.0):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*color, 1)
    m.use_nodes = True
    tree = m.node_tree
    node = tree.nodes.get("Principled BSDF")
    node.inputs["Base Color"].default_value = (*color, 1)
    node.inputs["Roughness"].default_value = roughness
    node.inputs["Metallic"].default_value = metal
    node.inputs["Coat Weight"].default_value = coat
    node.inputs["Emission Color"].default_value = (*color, 1)
    node.inputs["Emission Strength"].default_value = emission
    if noise:
        scale, dark, light = noise
        tex = tree.nodes.new("ShaderNodeTexNoise")
        tex.inputs["Scale"].default_value = scale
        tex.inputs["Detail"].default_value = 2.5
        texcoord = tree.nodes.new("ShaderNodeTexCoord")
        tree.links.new(texcoord.outputs["Object"], tex.inputs["Vector"])
        ramp = tree.nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position = 0.17
        ramp.color_ramp.elements[0].color = (*dark, 1)
        ramp.color_ramp.elements[1].position = 0.83
        ramp.color_ramp.elements[1].color = (*light, 1)
        tree.links.new(tex.outputs["Fac"], ramp.inputs["Fac"])
        tree.links.new(ramp.outputs["Color"], node.inputs["Base Color"])
    return m


asphalt = material("Fine-grain asphalt", (.067,.076,.087), .86, noise=(
    6.0, (.052,.056,.061), (.109,.117,.123)))
land = material("Dry grass", (.31,.275,.147), .90, noise=(
    .27, (.16,.155,.071), (.43,.366,.221)))
concrete = material("Gravel runoff", (.41,.355,.278), .88, noise=(
    3.4, (.29,.252,.20), (.47,.419,.348)))
white = material("Pavement paint", (.76,.83,.88), .7)
tolerance = material("Pale blue 2 m guides", (.15,.42,.59), .63, emission=.16)
charcoal = material("Tire rubber", (.015,.018,.023), .8)
trim = material("Lower trim", (.024,.03,.04), .34, metal=.12)
rim = material("Satin alloy", (.31,.43,.52), .26, metal=.85)
glass = material("Dark reflective glass", (.028,.068,.11), .21, metal=.28, coat=.4)
red = material("Rear signal lenses", (.73,.035,.016), .29, emission=.8, coat=.2)
headlamp = material("Headlamps", (.76,.88,1), .25, emission=1.0)
amber = material("Marker amber", (1,.37,.047), .5, emission=.22)
line_ok = material("Error segment in tolerance", (.7,.98,1), .35, emission=2.2)
line_high = material("Error segment above 2 m", (1,.18,.035), .33, emission=2.3)
bark = material("Tree bark", (.18,.112,.067), .91)
leaf = material("Muted foliage", (.16,.23,.11), .88)
blue = material("Round 4 metallic blue", (.06,.25,.72), .26, metal=.4, coat=.48)
green = material("Guarded metallic jade", (.044,.47,.29), .26, metal=.38, coat=.48)


def mesh(name, vertices, faces, mat, collection, parent=None, smooth=False):
    data = bpy.data.meshes.new(name)
    data.from_pydata(vertices, [], faces)
    data.update()
    obj = bpy.data.objects.new(name, data)
    collection.objects.link(obj)
    if mat:
        data.materials.append(mat)
    obj.parent = parent
    if smooth:
        for face in data.polygons:
            face.use_smooth = True
    return obj


def box(name, center, size, mat, col, parent=None, bevel=0.0):
    x,y,z = center
    a,b,c = (v / 2 for v in size)
    vs = [(x+i*a,y+j*b,z+k*c) for k in (-1,1) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
    obj = mesh(name, vs, [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)],
               mat, col, parent)
    if bevel:
        mod = obj.modifiers.new("Rounded edges", "BEVEL")
        mod.width = bevel
        mod.segments = 3
        obj.modifiers.new("Weighted normals", "WEIGHTED_NORMAL")
    return obj


def tube(name, radius, length, mat, col, parent=None, bottom=None, segments=18, axis="Z", cap_radius=None):
    other = radius if cap_radius is None else cap_radius
    vs = []
    for r,z in [(radius,-length/2),(other,length/2)]:
        for j in range(segments):
            a = 2 * math.pi * j / segments
            x,y = r * math.cos(a), r * math.sin(a)
            vs.append((x,z,-y) if axis == "Y" else (x,y,z))
    faces = [tuple(reversed(range(segments))), tuple(range(segments,2*segments))]
    for j in range(segments):
        k=(j+1)%segments
        faces.append((j,k,k+segments,j+segments))
    obj = mesh(name,vs,faces,mat,col,parent)
    for face in list(obj.data.polygons)[2:]:
        face.use_smooth=True
    if bottom is not None:
        obj.location = (*bottom[:2],bottom[2]+length/2)
    return obj


def empty(name, col, parent=None, location=(0,0,0)):
    obj = bpy.data.objects.new(name, None)
    col.objects.link(obj)
    obj.parent=parent
    obj.location=location
    return obj


def strip_at(s, lateral):
    center=np.column_stack([np.interp(s,ARC,COURSE[:,i]) for i in range(2)])
    tangent=np.column_stack([
        np.interp(np.minimum(s+.06,ARC[-1]),ARC,COURSE[:,i]) -
        np.interp(np.maximum(s-.06,0),ARC,COURSE[:,i]) for i in range(2)
    ])
    n=np.column_stack((-tangent[:,1],tangent[:,0]))
    n /= np.linalg.norm(n,axis=1)[:,None]
    return center+n*lateral


def road_mesh(name, a, b, z, mat, intervals):
    vertices, faces = [], []
    for steps in intervals:
        left,right=strip_at(steps,a),strip_at(steps,b)
        base=len(vertices)
        vertices += [(x,y,z) for x,y in left] + [(x,y,z) for x,y in right]
        n=len(steps)
        faces += [(base+i,base+n+i,base+n+i+1,base+i+1) for i in range(n-1)]
    return mesh(name,vertices,faces,mat,track)


station=np.asarray(DATA["runs"]["stack"]["s"])
a=max(0,station.min()-22)
b=min(ARC[-1],max(station.max(), max(DATA["runs"]["guard"]["s"]))+72)
s_dense=np.linspace(a,b,math.ceil((b-a)/.5))
road_mesh("Paved test course",4.75,-4.75,.027,asphalt,[s_dense])
road_mesh("Left gravel margin",6.0,4.75,.022,concrete,[s_dense])
road_mesh("Right gravel margin",-4.75,-6.0,.022,concrete,[s_dense])
for sign in (-1,1):
    road_mesh("White shoulder stripe",sign*4.39+.05,sign*4.39-.05,.033,white,[s_dense])
    dashes=[np.linspace(s,min(s+.82,b),3) for s in np.arange(a,b-.5,3.0)]
    road_mesh("2 m dashed tracking guide",sign*2+.035,sign*2-.035,.036,tolerance,dashes)
dashes=[np.linspace(s,min(s+2.4,b),6) for s in np.arange(a,b-.5,5.3)]
road_mesh("Centerline",.047,-.047,.034,white,dashes)
box("Terrain", (0,0,-.18), (1100,1100,.4),land,track)
# Pavement sits at z=.027 and terrain at z=-.03.
bpy.data.objects["Terrain"].location.z=-.05

# Edge delineators give both cameras a motion reference.
for idx,p in enumerate(np.arange(a+1,b-1,8.5)):
    for side in (-1,1):
        x,y=strip_at(np.array([p]),side*5.08)[0]
        box("Reflective delineator",(x,y,.20),(.115,.105,.4),white,track,bevel=.016)
        box("Reflector",(x,y,.33),(.128,.112,.09),trim,track)

fix=station[np.argmin(abs(np.asarray(DATA["runs"]["stack"]["t"])))]
for side in (-1,1):
    x,y=strip_at(np.array([fix]),side*4.95)[0]
    box("GPS reacquisition marker base",(x,y,.09),(.55,.55,.20),trim,track,bevel=.05)
    box("GPS reacquisition marker",(x,y,.7),(.17,.17,1.36),amber,track,bevel=.016)
    box("Marker light",(x,y,1.43),(.32,.32,.20),amber,track,bevel=.035)

# Low-poly foliage is kept off the driving surface and muted for legibility.
rng=np.random.default_rng(6000)
for j in range(21):
    s=rng.uniform(a,b)
    offset=rng.choice([-1,1])*rng.uniform(18,49)
    p=strip_at(np.array([s]),offset)[0]
    if np.min(np.linalg.norm(COURSE-p,axis=1)) < 13:
        continue
    h=rng.uniform(2.6,4.8)
    tube("Tree trunk",.15,h*.54,bark,track,bottom=(*p,0),segments=9)
    for k in range(3):
        ro=h*(.38-.08*k)
        obj=tube("Conifer foliage",ro,h*.54,leaf,track,
                 bottom=(p[0],p[1],h*(.30+k*.16)),segments=9,cap_radius=.07)
        obj.rotation_euler.z=rng.uniform(0,math.tau)

world=bpy.data.worlds.new("Late afternoon sky")
world.use_nodes=True
nodes=world.node_tree.nodes
bg=nodes.get("Background")
sky=nodes.new("ShaderNodeTexSky")
sky.sky_type="NISHITA"
sky.sun_elevation=math.radians(32)
sky.sun_rotation=math.radians(128)
sky.sun_disc=False
sky.air_density=.9
sky.dust_density=.7
bg.inputs["Strength"].default_value=.34
world.node_tree.links.new(sky.outputs["Color"],bg.inputs["Color"])
sun_data=bpy.data.lights.new("Low sun","SUN")
sun_data.energy=2.2
sun_data.angle=math.radians(5)
sun_data.color=(1,.87,.71)
sun=bpy.data.objects.new("Low sun",sun_data)
track.objects.link(sun)
sun.rotation_euler=Vector((.63,-.50,-.61)).to_track_quat("-Z","Y").to_euler()


def loft(name, profiles, mat, col, rig):
    # Longitudinal cross sections soften the bumper, fenders and roof.
    vertices=[]
    for x,width,low,shoulder,high in profiles:
        ring=[(-.78*width,low),(-width,low+.1),(-width,shoulder),
              (-.82*width,high),(0,high+.025),(.82*width,high),
              (width,shoulder),(width,low+.10),(.78*width,low)]
        vertices += [(x,y,z) for y,z in ring]
    n=9
    faces=[tuple(reversed(range(n)))]
    for p in range(len(profiles)-1):
        a=p*n
        faces += [(a+j,a+(j+1)%n,a+n+(j+1)%n,a+n+j) for j in range(n)]
    faces.append(tuple(range(len(vertices)-n,len(vertices))))
    obj=mesh(name,vertices,[tuple(reversed(face)) for face in faces],mat,col,rig)
    mod=obj.modifiers.new("Soft panel edges","BEVEL")
    mod.width=.075
    mod.segments=3
    obj.modifiers.new("Weighted panel normals","WEIGHTED_NORMAL")
    return obj


def build_vehicle(col, paint):
    rig=empty("True position and heading",col)
    body=empty("Sprung body",col,rig)
    loft("Metallic bodywork",[
        (-2.25,.72,.37,.68,.72),(-2.09,.92,.28,.77,.86),(-1.54,.94,.26,.77,.91),
        (-.6,.91,.28,.79,.93),(.7,.91,.29,.77,.89),
        (1.51,.93,.30,.73,.79),(2.04,.86,.33,.65,.72),(2.23,.70,.38,.55,.59)
    ],paint,col,body)
    loft("Glass house",[
        (-1.48,.68,.87,.91,.93),(-1.03,.77,.88,1.07,1.30),
        (-.53,.73,.89,1.18,1.47),(.51,.71,.89,1.18,1.45),(1.18,.69,.85,.96,.99)
    ],glass,col,body)
    loft("Roof panel",[
        (-.79,.65,1.31,1.35,1.38),(-.49,.68,1.38,1.42,1.49),
        (.35,.64,1.39,1.44,1.47),(.65,.63,1.31,1.35,1.39)
    ],paint,col,body)
    box("Rear diffuser",(-2.19,0,.40),(.18,1.5,.18),trim,col,body,.075)
    box("Front lower grille",(2.15,0,.45),(.17,1.25,.21),trim,col,body,.045)
    box("Rear license plate",(-2.275,0,.555),(.036,.27,.112),white,col,body,.012)
    for s in (-1,1):
        box("Tail lamp",(-2.155,s*.60,.713),(.13,.41,.095),red,col,body,.035)
        box("Front lamp",(2.125,s*.59,.632),(.13,.32,.092),headlamp,col,body,.027)
        box("Mirror",(.65,s*.845,1.095),(.22,.20,.13),paint,col,body,.044)
        box("Side sill",(-.02,s*.90,.342),(1.77,.09,.11),trim,col,body,.025)
    wheels=[]
    for x in (-DATA["wheelbase"]/2,DATA["wheelbase"]/2):
        for side in (-1,1):
            knuckle=empty("Steering knuckle",col,rig,(x,.87*side,.355))
            spin=empty("Wheel rotation",col,knuckle)
            tube("Tire",.351,.227,charcoal,col,spin,segments=28,axis="Y")
            face=tube("Alloy wheel face",.232,.028,rim,col,spin,segments=24,axis="Y")
            face.location.y=.116*side
            hub=tube("Wheel hub",.078,.034,trim,col,spin,segments=16,axis="Y")
            hub.location.y=.133*side
            for j in range(5):
                angle=math.tau*j/5
                spoke=box("Recessed spoke",
                  (.121,.133*side,0),(.178,.012,.045),
                  trim,col,spin,.011)
                # The bevel and shallow recess give the turning wheel a readable rim.
                spoke.rotation_euler.y=-angle
            wheels.append((x>0,knuckle,spin))
    return rig,body,wheels


def settings(scene):
    scene.world=world
    scene.render.engine="CYCLES"
    scene.cycles.device="GPU"
    scene.cycles.samples=12
    scene.cycles.adaptive_threshold=.16
    scene.cycles.adaptive_min_samples=5
    scene.cycles.max_bounces=3
    scene.cycles.diffuse_bounces=1
    scene.cycles.glossy_bounces=2
    scene.cycles.transparent_max_bounces=2
    scene.cycles.use_denoising=True
    scene.cycles.denoiser="OPTIX"
    scene.render.use_persistent_data=True
    scene.render.use_lock_interface=True
    scene.render.resolution_x=W
    scene.render.resolution_y=H
    scene.render.resolution_percentage=100
    scene.render.image_settings.file_format="PNG"
    scene.render.image_settings.color_mode="RGB"
    scene.render.image_settings.compression=10
    scene.render.fps=FPS
    scene.frame_start=1
    scene.frame_end=COUNT
    scene.view_settings.view_transform="AgX"
    scene.timeline_markers.new("First accepted GPS fix",frame=round(-START*FPS)+1)
    scene.timeline_markers.new("End of 10 s scoring window",frame=round((10-START)*FPS)+1)


def key(obj, props, f):
    for prop in props:
        obj.keyframe_insert(data_path=prop,frame=f)


def animate(scene, role, color):
    settings(scene)
    col=bpy.data.collections.new(f"{scene.name} chase rig")
    scene.collection.children.link(col)
    rig, body, wheels=build_vehicle(col,color)
    camera_data=bpy.data.cameras.new("Matched 29 mm chase camera")
    camera_data.lens=29
    camera_data.clip_end=950
    camera=bpy.data.objects.new("Chase camera",camera_data)
    col.objects.link(camera)
    scene.camera=camera
    normal=tube("Cross-track segment within tolerance",.040,1,line_ok,col,segments=10)
    warning=tube("Cross-track segment exceeds tolerance",.043,1,line_high,col,segments=10)
    endmark=tube("Projected point on centerline",.16,.035,line_ok,col,segments=18)
    row=DATA["runs"][role]
    source_t=np.asarray(row["t"])
    data=np.asarray(row["state"])
    foot=np.asarray(row["nearest"])
    source_yaw=np.unwrap(data[:,3])
    t=START+np.arange(COUNT)/FPS
    angles=np.interp(t,source_t,source_yaw)
    # The same modest smoothing on each camera keeps the archived yaw on the vehicle.
    kernel=np.array([1,2,3,4,5,4,3,2,1],dtype=float)
    kernel/=kernel.sum()
    camera_angles=np.convolve(np.pad(angles,4,mode="edge"),kernel,mode="valid")
    xx,yy=(np.interp(t,source_t,data[:,i]) for i in (0,1))
    traveled=np.r_[0,np.cumsum(np.hypot(np.diff(xx),np.diff(yy)))]
    steering=np.interp(t,source_t,data[:,7])
    acceler=np.interp(t,source_t,data[:,6])
    yawspeed=np.interp(t,source_t,data[:,4])
    speed=np.interp(t,source_t,data[:,2])
    for i,(x,y,yaw,look) in enumerate(zip(xx,yy,angles,camera_angles)):
        f=i+1
        rig.location=(x,y,.042)
        rig.rotation_euler.z=yaw
        body.rotation_euler.x=float(np.clip(.025*yawspeed[i]*speed[i],-.075,.075))
        body.rotation_euler.y=float(np.clip(.011*acceler[i],-.035,.035))
        key(rig,("location","rotation_euler"),f)
        key(body,("rotation_euler",),f)
        for front,knuckle,spin in wheels:
            knuckle.rotation_euler.z=steering[i] if front else 0
            spin.rotation_euler.y=-traveled[i]/.351
            key(knuckle,("rotation_euler",),f)
            key(spin,("rotation_euler",),f)
        aim=Vector((math.cos(look),math.sin(look),0))
        pos=Vector((x,y,0))
        camera.location=pos-aim*7.6+Vector((0,0,3.84))
        focus=pos+aim*4.6+Vector((0,0,.54))
        camera.rotation_mode="QUATERNION"
        camera.rotation_quaternion=(focus-camera.location).to_track_quat("-Z","Y")
        key(camera,("location","rotation_quaternion"),f)
        q=Vector(tuple(np.interp(t[i],source_t,foot[:,k]) for k in (0,1))+(.087,))
        p=Vector((x,y,.087))
        error=float(np.interp(t[i],source_t,row["error"]))
        for item,over in [(normal,False),(warning,True)]:
            item.location=(p+q)*.5
            item.rotation_mode="QUATERNION"
            item.rotation_quaternion=(p-q).to_track_quat("Z","Y") if (p-q).length>.001 else (1,0,0,0)
            item.scale.z=max(.003,(p-q).length)
            item.hide_render=(error>2)!=over
            key(item,("location","rotation_quaternion","scale","hide_render"),f)
        endmark.location=q
        key(endmark,("location",),f)
    scene.frame_set(round(-START*FPS)+1)


animate(stack,"stack",blue)
animate(guard,"guard",green)
bpy.context.window.scene=stack
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type=="VIEW_3D":
            area.spaces.active.region_3d.view_perspective="CAMERA"

if MODE=="preview":
    f=round((6.5-START)*FPS)+1
    for role,scene in (("stack",stack),("guard",guard)):
        scene.frame_set(f)
        scene.render.filepath=str(ROOT/f"preview-{role}.png")
        bpy.ops.render.render(scene=scene.name,write_still=True)
elif MODE=="full":
    for role,scene in (("stack",stack),("guard",guard)):
        (ROOT/role).mkdir(exist_ok=True)
        scene.render.filepath=f"//{role}/frame-"
    bpy.ops.wm.save_as_mainfile(filepath=str(ROOT/"ctrv-early-6000-chase.blend"),compress=True)
    for scene in (stack,guard):
        bpy.ops.render.render(scene=scene.name,animation=True)
else:
    raise ValueError(f"Unknown mode {MODE}")

