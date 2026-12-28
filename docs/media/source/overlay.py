"""Render metric overlays at the same clock rate as the Blender cameras."""
from pathlib import Path
import argparse
import json

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
DATA = json.loads((ROOT/"replay-data.json").read_text())
FONT = Path("/mnt/c/Windows/Fonts")
W, H = 1920, 1080
START, END, FPS = [DATA[k] for k in ("start","end","fps")]
BLUE, TEAL = "#8AB9FF", "#5BE3B6"
WHITE, MUTED, DIM = "#E9F1FA", "#AFBED2", "#8095AE"
BG, PANEL, GRID = "#0A1423", "#132237", "#263950"
AMBER = "#FFC076"
runs = DATA["runs"]
COLORS = {"stack": BLUE, "guard": TEAL}
fonts = {}


def font(size, weight):
    key = (size,weight)
    if key not in fonts:
        filename={"normal":"segoeui.ttf","bold":"segoeuib.ttf","mono":"consola.ttf"}[weight]
        fonts[key]=ImageFont.truetype(str(FONT/filename),size)
    return fonts[key]


def render(t, path):
    img=Image.new("RGBA",(W,H),BG)
    d=ImageDraw.Draw(img)
    def text(x,y,value,size=25,color=WHITE,weight="normal",anchor="lt"):
        d.text((x,y),value,fill=color,font=font(size,weight),anchor=anchor)
    text(54,28,"CTRV  /  MATCHED VALIDATION",21,TEAL,"bold")
    text(52,61,"GPS return from the chase camera",48,WHITE,"bold")
    text(54,117,"Early seed 6000  •  Persistent −0.4 m/s wheel-speed bias",25,MUTED)
    text(1865,38,f"{t:+05.1f} s",52,WHITE,"mono","rt")
    d.rounded_rectangle((1581,104,1866,137),8,fill="#18372F" if t>=0 else "#473323")
    text(1724,111,"GPS FIX ACCEPTED" if t>=0 else "GPS OUTAGE",20,TEAL if t>=0 else AMBER,"bold","mt")

    for x,key,title in ((54,"stack","Round 4"),(978,"guard","Guarded")):
        run=runs[key]
        color=COLORS[key]
        t_axis=run["t"]
        error=np.interp(t,t_axis,run["error"])
        speed=np.interp(t,t_axis,np.asarray(run["state"])[:,2])
        d.rectangle((x,153,x+887,205),fill=PANEL)
        d.rectangle((x,153,x+887,156),fill=color)
        text(x+17,168,title,27,color,"bold")
        text(x+332,173,f"{speed:4.1f} m/s",22,MUTED,"mono")
        text(x+862,171,f"TRACKING ERROR  {error:4.2f} m",23,AMBER if error>2 else WHITE,"bold","rt")
        d.rectangle((x,206,x+887,779),fill=(0,0,0,0))
        d.rectangle((x,777,x+887,779),fill=color)
    x0,x1,y0,y1=107,1234,995,853
    d.rounded_rectangle((54,799,1272,1034),12,fill=PANEL)
    text(74,810,"Cross-track error (m)",25,WHITE,"bold")

    def chart(sec, error):
        return (round(x0+(sec-START)*(x1-x0)/(END-START)),round(y0-error*(y0-y1)/3.0))
    left,_=chart(0,0)
    right,_=chart(10,0)
    d.rectangle((left,y1,right,y0),fill="#183147")
    for y_tick in range(4):
        _,p=chart(0,y_tick)
        d.line((x0,p,x1,p),fill=GRID,width=1)
        text(x0-11,p,str(y_tick),19,MUTED,"mono","rm")
        if y_tick==2:
            for x in range(x0,x1-7,17):
                d.line((x,p,x+10,p),fill=MUTED,width=2)
    for tick in (-2,0,2,4,6,8,10):
        x,_=chart(tick,0)
        d.line((x,y1,x,y0),fill=MUTED if tick==0 else GRID,width=2 if tick==0 else 1)
        text(x,y0+10,"FIX" if tick==0 else f"{tick:+d}s",18,MUTED,"mono","mt")
    for key,run in runs.items():
        pts=[chart(ts,v) for ts,v in zip(run["t"],run["error"]) if START<=ts<=END]
        d.line(pts,fill=COLORS[key],width=3,joint="curve")
    cursor,_=chart(t,0)
    d.line((cursor,y1,cursor,y0),fill=WHITE,width=1)
    for key,run in runs.items():
        live=np.interp(t,run["t"],run["error"])
        x,y=chart(t,live)
        d.ellipse((x-4,y-4,x+4,y+4),fill=COLORS[key],outline=BG,width=1)

    d.rounded_rectangle((1290,799,1866,1034),12,fill=PANEL)
    text(1314,810,"Outside 2 m tolerance",25,WHITE,"bold")
    text(1314,845,"First 10 seconds after the accepted fix",19,MUTED)
    for x,key,label in ((1314,"stack","ROUND 4"),(1597,"guard","GUARDED")):
        text(x,879,label,17,COLORS[key],"bold")
        text(x,905,f"{runs[key]['outside']:.1f} s",35,COLORS[key],"mono")
    text(1314,965,"Lit road segment shows distance to the centerline.",19,MUTED)
    text(1314,994,"Dashed blue guides are 2 m from the centerline.",19,MUTED)
    text(55,1045,"Same camera settings and timebase for each controller. Shading marks the scored window.",18,DIM)
    text(1864,1045,"validation5-5e02d4a",18,DIM,"mono","rt")
    img.save(path,compress_level=2)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=["preview","full"])
    mode=parser.parse_args().mode
    if mode=="preview":
        render(6.5, ROOT/"preview-hud.png")
    else:
        folder=ROOT/"hud"
        folder.mkdir(exist_ok=True)
        for i in range(round((END-START)*FPS)):
            render(START+i/FPS,folder/f"hud-{i+1:04}.png")
        print(f"Prepared {i+1} synchronized HUD frames.")

