import cadquery as cq, math, ezdxf
from shapely.geometry import Polygon, box, Point
from shapely.ops import unary_union
from shapely import affinity

# ---------- measured / estimated from PCB screenshot (mm, origin = board centre) ----------
AF=72.43; PCB_T=1.6
HOLES=[(-18.5,18.6),(18.5,18.6),(-18.5,-18.5),(18.5,-18.5)]
OLED_PIN_Y=16.1; OLED_FAR=26.0; WIN=(25,14); WIN_Y=OLED_PIN_Y+11
BUZ=(-29.2,5.0); LED=(-20.4,-2.8)
ABOVE=18.0          # clear height above PCB
T=math.tan(math.pi/8)
def octa(a):
    R=a/math.cos(math.pi/8)
    return Polygon([(R*math.cos(math.radians(22.5+45*i)),R*math.sin(math.radians(22.5+45*i))) for i in range(8)])
def pts(p): return list(p.exterior.coords)[:-1]
def prism(p,z0,h): return cq.Workplane("XY").workplane(offset=z0).polyline(pts(p)).close().extrude(h)
def cyl(x,y,d,z0,h): return cq.Workplane("XY").workplane(offset=z0).center(x,y).circle(d/2).extrude(h)
def bx(x0,x1,y0,y1,z0,z1): return cq.Workplane("XY").box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def buzzer_holes(): return [BUZ]+[(BUZ[0]+r*math.cos(2*math.pi*i/n),BUZ[1]+r*math.sin(2*math.pi*i/n)) for r,n in((2.4,6),(4.6,10)) for i in range(n)]
def wave():   # decorative vibration waveform on the lid
    amp=[0,0,1,-1.5,3,-5,6,-4,2.5,-1.2,.6,0,0]
    return [(-12+2*i,-24+a*0.9) for i,a in enumerate(amp)]

# ================= 3D PRINT =================
AI=AF/2+0.4; W=2.0; AO=AI+W; FL=2.0; SO=4.0; LID=3.0
PCB_TOP=FL+SO+PCB_T; H=PCB_TOP+ABOVE
cav=unary_union([octa(AI),box(-13.9,0,13.9,OLED_PIN_Y+OLED_FAR+0.5)])
out=unary_union([octa(AO),box(-15.9,0,15.9,OLED_PIN_Y+OLED_FAR+0.5+W)])
base=prism(out,0,H).cut(prism(cav,FL,H))
for x,y in HOLES:
    base=base.union(cyl(x,y,6,FL,SO)).cut(cyl(x,y,2.1,0.8,FL+SO))
# USB slot, right wall
base=base.cut(bx(AI-2,AO+2,-6.5,6.5,PCB_TOP+1,H+1))
# wire slots, 4 diagonal walls
for ang in (45,135,225,315):
    s=bx(AI-3,AO+3,-12,12,H-10,H+1).rotate((0,0,0),(0,0,1),ang)
    base=base.cut(s)
# mounting ears left/right
for s in (-1,1):
    ear=cq.Workplane("XY").center(s*(AO+3.5),-0).rect(9,16).extrude(3).edges("|Z and %s"%(">X" if s>0 else "<X")).fillet(4)
    base=base.union(ear.cut(prism(cav,-1,10))).cut(cyl(s*(AO+4),0,4.3,-1,6))

# lid, modelled in assembled position (underside z=H)
lid=prism(out,H,LID)
lipo=cav.buffer(-0.2,join_style=2); lipi=cav.buffer(-1.4,join_style=2)
lid=lid.union(prism(lipo,H-2,2).cut(prism(lipi,H-3,4)))
for x,y in HOLES:
    lid=lid.union(cyl(x,y,6,PCB_TOP,H-PCB_TOP+0.1)).cut(cyl(x,y,2.8,PCB_TOP-1,40)).cut(cyl(x,y,5.0,H+LID-2,3))
# OLED window with 45 deg bezel
w,h=WIN
lid=lid.cut(cq.Workplane("XY").workplane(offset=H-0.1).center(0,WIN_Y).rect(w,h).extrude(LID+0.2))
cham=cq.Workplane("XY").workplane(offset=H+LID-1.2).center(0,WIN_Y).rect(w,h).workplane(offset=1.21).rect(w+2.4,h+2.4).loft()
lid=lid.cut(cham)
for x,y in buzzer_holes(): lid=lid.cut(cyl(x,y,1.5,H-1,10))
lid=lid.cut(cyl(*LED,5.4,H-1,10))
wv=wave()
for (x0,y0),(x1,y1) in zip(wv,wv[1:]):
    L=math.hypot(x1-x0,y1-y0); a=math.degrees(math.atan2(y1-y0,x1-x0))
    seg=cq.Workplane("XY").workplane(offset=H+LID-0.6).center((x0+x1)/2,(y0+y1)/2).slot2D(L+0.9,0.9,a).extrude(1)
    lid=lid.cut(seg)
lid_print=lid.mirror("XY").translate((0,0,H+LID))
for name,obj in (("base",base),("lid",lid_print)):
    cq.exporters.export(obj,f"out/{name}_3dprint.stl",tolerance=0.02,angularTolerance=0.15)
    v=obj.val(); print(name,"solids",len(obj.solids().vals()),"valid",v.isValid(),"vol cm3",round(v.Volume()/1000,1),v.BoundingBox().__dict__ if False else (round(v.BoundingBox().xlen,1),round(v.BoundingBox().ylen,1),round(v.BoundingBox().zlen,1)))
assy=cq.Assembly().add(base,name="base",color=cq.Color(.15,.15,.15)).add(lid,name="lid",color=cq.Color(.3,.3,.3))
assy.export("out/enclosure_3d_assembly.step")
print("base/lid overlap mm3", round(base.intersect(lid).val().Volume(),2) if base.intersect(lid).solids().vals() else 0)

# ================= LASER (3 mm acrylic) =================
K=0.15; MT=3.0; BOT=3.0; INNER=BOT+PCB_T+ABOVE      # panel height between plates
AM=AI+MT/2; NS=6.0; AP=AO+2.5
plate=unary_union([octa(AP),box(-AP*T,0,AP*T,AP+NS)])
def panel_pose():
    for ang in range(0,360,45):
        yield ang,(AM+(NS if ang==90 else 0))
def slots():
    for ang,a in panel_pose():
        for o in (-8,8):
            yield affinity.rotate(box(a-MT/2,o-3,a+MT/2,o+3),ang,origin=(0,0))
def panel(kind):
    body=box(-15,0,15,INNER)
    tabs=[box(o-3,-MT,o+3,0) for o in(-8,8)]+[box(o-3,INNER,o+3,INNER+MT) for o in(-8,8)]
    p=unary_union([body]+tabs)
    pt=BOT+PCB_T
    if kind=="usb":  p=p.difference(box(-6.5,pt+1,6.5,INNER-3))
    if kind=="wire": p=p.difference(box(-12,INNER-10.6,12,INNER-2.6))
    return p

doc=ezdxf.new("R2010"); doc.units=ezdxf.units.MM; msp=doc.modelspace()
doc.layers.add("CUT",color=1); doc.layers.add("ENGRAVE",color=5)
drawn=[]   # for preview/svg
def poly(c,layer="CUT",closed=True):
    msp.add_lwpolyline(list(c),close=closed,dxfattribs={"layer":layer}); drawn.append(("P",list(c),layer,closed))
def circ(x,y,r): msp.add_circle((x,y),r,dxfattribs={"layer":"CUT"}); drawn.append(("C",(x,y,r),"CUT",True))
def shp(p,dx,dy):
    p=p.buffer(K/2,join_style=2); p=affinity.translate(p,dx,dy)
    poly(pts(p))
    for i in p.interiors: poly(list(i.coords)[:-1])
def make_plate(ox,oy,top):
    pl=plate
    if not top:
        ears=[box(s*(AP-1) if s>0 else -AP-8,-8,AP+8 if s>0 else -(AP-1),8) for s in(-1,1)]
        pl=unary_union([plate]+ears)
    holes=list(slots())
    if top: holes.append(box(-WIN[0]/2,WIN_Y-WIN[1]/2,WIN[0]/2,WIN_Y+WIN[1]/2))
    for h_ in holes: pl=pl.difference(h_)
    shp(pl,ox,oy)
    for x,y in HOLES: circ(ox+x,oy+y,(2.8-K)/2)
    if top:
        for x,y in buzzer_holes(): circ(ox+x,oy+y,(1.5-K)/2)
        circ(ox+LED[0],oy+LED[1],(5.4-K)/2)
        poly([(ox+x,oy+y) for x,y in wave()],"ENGRAVE",False)
    else:
        for s in(-1,1): circ(ox+s*(AP+4),oy,(4.3-K)/2)
make_plate(52,54,True); make_plate(156,54,False)
kinds=["usb","wire","plain","wire","plain","wire","plain","wire"]  # E,NE,N,NW,W,SW,S,SE
order=sorted(kinds)
for i,k in enumerate(order):
    shp(panel(k),20+(i%6)*33,108+(i//6)*32)
for i in range(28):
    x=8+(i%14)*7.5; y=172+(i//14)*7.5
    circ(x,y,(6+K)/2); circ(x,y,(2.8-K)/2)
doc.saveas("out/lasercut_3mm_acrylic.dxf")
xs=[];ys=[]
for t,d,l,c in drawn:
    if t=="P": xs+=[p[0] for p in d]; ys+=[p[1] for p in d]
    else: xs+=[d[0]-d[2],d[0]+d[2]]; ys+=[d[1]-d[2],d[1]+d[2]]
SW,SH=math.ceil(max(xs)+2),math.ceil(max(ys)+2); print("sheet",SW,SH,"min",min(xs),min(ys),"inner h",INNER)
s=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{SW}mm" height="{SH}mm" viewBox="0 0 {SW} {SH}">']
for t,d,l,c in drawn:
    col="#ff0000" if l=="CUT" else "#0000ff"; st=f'fill="none" stroke="{col}" stroke-width="0.1"'
    if t=="C": s.append(f'<circle cx="{d[0]:.3f}" cy="{SH-d[1]:.3f}" r="{d[2]:.3f}" {st}/>')
    else: s.append(f'<path d="M '+" L ".join(f"{x:.3f} {SH-y:.3f}" for x,y in d)+(" Z" if c else "")+f'" {st}/>')
open("out/lasercut_3mm_acrylic.svg","w").write("\n".join(s+["</svg>"]))

# previews
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt, trimesh, numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
fig,ax=plt.subplots(figsize=(11,10))
for t,d,l,c in drawn:
    col="red" if l=="CUT" else "blue"
    if t=="C": ax.add_patch(plt.Circle(d[:2],d[2],fill=False,ec=col,lw=.8))
    else:
        q=d+[d[0]] if c else d; ax.plot(*zip(*q),color=col,lw=.8)
ax.set_aspect("equal"); ax.autoscale(); plt.tight_layout(); plt.savefig("out/laser_preview.png",dpi=130); plt.close()
def tri(obj,dz=0):
    v,f=obj.val().tessellate(0.05,0.2); return trimesh.Trimesh([(p.x,p.y,p.z+dz) for p in v],f,process=False)
def draw(ax,meshes,elev,azim,title):
    meshes=[(trimesh.Trimesh(*trimesh.remesh.subdivide_to_size(m.vertices,m.faces,3.0,max_iter=20),process=False),c) for m,c in meshes]
    tr=np.concatenate([m.triangles for m,_ in meshes]); n=np.concatenate([m.face_normals for m,_ in meshes])
    base_c=np.concatenate([np.tile(c,(len(m.faces),1)) for m,c in meshes])
    light=np.array([.3,-.5,.8]); light/=np.linalg.norm(light)
    col=np.clip(base_c*(0.45+0.65*np.clip(n@light,0,1))[:,None],0,1)
    ax.add_collection3d(Poly3DCollection(tr,facecolors=col,edgecolors=col,linewidths=.2))
    mn,mx=tr.reshape(-1,3).min(0),tr.reshape(-1,3).max(0); mid=(mn+mx)/2; r=(mx-mn).max()/2*.8
    ax.set_xlim(mid[0]-r,mid[0]+r); ax.set_ylim(mid[1]-r,mid[1]+r); ax.set_zlim(mid[2]-r,mid[2]+r)
    ax.view_init(elev,azim); ax.set_box_aspect((1,1,1)); ax.set_axis_off(); ax.set_title(title)
g=np.array([.45,.47,.52]); g2=np.array([.62,.64,.7])
fig=plt.figure(figsize=(15,5.4))
draw(fig.add_subplot(131,projection="3d"),[(tri(base),g),(tri(lid),g2)],38,-60,"Assembled")
draw(fig.add_subplot(132,projection="3d"),[(tri(base),g)],55,-70,"Base")
draw(fig.add_subplot(133,projection="3d"),[(tri(lid_print),g2)],50,-60,"Lid (as printed, pillars up)")
plt.tight_layout(); plt.savefig("out/3d_preview.png",dpi=120)

# ---- clearance checks ----
def ov(a,b):
    i=a.intersect(b); return round(sum(s.Volume() for s in i.solids().vals()),2)
pcb=prism(octa(AF/2),FL+SO,PCB_T)
for x,y in HOLES: pcb=pcb.cut(cyl(x,y,2.8,0,20))
oled=bx(-13.7,13.7,OLED_PIN_Y-2,OLED_PIN_Y+OLED_FAR,PCB_TOP+8.5,PCB_TOP+15)
for n,p in(("pcb",pcb),("oled",oled)): print(n,"vs base",ov(base,p),"vs lid",ov(lid,p))
from itertools import combinations
import ezdxf
ws={}
for ang,a in panel_pose():
    ws[ang]=affinity.rotate(box(a-MT/2,-15,a+MT/2,15),ang,origin=(0,0))
print("laser wall collisions",[(i,j) for i,j in combinations(ws,2) if ws[i].intersection(ws[j]).area>0.01])
for f in ("base","lid"):
    m=trimesh.load(f"out/{f}_3dprint.stl"); print(f,"watertight",m.is_watertight,"zmin",round(m.bounds[0][2],2))
