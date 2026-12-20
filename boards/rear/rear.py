"""Photo-based tail module, millimetres. Build with Python 3.10 + cadquery-ocp-novtk 7.9.3.1.1.
Rear observer coordinates: right, forward, up. Zero is the midpoint of the rear edge
of the upper carbon deck, on its upper face. The STEP is placed in Fusion assembly space.
See 车尾建模.md for assumptions. No connection to the robot, Fusion or a cloud service.
"""
import base64, gzip, json, math, struct
from collections import defaultdict
from pathlib import Path
from OCP.gp import gp_Ax1, gp_Ax2, gp_Pnt, gp_Dir, gp_Vec, gp_Trsf
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepBuilderAPI import (BRepBuilderAPI_Transform, BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon)
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GC import GC_MakeCircle
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.TColgp import TColgp_HArray1OfPnt
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString as Str
from OCP.TDataStd import TDataStd_Name
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorGen, XCAFDoc_ColorSurf
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone

ROOT=Path(__file__).resolve().parent
# Absolute positions of each module can be trimmed without changing the surrounding CAD.
# Order: right / forward / above the top plate. Exploded offsets are display-only.
MODULES={
 'pack':('01 Battery', (0,25,1), (0,0,9)),
 'display':('02 Rear TFT', (-18,-6,33), (0,-45,7)),
 'power':('03 Power distribution', (56,-4,24), (36,-23,12)),
 'reg':('04 DC converters', (-8,25,41.65), (0,0,54)),
 'control':('05 Controller', (9,67,0), (0,16,20)),
 'keys':('06 Eight buttons', (-55.5,29,41), (-37,0,18)),
 'monitor':('07 Small LCD', (-31.5,56,45), (-15,22,50)),
 'io':('08 Signal hub', (22,59,20), (23,17,44)),
 'cables':('09 Harness schematic', (0,0,0), (0,0,0))
}
PACK=(96,41,38)
LCD=(100,60)
PCB=(65,32)
COLORS=dict(pcb='1b2532',resin='192028',tape='292e3b',steel='bbc6d2',edge='75899a',foil='8b9aac',
            red='c6162e',cherry='ef3640',green='008863',teal='1e908a',blue='1a4e9a',dark='0c1420',
            cyan='198fc8',black='10151d',yellow='ffb20b',copper='b6763e',gold='deac54',gray='667281',
            white='e6e8e5',screen='132336',rim='e1e6e1',purple='7141a8',orange='f97821',brown='7e4d34')
P=gp_Pnt
X,Y,Z=(1,0,0),(0,1,0),(0,0,1)
parts=defaultdict(list)
def shapes(s,typ):
    e=TopExp_Explorer(s,typ)
    while e.More():
        yield e.Current()
        e.Next()
def compound(seq):
    b=BRep_Builder(); out=TopoDS_Compound(); b.MakeCompound(out)
    for shape in seq:b.Add(out,shape)
    return out
def pose(s,xyz,rx=0,rz=0):
    for axis,angle in ((X,rx),(Z,rz)):
        if angle:
            t=gp_Trsf();t.SetRotation(gp_Ax1(P(),gp_Dir(*axis)),math.radians(angle))
            s=BRepBuilderAPI_Transform(s,t,True).Shape()
    if any(xyz):
        t=gp_Trsf();t.SetTranslation(gp_Vec(*xyz));s=s.Moved(TopLoc_Location(t))
    return s
def box(x,y,z,a,b,c,r=0,axis=Z):
    s=BRepPrimAPI_MakeBox(P(x-a/2,y-b/2,z-c/2),a,b,c).Shape()
    if not r:return s
    f=BRepFilletAPI_MakeFillet(s)
    for e in shapes(s,TopAbs_EDGE):
        e=TopoDS.Edge_s(e)
        # Select the four parallel edges to round only the plan view of the part.
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        d=BRepAdaptor_Curve(e).Line().Direction()
        if abs(d.Dot(gp_Dir(*axis)))>.999:f.Add(r,e)
    return f.Shape()
def cyl(x,y,z,r,h,axis=Z):
    p=P(x-axis[0]*h/2,y-axis[1]*h/2,z-axis[2]*h/2)
    return BRepPrimAPI_MakeCylinder(gp_Ax2(p,gp_Dir(*axis)),r,h).Shape()
def drill(s,*bits):
    return BRepAlgoAPI_Cut(s,compound(bits)).Shape()
def prism(x,y,z,r,length,n=6):
    poly=BRepBuilderAPI_MakePolygon()
    for i in range(n):
        t=math.tau*i/n;poly.Add(P(x+r*math.sin(t),y+r*math.cos(t),z-length/2))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(),gp_Vec(0,0,length)).Shape()
def put(key,title,color,*ss):
    assert color in COLORS and key in MODULES and ss
    for s in ss:
        if s.IsNull() or not BRepCheck_Analyzer(s).IsValid() or not any(True for _ in shapes(s,TopAbs_SOLID)):
            raise ValueError((key,title,'invalid CAD solid'))
    parts[key].append((title,color,compound(ss)))
def curve(pts,r):
    pts=[P(*p) for p in pts]
    a=TColgp_HArray1OfPnt(1,len(pts))
    for j,p in enumerate(pts):a.SetValue(j+1,p)
    interp=GeomAPI_Interpolate(a,False,1e-6);interp.Perform()
    c=interp.Curve();t=gp_Vec();s=P();c.D1(c.FirstParameter(),s,t)
    spine=BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire()
    disk=GC_MakeCircle(gp_Ax2(s,gp_Dir(t)),r).Value()
    face=BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(disk).Edge()).Wire()).Face()
    return BRepOffsetAPI_MakePipe(spine,face).Shape()

# Battery and two black retaining bands across the pack.
def pack():
    w,d,h=PACK
    put('pack','Top padding','tape',box(-6,0,-.5,62,d-4,1,2))
    put('pack','Heat shrink','resin',box(0,0,h/2,w,d,h,3.6,X))
    put('pack','Foil end covers','foil',*[box(i*(w/2+.2),0,h/2,.4,d-1,h-1,3.1,X) for i in (-1,1)])
    put('pack','Label','white',box(-6,0,h+.13,61,30,.26,1))
    put('pack','Cell print','gray',*[box(11.5,-10+2*i,h+.31,23-i%3*3,.34,.08) for i in range(10)])
    for i,x in enumerate((-42,30)):
        put('pack','Retainer '+str(i+1),'tape',drill(box(x,0,h/2,9,d+1.8,h+1.8,4.5,X),
             box(x,0,h/2,11,d+.08,h+.08,3.64,X)))
    put('pack','Nose cushions','black',*[box(x,-23,2,10,4.8,5,1) for x in (-30,18)])
# The display faces the observer (-Y). Glass is dark, as seen in the unpowered photographs.
def display():
    w,h=LCD
    xy=[(i*(w/2-3.0),j*(h/2-3.0)) for i in (-1,1) for j in (-1,1)]
    board=drill(box(0,0,0,w,1.6,h,1.6,Y),*[cyl(x,0,z,1.56,4,Y) for x,z in xy])
    put('display','Red FR4 board','red',board)
    put('display','Mount eyelets','gold',*[drill(cyl(x,-.84,z,2.15,.08,Y),cyl(x,-.84,z,1.6,.4,Y)) for x,z in xy])
    put('display','Silver LCD carrier','steel',box(0,-2.25,0,89,2.9,57.4,.8,Y))
    put('display','Mask','black',box(0,-4,0,87.8,.6,56,.6,Y))
    put('display','480x320 TFT window','screen',box(0,-4.42,0,84.8,.24,53.2,.45,Y))
    put('display','Side contacts','gold',*[box(47,-.89,-15+2.54*i,1.6,.18,1.42) for i in range(13)])
    put('display','Header','resin',box(46,2.15,0,3.2,2.7,35))
    put('display','FPC','copper',box(-44.85,-1.5,0,.7,1.4,23))
    put('display','Rear pads','tape',*[box(x,4.85,0,7,8.1,51,.8,Y) for x in (-23,28)])
    put('display','Tape over edge','tape',box(-49,-2.31,1,6,3.0,28,.9,Y))
# Right hand distribution PCB. Three keyed connectors across the bottom and a raised switch.
def power():
    holes=[(i*18,j*14) for i in [-1,1] for j in [-1,1]]
    put('power','Distribution PCB','pcb',drill(box(0,0,0,42,2,34,2,Y),*[cyl(x,0,z,1.5,4,Y) for x,z in holes]))
    put('power','Mount collars','gold',*[drill(cyl(x,-1.1,z,2.25,.2,Y),cyl(x,-1.1,z,1.51,1,Y)) for x,z in holes])
    put('power','Switch block','black',box(0,-5,7,21,8,13,1.5,Y))
    put('power','Toggle inset','resin',box(0,-10,7,14,2,11,1,Y))
    put('power','Switch marking','white',cyl(0,-11.08,7,3.35,.16,Y))
    put('power','End contacts','gold',*[cyl(x,-5,13.68,1.3,.35) for x in (-3.3,3.3)])
    put('power','Signal sockets','white',*[box(x,-3,5,4,4,7,.6,Y) for x in (-17,17)])
    put('power','Branch housings','yellow',*[box(x,-6,-8.1,w,10,8.2,1.25,Y) for x,w in [(-13,9),(0,14),(13,9)]])
    put('power','Connector inserts','dark',*[cyl(x+u,-11.15,-8.1,r,.3,Y) for x,u,r in
        [(-13,-1.9,1.46),(-13,1.9,1.46),(0,-3,2.4),(0,3,2.4),(13,-1.9,1.46),(13,1.9,1.46)]])
    put('power','Rear carrier','resin',box(2,4,0,41,6,21,1.6,Y))
    put('power','Connection lugs','steel',*[box(14,8,z,14,2,3) for z in (-6,6)])
# Converter components including trim screws, fins, can capacitors and screw terminals.
def converters():
    w,d=PCB
    put('reg','Regulator carrier','pcb',drill(box(0,0,0,w,d,1.6,1.7),*[cyl(i*29.5,j*13,0,1.4,4) for i in (-1,1) for j in (-1,1)]))
    put('reg','Lower insulator','resin',box(0,0,-1.55,57,29,1.5,1))
    put('reg','Power packages','black',*[box(x,-9,2.25,10,8,2.9,.45) for x in [-22,-8,6,20]])
    put('reg','Heat spreaders','edge',*[box(x,-9,4.2,10,8,1) for x in [-22,-8,6,20]])
    put('reg','Cooling fins','resin',*[box(x+k*1.74,-9,7.1,1.03,8,4.8) for x in [-22,-8,6,20] for k in range(-2,3)])
    put('reg','Chokes','gray',*[box(x,.25,3.55,6.0,6.0,5.5,.75) for x in (-17,-3,10.75,23.75)])
    put('reg','Capacitor cans','black',*[cyl(x,y,5,3.06,8.4) for x,y in [(-24,.5),(-10,.5),(4,.5),(17.1,.5),(-14,10),(-5,10),(12,10)]])
    put('reg','Aluminium lids','steel',*[cyl(x,y,9.27,2.97,.14) for x,y in [(-24,.5),(-10,.5),(4,.5),(17.1,.5),(-14,10),(-5,10),(12,10)]])
    put('reg','Trimmers','blue',*[box(x,10,3.8,6.4,6,6,.4) for x in (-22,3.7,21)])
    put('reg','Trim screws','gold',*[cyl(x,10,7,1.22,.4) for x in (-22,3.7,21)])
    put('reg','Button frame','white',box(26.7,-9,4.5,2.35,6,7.4))
    put('reg','Blue pushbutton','cyan',box(26.7,-9,9,2.2,3.4,1.6))
    put('reg','Red terminal','red',box(29,-1,5.8,4.1,9,10,.55))
    put('reg','Terminal screws','steel',*[cyl(29,y,10.94,1.5,.28) for y in (-3.2,1.2)])
def logic():
    # Controller and daughterboard. The PCB outlines are envelopes, not PCB drill templates.
    holes=[(x,y) for x in [-34,34] for y in [-16,16]]
    put('control','Main PCB','pcb',drill(box(0,0,6,74,39,1.6,2),*[cyl(x,y,6,1.45,5) for x,y in holes]))
    put('control','Lower pillars','gold',*[prism(x,y,2.6,2.7,5.2) for x,y in holes])
    put('control','Pillar caps','steel',*[cyl(x,y,7.45,2.1,1.3) for x,y in holes])
    put('control','Daughter board','green',box(-10,0,9.3,33,22,1.4,1.1))
    put('control','MCU package','black',pose(box(0,0,11,12,12,2,.45),(-9,0,0),rz=45))
    put('control','Clock','steel',box(-20,-1,11.2,4.8,9,2.4,1.8))
    put('control','USB shell','steel',box(32,4,9.5,10,9,5.4,1,X))
    put('control','USB insert','dark',box(37.14,4,9.45,.26,7,3.6,.7,X))
    put('control','Pin banks','yellow',*[box(-1,y,8.2,59,2.45,2.8) for y in (-15,15)])
    put('control','IO pins','gold',*[box(-29+2.54*i,y,11.82,.54,.54,4.44) for i in range(23) for y in (-15,15)])
    put('control','Jumper rows','resin',*[box(14,y,9.5,12,4,5.4) for y in (-7,1,8)])
    put('control','Indicator','cherry',box(24,-8,7.57,2,3,1.54))
    put('control','Key','blue',box(24,8,8.2,4,5,2.8))
    put('io','Signal board','pcb',box(0,0,0,48,22,1.6,1.8))
    put('io','Insulating spacers','resin',*[box(x,-7,-3.38,6,4,5.16) for x in (-16,9)])
    for y,n in [(-4,5),(5,5)]:
        put('io','White headers','white',*[drill(box(x,y,4.55,8,6.2,7.5,.48),
             box(x,y,6,6.55,4.9,7.4,.25)) for x in (-17.6,-8.8,0,8.8,17.6)])
        put('io','Header pins','gold',*[box(x+k*1.85,y,5,.45,.45,5.4) for x in (-17.6,-8.8,0,8.8,17.6) for k in (-1.5,-.5,.5,1.5)])
    put('io','Cable plugs','white',*[box(x,y,9.3,6.9,5.1,2) for x,y in [(-17.6,-4),(0,5),(17.6,5),(-8.8,5),(8.8,-4)]])
    put('monitor','Small display board','blue',box(0,0,0,32,25,1.45,1.4))
    put('monitor','Dark bezel','black',box(0,0,1.6,29,21,1.75,1.1))
    put('monitor','Small display glass','screen',box(0,0,2.67,26.5,17.5,.39,.55))
    put('monitor','Header','resin',box(0,10,-2.24,24,2.6,3.03))
    put('monitor','Pads','gold',*[cyl(x,11.45,.78,.58,.11) for x in range(-10,11,2)])
    put('monitor','Display mount','black',box(0,-7,-4.85,28,4,8.25,.55))
    # 8 button bar along the left flank. Axis points outwards toward -X.
    put('keys','Keypad PCB','blue',box(0,0,0,1.6,66,17,1,X))
    palette=['red','yellow','white','black','red','yellow','white','black']
    for i,color in enumerate(palette):
        y=26.25-i*7.5
        put('keys','K%d body'%(i+1),'resin',box(-2.0,y,0,2.4,6.22,6.15,.55,X))
        put('keys','K%d cover'%(i+1),'steel',box(-3.36,y,0,.32,5.8,5.8,.4,X))
        put('keys','K%d cap'%(i+1),color,cyl(-4.36,y,0,1.84,1.68,X))
        put('keys','K%d corner rivets'%(i+1),'black',*[cyl(-3.6,y+d,z,.39,.16,X) for d in (-2.21,2.21) for z in (-2.21,2.21)])
    put('keys','Keypad header','resin',box(3.55,11,2.5,5.5,26,3))
    put('keys','PWR','green',box(-1.1,-25,6,.6,3,1.5))
    put('keys','Retaining tape','tape',box(-6,2.5,1,1.05,13,21,1.8,X),box(-2.2,2.5,11,6.5,13,1))
    put('keys','Side pad','black',box(3.62,-12,-4,5.64,18,7,1,X))
def leads():
    # Routing follows the visible portions of the photographs only.
    # The endpoints deliberately do not encode a pinout.
    def wire(title,clr,pts,r=.84):put('cables',title,clr,curve(pts,r))
    rainbow=('red','white','purple','brown','orange','yellow','green','blue')
    for i,col in enumerate(rainbow):
        u=(i-3.5)*1.53
        wire('TFT ribbon %d'%(i+1),col,[(27,0,30+u),(30,-12,28+u),(25,-17,19+u),
             (13,-18,10+u),(6,-18,5+u),(3,-19,1+u),(6,-21,-1+u),(19,-23,5+u),
             (35,-21,17+u),(47,-17,34+u),(57,-4,49+u),(57,20,52+u),(48,44,39+u),(40+u,64,30)],.70)
    for i,col in enumerate(('yellow','orange','red','white','blue','green','purple','black')):
        u=(i-3.5)*1.42
        wire('Keypad loom %d'%(i+1),col,[(-49,36+u,44),(-42,36+u,58),(-28,34+u,68),
              (-11,36+u,73),(6,41+u,68),(14,51+u,52),(14+u,56,30)],.65)
    for i,col in enumerate(('red','white','blue','green')):
        u=i*1.8
        wire('Upper loom %d'%(i+1),col,[(22+u,64,30),(28+u,72,48),(48+u,84,55),
             (66+u,76,44),(69+u,55,17),(68+u,31,7)],.78)
    for i,col in enumerate(('red','black')):
        u=5*i
        wire('Battery pair '+col,col,[(48,16+u,26),(64,20+u,34),(83,14+u,43),(91,0,36+u),
             (89,-12,17+u),(76,-21,6+u),(64,-22,6+u),(53+6*i,-21,12),(53+6*i,-15.5,15)],1.85)
        wire('XT lead '+col,col,[(49,35,16+u),(57,30,18+u),(66,19,26+u),(70,4,37+u),(73,-5,42+u)],1.62)
    # Loose yellow plug above the power distribution board.
    xt=box(73,-12,44.5,8.6,14,14,1.35,Y)
    put('cables','XT two-pole shell','yellow',drill(xt,*[cyl(73,-16,z,2.45,9,Y) for z in (41.5,47.5)]))
    put('cables','XT sockets','gold',*[drill(cyl(73,-15.3,z,2.34,6.7,Y),cyl(73,-15.3,z,1.89,8,Y)) for z in (41.5,47.5)])
    wire('Purple service loop','purple',[(41,63,29),(39,40,55),(30,21,73),(26,2,72),
         (25,-16,64),(34,-19,56),(45,-15,57),(58,0,71),(63,24,77)],.64)
    wire('Black return','black',[(69,-15.5,15),(81,-20,18),(99,-15,10),(102,0,-10),
         (92,6,-22),(80,-12,-28),(57,-19,-22),(33,-19,-13)],1.4)
    wire('Side signal','red',[(-52,12,35),(-65,1,39),(-74,-12,34),(-72,-12,15),(-55,0,4)],.88)
    wire('Antenna wire','yellow',[(-24,72,12),(-29,64,37),(-31,44,58),(-30,28,62),(-37,31,58)],.7)

def modules():
    for construct in (pack,display,power,converters,logic,leads):construct()
    for key,g in parts.items():
        xyz=MODULES[key][1]
        for i,(title,col,shape) in enumerate(g):
            g[i]=(title,col,pose(shape,xyz))

def fusion_frame():
    # Transform to the original active Fusion model, expressed in millimetres.
    sn=.007546709
    cs=math.sqrt(1-sn*sn)
    tr=gp_Trsf()
    tr.SetValues(-cs,-sn,0,-51.8925+50*cs+150*sn, 0,0,1,80.3213,
                 -sn,cs,0,43.4162+50*sn-150*cs)
    return TopLoc_Location(tr)

def export_step(filename='GC_Rear.step',assembly_name='GC Rear TX - photo reconstruction',frame=None):
    if frame is None:frame=fusion_frame()
    doc=TDocStd_Document(Str('MDTV-XCAF'))
    st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct=XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    assembly=st.NewShape()
    TDataStd_Name.Set_s(assembly,Str(assembly_name))
    for key,(label,anchor,offset) in MODULES.items():
        group=st.NewShape()
        TDataStd_Name.Set_s(group,Str(label))
        for n,cl,s in parts[key]:
            part=st.AddShape(s,False)
            TDataStd_Name.Set_s(part,Str(n))
            rgb=bytes.fromhex(COLORS[cl])
            color=Quantity_Color(*(b/255 for b in rgb),Quantity_TOC_sRGB)
            ct.SetColor(part,color,XCAFDoc_ColorGen)
            ct.SetColor(part,color,XCAFDoc_ColorSurf)
            TDataStd_Name.Set_s(st.AddComponent(group,part,TopLoc_Location()),Str(n))
        TDataStd_Name.Set_s(st.AddComponent(assembly,group,frame),Str(label))
    st.UpdateAssemblies()
    writer=STEPCAFControl_Writer()
    writer.SetColorMode(True);writer.SetNameMode(True)
    assert writer.Transfer(doc,STEPControl_AsIs)
    assert writer.Write(str(ROOT/filename))==IFSelect_RetDone

def export_view(asset='rear', to_view=lambda x,y,z:(-x,z+80.3213,y-156.5)):
    buf=bytearray();index=[]
    for key,entries in parts.items():
        by_color=defaultdict(list)
        for title,col,s in entries:by_color[col].append(s)
        for cl,objects in by_color.items():
            obj=compound(objects)
            BRepMesh_IncrementalMesh(obj,.115,False,.40,True)
            pts=[]; tris=[]
            for f in shapes(obj,TopAbs_FACE):
                loc=TopLoc_Location()
                tri=BRep_Tool.Triangulation_s(TopoDS.Face_s(f),loc)
                if tri is None:raise ValueError((key,cl))
                rev=f.Orientation()==TopAbs_REVERSED
                tr=loc.Transformation()
                base=len(pts)-1
                for i in range(1,tri.NbNodes()+1):
                    x,y,z=tri.Node(i).Transformed(tr).Coord()
                    pts.append(to_view(x,y,z))
                for i in range(1,tri.NbTriangles()+1):
                    a,b,c=tri.Triangle(i).Get()
                    if rev:b,c=c,b
                    tris.append((a+base,b+base,c+base))
            assert len(pts)<65536
            for p in pts:buf.extend(struct.pack('<3h',*(round(q*64) for q in p)))
            for t in tris:buf.extend(struct.pack('<3H',*t))
            index.append([key,cl,len(pts),len(tris)])
    data=dict(parts=index,colors=COLORS,explode={k:[-x,z,y] for k,(_,__,(x,y,z)) in MODULES.items()},
              mesh=base64.b64encode(gzip.compress(buf,compresslevel=7,mtime=0)).decode())
    (ROOT.parent/'sim'/(asset+'.js')).write_text('// Generated CAD mesh, int16 / 64 mm.\nwindow.'+asset+'Assembly='+json.dumps(data,separators=(',',':'))+';\n',encoding='utf8')
    print('modules',len(parts),'triangles',sum(x[3] for x in index))

if __name__=='__main__':
    modules()
    export_step()
    export_view()
