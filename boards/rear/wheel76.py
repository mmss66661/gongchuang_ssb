"""Adapt the supplied Rev STEP to the photographed wheel. All units mm.
The source hub (solid 314) and its four screws are intentionally excluded.
No thread or fit specification is implied. See 车尾建模.md before changing parameters.
"""
from rear import *
from OCP.STEPControl import STEPControl_Reader
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
SHAFT_D=5.0
SHAFT_FLAT=.50
BORE_D=5.10
FLANGE_D=30.8
LOCK_Y=-10.7
LOCK_D=3.
PCD=24.
def ext(s):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b);return b.Get()
def socket(head,base,axis,rot):
    cut=pose(prism(0,0,0,1.45,2.1),base,rx=rot)
    if axis==X:
        tr=gp_Trsf();tr.SetRotation(gp_Ax1(P(*base),gp_Dir(*Y)),math.pi/2)
        cut=BRepBuilderAPI_Transform(cut,tr,True).Shape()
    return BRepAlgoAPI_Cut(head,cut).Shape()
def build():
    assert BORE_D>SHAFT_D and 0<SHAFT_FLAT<SHAFT_D/2
    MODULES.clear();parts.clear()
    MODULES.update({
       'rim':('01 REV side plates',(0,0,0),(0,0,0)),
       'roller':('02 REV rollers',(0,0,0),(0,0,0)),
       'axles':('03 REV bearings and spindles',(0,0,0),(0,0,0)),
       'flange':('04 Round bore flange',(0,0,0),(0,0,0)),
       'screws':('05 Four face screws',(0,0,0),(0,0,0)),
       'lock':('06 Two radial screws',(0,0,0),(0,0,0)),
       'dshaft':('07 Motor D shaft reference',(0,0,0),(0,0,0))})
    COLORS.update(tread='292d34',enamel='131a21',boss='212931')
    f=STEPControl_Reader()
    assert f.ReadFile(str(ROOT/'REV-45-1655.step'))==IFSelect_RetDone
    f.TransferRoots()
    ss=list(shapes(f.OneShape(),TopAbs_SOLID))
    assert len(ss)==319 and abs(ext(ss[314])[0]+13)<.01,'Source assembly changed'
    for i in [0,1]:put('rim','Cheek '+str(i+1),'enamel',ss[i])
    groups=defaultdict(list)
    for i,s in enumerate(ss[2:314],2):
        n=len(list(shapes(s,TopAbs_FACE)))
        bounds=ext(s);span=bounds[4]-bounds[1]
        if n==6 and span>30:groups['Rubber'].append(s)
        elif n==30:groups['Sleeve'].append(s)
        elif n==2:groups['Balls'].append(s)
        elif n==16 and span>30:groups['Spindle'].append(s)
        else:groups['Hardware'].append(s)
    assert len(groups['Rubber'])==8 and len(groups['Spindle'])==8
    for title,seq in groups.items():
        key='roller' if title in ('Rubber','Sleeve') else 'axles'
        put(key,title,'tread' if title=='Rubber' else 'enamel' if title=='Sleeve' else 'steel',*seq)
    # Native +Y is outboard. Original stamped plates meet at Y=0.
    flange=cyl(0,-2.95,0,FLANGE_D/2,3.5,Y)
    barrel=cyl(0,-10.7,0,10,12,Y)
    boss=cyl(0,.55,0,3.95,3.5,Y)
    hub=BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(flange,barrel).Shape(),boss).Shape()
    hub=drill(hub,cyl(0,-7,0,BORE_D/2,26,Y))
    pad=PCD/math.sqrt(8)
    face=[(x*pad,z*pad) for x in [-1,1] for z in [-1,1]]
    # PCD16 holes left free; use diagonal PCD24 holes from the supplied cheeks.
    hub=drill(hub,*[cyl(x,-2.95,z,1.6,4.5,Y) for x,z in face],
                  *[cyl(x,-2.95,z,1.45,4.5,Y) for x,z in [(8,0),(-8,0),(0,8),(0,-8)]])
    hub=drill(hub,cyl(7,LOCK_Y,0,LOCK_D/2+.05,12,X))
    hub=drill(hub,cyl(0,LOCK_Y,7,LOCK_D/2+.05,12,Z))
    put('flange','Black hub - round through bore','boss',hub)
    shaft=drill(cyl(0,-15,0,SHAFT_D/2,22,Y),box(0,-13,SHAFT_D/2-SHAFT_FLAT+2,9,20,4))
    put('dshaft','D section, single flat','steel',shaft)
    bolts=[]
    for x,z in face:
        bolts.extend([cyl(x,-1.75,z,1.49,5.9,Y),socket(cyl(x,2.57,z,2.75,2.74,Y),(x,3.9,z),Y,90)])
    put('screws','Diagonal hex socket heads','steel',*bolts)
    stops=[]
    for axis,tip in [(X,SHAFT_D/2),(Z,SHAFT_D/2-SHAFT_FLAT)]:
        def center(r):return (axis[0]*r,LOCK_Y,axis[2]*r)
        stops.extend([cyl(*center((tip+11.3)/2),LOCK_D/2,11.3-tip,axis),
                      socket(cyl(*center(12.75),2.75,2.9,axis),center(14.18),axis,0)])
    put('lock','Perpendicular locking screws','steel',*stops)
    for title,other in [('plates',compound(ss[:2])),('shaft',shaft),('bolts',compound(bolts)),('locks',compound(stops))]:
        hit=BRepAlgoAPI_Common(hub,other).Shape()
        gp=GProp_GProps();BRepGProp.VolumeProperties_s(hit,gp)
        print('hub interference',title,gp.Mass())
        assert abs(gp.Mass())<.001
    export_step('GC_Wheel76.step','GC 76 photo hub',TopLoc_Location())
    # Omit hidden bearing balls and inner sleeves only in the lightweight viewport.
    for k in ('roller','axles'):
        parts[k]=[s for s in parts[k] if s[0] not in ('Balls','Sleeve')]
    export_view('wheel76',lambda x,y,z:(y,x,-z))
if __name__=='__main__':build()
