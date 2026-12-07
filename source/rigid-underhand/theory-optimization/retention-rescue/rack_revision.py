"""Replacement rack candidate: existing guide, pitch and stroke unchanged.
Flank relief and radiused root for print-growth tolerance; NOT final pull-force acceptance.
"""
from pathlib import Path
import importlib.util,math
import cadquery as cq
P=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('old',P.parent/'rack_cad.py');old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
FLANK_RELIEF=.20
ROOT_FILLET=.35

def rack():
    pitch=4.5;rp=old.d.MOD*18/2;root=-rp-1.25*old.d.MOD;tip=-rp+old.d.MOD;half=pitch/4-.1-FLANK_RELIEF;t=math.tan(old.d.ALPHA)
    pts=[(-24,root),(-4,root)]
    for k in range(48):
        x=(k+.5)*pitch;pts.extend([(x-half-1.25*old.d.MOD*t,root),(x-half+old.d.MOD*t,tip),(x+half-old.d.MOD*t,tip),(x+half+1.25*old.d.MOD*t,root)])
    e=48*pitch;neck=35
    pts.extend([(e+4,root),(e+4+neck,root),(e+11+neck,0),(e+32+neck,0),(e+36+neck,-4),(e+36+neck,-24),(e+32+neck,-28),(e+11+neck,-28),(e+4+neck,-rp-6),(-24,-rp-6)])
    wire=cq.Workplane('XY').polyline(pts).close().val();face=cq.Face.makeFromWires(wire)
    roots=[v for v in face.Vertices() if abs(v.Center().y-root)<1e-6 and 0<v.Center().x<216]
    face=face.fillet2D(ROOT_FILLET,roots)
    shape=cq.Solid.extrudeLinear(face.outerWire(),[],cq.Vector(0,0,8)).translate((0,0,4)).mirror('YZ')
    assert shape.isValid() and len(shape.Solids())==1
    return shape
if __name__=='__main__':
    O=P/'rack-candidate';O.mkdir(exist_ok=True);s=rack()
    cq.exporters.export(s,str(O/'rack-relieved.step'));cq.exporters.export(s,str(O/'rack-relieved.stl'))
    back=cq.importers.importStep(str(O/'rack-relieved.step')).val();assert back.isValid() and len(back.Solids())==1
    print('RACK_CANDIDATE',s.Volume(),'mm3; STEP reopened; root radius',ROOT_FILLET,'flank relief',FLANK_RELIEF)
