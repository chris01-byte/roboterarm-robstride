#!/usr/bin/env python3
"""Measure the arm STEP file and export the data the arm model is built from.

Reads the STEP export of the arm, assigns every solid to a link, measures the
six joint axes from the cylindrical faces of the motors, measures grasp point,
finger tips, pad gap, camera glass and mount plate, and writes

  <out>/cad_reference.json   all measured values, file coordinates, mm
  <out>/link_<n>.npz         tessellated solids per link (file coordinates, mm)

Needs cadquery-ocp and numpy. It only reads the STEP file.

usage: python -I measure_step.py <arm.step> <out_dir>
"""
import json
import os
import sys
from collections import defaultdict

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.collections import Sequence_TDF_Label

LINKS = ['base', 'link1', 'link2', 'link3', 'link4', 'link5', 'gripper']
STRAY_MM = 150.0          # solids farther from the J1 axis than this are strays
DEFLECTION_MM = 0.2
ANGLE_RAD = 0.35
# parts that exist twice in arm CAD V1.0, the second copy is left out
KNOWN_COPIES = ('Komponente177',)


def load(path):
    """Return [(name path, located shape)] for every leaf part of the STEP file."""
    doc = TDocStd_Document(TCollection_ExtendedString('XmlOcaf'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    assert reader.ReadFile(path) == IFSelect_RetDone, 'cannot read ' + path
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    leaves = []

    def name(label):
        n = TDataStd_Name()
        return n.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), n) else '?'

    def walk(label, loc, names):
        nm = name(label)
        if tool.IsReference_s(label):
            ref = TDF_Label()
            tool.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(tool.GetLocation_s(label))
            label = ref
        names = names + [nm]
        if tool.IsAssembly_s(label):
            comps = Sequence_TDF_Label()
            tool.GetComponents_s(label, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc, names)
        else:
            leaves.append((names[1:], tool.GetShape_s(label).Moved(loc)))

    free = Sequence_TDF_Label()
    tool.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), [])
    return leaves


def link_of(path):
    """Link index of a part, by the component names of arm CAD V1.0."""
    top, leaf = path[0], path[-1]
    if top.startswith('Robstride02  J4:1') or top.startswith('J1 Motorhalter'):
        return 0
    if top.startswith('J1 & J2 Abst'):
        if leaf.startswith(('Komponente186', '50x65x7')):
            return 0
        if leaf.startswith('Komponente187'):
            return 1
        if leaf.startswith('Komponente189'):
            return 3
        return 2
    if top.startswith('J2 Motorhalter') or top.startswith('Robstride02 für J2'):
        return 1
    if top.startswith('J3 Motorhalter') or top.startswith('Robstride02  J4:3'):
        return 2
    if top.startswith('J4 Motorhalter') or top.startswith('Robstride02  J4:4'):
        return 3
    if top.startswith('J5 Motorhalter') or top.startswith('Robstride00 J5'):
        return 4
    if top.startswith('J6 Motorhalter') or top.startswith('Robstride00 J6'):
        return 5
    if top.startswith('Greifer85') or top.startswith('Komponente177'):
        return 6
    return -1


def tessellate(shape):
    BRepMesh_IncrementalMesh(shape, DEFLECTION_MM, False, ANGLE_RAD, True)
    verts, tris, off = [], [], 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            n = tri.NbNodes()
            for i in range(1, n + 1):
                p = tri.Node(i).Transformed(trsf)
                verts.append((p.X(), p.Y(), p.Z()))
            flip = face.Orientation().name == 'TopAbs_REVERSED'
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                tris.append((a - 1 + off, c - 1 + off, b - 1 + off) if flip else (a - 1 + off, b - 1 + off, c - 1 + off))
            off += n
        ex.Next()
    return np.array(verts, float).reshape(-1, 3), np.array(tris, np.int64).reshape(-1, 3)


def faces(shape):
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current())
        g = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, g)
        yield face, BRepAdaptor_Surface(face), g.Mass(), g.CentreOfMass()
        ex.Next()


def main_axis(shapes, min_radius=12.0):
    """Axis shared by the largest cylindrical area of the given shapes.

    Returns (point on the axis closest to the origin, unit direction, area, radius of the largest face).
    """
    groups = defaultdict(lambda: [0.0, 0.0])
    for shape in shapes:
        for _face, surf, area, _c in faces(shape):
            if surf.GetType() != GeomAbs_Cylinder:
                continue
            cyl = surf.Cylinder()
            if cyl.Radius() < min_radius:
                continue
            d = np.array([cyl.Axis().Direction().X(), cyl.Axis().Direction().Y(), cyl.Axis().Direction().Z()])
            p = np.array([cyl.Location().X(), cyl.Location().Y(), cyl.Location().Z()])
            k = int(np.argmax(np.abs(d)))
            if d[k] < 0:
                d = -d
            p = p - d * float(p @ d)
            key = (tuple(np.round(d, 4)), tuple(np.round(p, 2)))
            groups[key][0] += area
            groups[key][1] = max(groups[key][1], cyl.Radius())
    (d, p), (area, radius) = max(groups.items(), key=lambda kv: kv[1][0])
    return list(p), list(d), round(area, 1), round(radius, 3)


def main():
    step, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    items = []
    for path, shape in load(step):
        ex = TopExp_Explorer(shape, TopAbs_SOLID)
        while ex.More():
            solid = ex.Current()
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(solid, g)
            c = g.CentreOfMass()
            verts, tris = tessellate(solid)
            if len(verts):
                items.append(dict(path=path, solid=solid, link=link_of(path), vol=g.Mass(),
                                  com=np.array([c.X(), c.Y(), c.Z()]), V=verts, T=tris))
            ex.Next()

    # strays and exact duplicates are left out of the model
    seen, dropped = {}, []
    for it in items:
        ctr = it['V'].mean(0)
        key = (round(it['vol']), tuple(np.round(it['V'].min(0), 1)), tuple(np.round(it['V'].max(0), 1)))
        if abs(ctr[0]) > STRAY_MM or abs(ctr[1]) > STRAY_MM:
            it['skip'] = 'stray'
        elif it['path'][0].startswith(KNOWN_COPIES):
            it['skip'] = 'known copy'
        elif key in seen:
            it['skip'] = 'duplicate of ' + ' / '.join(seen[key][-2:])
        elif it['link'] < 0:
            it['skip'] = 'unassigned'
        else:
            it['skip'] = None
            seen[key] = it['path']
        if it['skip']:
            dropped.append([' / '.join(it['path'][-2:]), it['skip']])
    used = [it for it in items if not it['skip']]

    def sel(pred):
        return [it for it in used if pred(it)]

    def top(prefix):
        return sel(lambda it: it['path'][0].startswith(prefix))

    def bbox(group):
        V = np.vstack([it['V'] for it in group])
        return V.min(0), V.max(0)

    motors = {
        'j1': top('Robstride02  J4:1'),
        'j2': top('Robstride02 für J2'),
        'j3': top('Robstride02  J4:3'),
        'j4': top('Robstride02  J4:4'),
        'j5': top('Robstride00 J5'),
        'j6': top('Robstride00 J6'),
    }
    ref = {'unit': 'mm', 'frame': 'STEP file', 'source': step.split('/')[-1], 'joints': {}}
    for name, group in motors.items():
        p, d, area, radius = main_axis([it['solid'] for it in group])
        lo, hi = bbox(group)
        ref['joints'][name] = dict(point=[round(v, 3) for v in p], direction=[round(v, 5) for v in d],
                                   cyl_area=area, cyl_radius=radius,
                                   motor_bbox=[lo.round(2).tolist(), hi.round(2).tolist()])

    # gripper: pads, grasp point, finger tips
    pads = sel(lambda it: it['path'][-1].startswith('Greifpad'))
    plo, phi = bbox(pads)
    coms = sorted([it['com'] for it in pads], key=lambda c: tuple(c))
    jaw = coms[-1] - coms[0]
    k = int(np.argmax(np.abs(jaw)))
    spans = sorted((float(it['V'][:, k].min()), float(it['V'][:, k].max())) for it in pads)
    grip = sel(lambda it: it['link'] == 6)
    glo, ghi = bbox(grip)
    ref['gripper'] = dict(
        pads=len(pads),
        jaw_axis=[round(v, 4) for v in (jaw / np.linalg.norm(jaw))],
        pad_gap=round(spans[-1][0] - spans[0][1], 2),
        grasp_point=[round(float((plo[i] + phi[i]) / 2) if i != k else (spans[-1][0] + spans[0][1]) / 2, 3)
                     for i in range(3)],
        tip_z=round(float(glo[2]), 3),
        bbox=[glo.round(2).tolist(), ghi.round(2).tolist()],
    )

    # camera: front glass plane
    glass = sel(lambda it: it['path'][-1].startswith('Frontglas'))
    house = sel(lambda it: 'Orbbec' in ' '.join(it['path']) and it['path'][-1].startswith('Gehaeuse'))
    best = None
    for it in glass:
        for _face, surf, area, c in faces(it['solid']):
            if surf.GetType() == GeomAbs_Plane and (best is None or area > best[0]):
                n = surf.Plane().Axis().Direction()
                best = (area, np.array([n.X(), n.Y(), n.Z()]), np.array([c.X(), c.Y(), c.Z()]))
    gcom = np.mean([it['com'] for it in glass], axis=0)
    hcom = np.mean([it['com'] for it in house], axis=0)
    normal = best[1] if best[1] @ (gcom - hcom) > 0 else -best[1]
    clo, chi = bbox(sel(lambda it: 'Orbbec' in ' '.join(it['path'])))
    # outer glass face: the big plane farthest along the normal
    outer = max((float(np.array([c.X(), c.Y(), c.Z()]) @ normal), [c.X(), c.Y(), c.Z()])
                for it in glass for _f, surf, area, c in faces(it['solid'])
                if surf.GetType() == GeomAbs_Plane and area > 0.5 * best[0])
    ref['camera'] = dict(view_direction=[round(float(v), 5) for v in normal],
                         glass_center=[round(float(v), 3) for v in outer[1]],
                         housing_center=[round(float(v), 3) for v in hcom],
                         bbox=[clo.round(2).tolist(), chi.round(2).tolist()])

    plate = top('J1 Motorhalter')
    lo, hi = bbox(plate)
    ref['mount_plate'] = dict(bbox=[lo.round(2).tolist(), hi.round(2).tolist()])
    ref['links'] = {}
    for i, lname in enumerate(LINKS):
        group = sel(lambda it, i=i: it['link'] == i)
        lo, hi = bbox(group)
        ref['links'][lname] = dict(solids=len(group), volume_cm3=round(sum(it['vol'] for it in group) / 1000, 1),
                                   bbox=[lo.round(2).tolist(), hi.round(2).tolist()],
                                   triangles=int(sum(len(it['T']) for it in group)))
        np.savez_compressed(f'{out}/link_{i}.npz',
                            names=np.array([' / '.join(it['path']) for it in group]),
                            vol=np.array([it['vol'] for it in group]),
                            counts=np.array([[len(it['V']), len(it['T'])] for it in group]),
                            V=np.vstack([it['V'] for it in group]).astype(np.float32),
                            T=np.vstack([it['T'] for it in group]))
    ref['left_out'] = dropped
    json.dump(ref, open(out + '/cad_reference.json', 'w'), indent=1, ensure_ascii=False)
    print(json.dumps(ref, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
