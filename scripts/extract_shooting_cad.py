#!/usr/bin/env python3
"""Measure FIRST's BIOBUZZ STEP for the shooting map.

Requires cadquery-ocp-novtk (only for this optional CAD refresh). The checked-in
measurements let the viewer and calibration export run without a CAD library.
"""
import argparse
import hashlib
import json
from pathlib import Path

OUTPUT = Path(__file__).resolve().parents[1] / "visualizations/shooting/cad-measurements.json"


def parts(step, inspect_shape=None):
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    try:
        from OCP.collections import Sequence_TDF_Label
    except ImportError:  # OpenCascade 7.x uses the original generated name.
        from OCP.TDF import TDF_LabelSequence as Sequence_TDF_Label
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TopLoc import TopLoc_Location
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_VERTEX
    from OCP.BRep import BRep_Tool
    from OCP.TopoDS import TopoDS

    def name(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ""

    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(str(step))
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    if not reader.Transfer(doc):
        raise ValueError("Could not read STEP assemblies")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    result = []

    def visit(label, parent, path):
        location = parent.Multiplied(tool.GetLocation_s(label))
        ref = TDF_Label()
        if tool.IsReference_s(label):
            tool.GetReferredShape_s(label, ref)
        else:
            ref = label
        part_name = name(ref) or name(label)
        path = path + [part_name]
        if tool.IsAssembly_s(ref):
            children = Sequence_TDF_Label()
            tool.GetComponents_s(ref, children)
            for i in range(1, children.Length() + 1):
                visit(children.Value(i), location, path)
            return
        shape = tool.GetShape_s(ref).Moved(location)
        box = Bnd_Box()
        BRepBndLib.Add_s(shape, box)
        lo, hi = box.CornerMin(), box.CornerMax()
        record = dict(name=part_name, path=path,
                      bbox=[v / 25.4 for v in (lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z())],
                      transform=[[location.Transformation().Value(i, j) for j in range(1, 5)]
                                 for i in range(1, 4)])
        if "April Tag" in part_name:
            vertices = []
            explorer = TopExp_Explorer(shape, TopAbs_VERTEX)
            while explorer.More():
                vertex = getattr(TopoDS, "Vertex", None) or TopoDS.Vertex_s
                point = BRep_Tool.Pnt_s(vertex(explorer.Current()))
                vertices.append([point.X() / 25.4, point.Y() / 25.4, point.Z() / 25.4])
                explorer.Next()
            record["vertices"] = vertices
        if inspect_shape:
            inspect_shape(record, shape)
        result.append(record)

    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), TopLoc_Location(), [])
    return result


def measure(records, step):
    # Measured inner perimeter extrusion faces; CAD Y is vertical.
    half = 70.674
    point = lambda v: [v[0] + half, half - v[2], v[1]]
    vector = lambda v: [v[0], -v[2], v[1]]
    targets, outlines = [], []
    for r in records:
        n, box = r["name"], r["bbox"]
        if "April Tag" in n:
            axes = [[row[i] for row in r["transform"]] for i in range(3)]
            # Oriented bounding-box center, independent of duplicate CAD vertices.
            local = [[sum(a*b for a,b in zip(v,axis)) for axis in axes] for v in r["vertices"]]
            mid = [(min(v[i] for v in local)+max(v[i] for v in local))/2 for i in range(3)]
            center = [sum(mid[i]*axes[i][j] for i in range(3)) for j in range(3)]
            tag_x, tag_y = [[-v for v in axes[0]], axes[1]]
            tag_z = [tag_x[1]*tag_y[2]-tag_x[2]*tag_y[1],
                     tag_x[2]*tag_y[0]-tag_x[0]*tag_y[2],
                     tag_x[0]*tag_y[1]-tag_x[1]*tag_y[0]]
            # SDK 12.0 getBioBuzzCluster: member centers (x,7.1874,-5.622).
            goal = [center[i]-7.1874*tag_y[i]+5.622*tag_z[i] for i in range(3)]
            alliance = "blue" if "Blue" in n else "red"
            side = "audience" if "Audience" in n else "scoring"
            raised = (alliance,side) in (("red","audience"),("blue","scoring"))
            targets.append(dict(key=f"{alliance}-{side}", alliance=alliance,
                label=f"{alliance.upper()} {side.upper()}", side=-1 if side=="audience" else 1,
                mirrored=(alliance,side) in (("red","audience"),("blue","scoring")),
                raised=raised, goal=point(goal), decal=point(center),
                axes=[vector(tag_x),vector(tag_y),vector(tag_z)],
                front=vector([-v for v in tag_z]), cadPart=n))
        if any(s in n for s in ("A-Frame Leg", "Frame Foot", "A-Frame Top Bar", "Flower Backstop")):
            outlines.append(dict(name=n, bounds=[box[0]+half,half-box[5],box[3]+half,half-box[2]],
                                 height=[box[1],box[4]]))
    if len(targets) != 4:
        raise ValueError("Expected four BIOBUZZ goal decals; review this CAD adapter")
    # Lowered decals are shown only as markers. Their printed orientation has
    # not been verified, so the model never evaluates them as scoring targets.
    return dict(fieldSize=2*half, units="inches", targets=targets, outlines=outlines,
        source=dict(onshape="https://cad.onshape.com/documents/a355e772e3d24813de7852ee/w/f106353168f1f92100b81259/e/95d1e1e442b4138cccaf2d73",
                    step="https://ftc-resources.firstinspires.org/ftc/field/field-cad-step",
                    sha256=hashlib.sha256(step.read_bytes()).hexdigest(), version="26-27.2",
                    coordinateTransform="field=(CAD.X+70.674,70.674-CAD.Z,CAD.Y)",
                    clusterMemberMean=[0,7.1874,-5.622], sdk="Vision 12.0.0"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--parts-json", type=Path, help="Reuse an extracted part inventory")
    args = parser.parse_args()
    inventory = json.loads(args.parts_json.read_text()) if args.parts_json else parts(args.step)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    # Stable precision across OpenCascade builds and cached inventories.
    result = measure(inventory,args.step)
    def rounded(v):
        if isinstance(v,float): return round(v,5)
        if isinstance(v,list): return [rounded(x) for x in v]
        if isinstance(v,dict): return {k:rounded(x) for k,x in v.items()}
        return v
    OUTPUT.write_text(json.dumps(rounded(result),indent=2)+"\n")
    print(OUTPUT)
