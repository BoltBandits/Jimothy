#!/usr/bin/env python3
"""Extract the raised red CELL's actual inner rim and a center side section.

Optional CAD refresh, using the same STEP and OCP dependency as
extract_shooting_cad.py. The browser uses the small generated JS file only.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

from extract_shooting_cad import parts


def extract(step):
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
    from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Line
    from OCP.TopAbs import TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pln, gp_Pnt, gp_Dir

    cast = lambda name, value: (getattr(TopoDS, name, None) or getattr(TopoDS, name + "_s"))(value)
    point = lambda p: [p.X()/25.4 + 70.674, 70.674-p.Z()/25.4, p.Y()/25.4]
    normal = [0, -math.sqrt(3)/2, .5]
    up = [0, .5, math.sqrt(3)/2]
    dot = lambda a, b: sum(x*y for x, y in zip(a, b))
    candidates, profiles = [], []
    center_x = 57.932359015075

    def curve(edge):
        c = BRepAdaptor_Curve(edge)
        a, b = c.FirstParameter(), c.LastParameter()
        count = 1 if c.GetType() == GeomAbs_Line else 12
        values = [a+(b-a)*i/count for i in range(count+1)]
        if edge.Orientation() == TopAbs_REVERSED:
            values.reverse()
        return [point(c.Value(v)) for v in values]

    def wire_points(wire):
        result = []
        explorer = BRepTools_WireExplorer(wire)
        while explorer.More():
            result.extend(curve(explorer.Current())[:-1])
            explorer.Next()
        return result

    def area(points):
        projected = [[p[0], dot(p, up)] for p in points]
        return abs(sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(projected, projected[1:]+projected[:1]))/2)

    def inspect(record, shape):
        if not any("Red Hive" in p for p in record["path"]):
            return
        name = record["name"]
        if not any(s in name for s in ("Goal Rib", "Hive Goal", "Basket Base Tube", "Goal Pivot Bracket")):
            return
        # The two pivot brackets flank the center plane; project their own mid-sections.
        section_x = (record["bbox"][0]+record["bbox"][3])/2 if "Pivot Bracket" in name else center_x-70.674
        section = BRepAlgoAPI_Section(shape, gp_Pln(gp_Pnt(section_x*25.4, 0, 0), gp_Dir(1, 0, 0)), False)
        section.Build()
        lines = []
        if section.IsDone():
            edges = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
            while edges.More():
                lines.append(curve(cast("Edge", edges.Current())))
                edges.Next()
        if lines:
            profiles.append(dict(name=name, raised=any("Red Cell (Audience)" in p for p in record["path"]), lines=lines))
        if "Goal Rib" not in name or not any("Red Cell (Audience)" in p for p in record["path"]):
            return
        faces = TopExp_Explorer(shape, TopAbs_FACE)
        while faces.More():
            face = cast("Face", faces.Current())
            surface = BRepAdaptor_Surface(face)
            if surface.GetType() == GeomAbs_Plane:
                direction = surface.Plane().Axis().Direction()
                field_normal = [direction.X(), -direction.Z(), direction.Y()]
                if abs(dot(field_normal, normal)) > .999999:
                    outer = BRepTools.OuterWire_s(face)
                    wires = TopExp_Explorer(face, TopAbs_WIRE)
                    while wires.More():
                        wire = cast("Wire", wires.Current())
                        points = wire_points(wire)
                        if not wire.IsSame(outer) and area(points) > 150:
                            candidates.append(dict(plane=dot(points[0], normal), polygon=points, area=area(points)))
                        wires.Next()
            faces.Next()

    parts(step, inspect)
    if len(candidates) < 2:
        raise ValueError("Could not identify both planar faces of the raised CELL's inner rim")
    candidates.sort(key=lambda c: c["plane"], reverse=True)
    # The forward rib has two faces. The other rib is the CELL's closed back.
    front = candidates[0]
    back = next(c for c in candidates[1:] if front["plane"]-c["plane"] > .01)
    thickness = front["plane"]-back["plane"]
    if not .05 < thickness < 1.1:
        raise ValueError(f"Unexpected front rim thickness: {thickness}")
    return dict(
        units="inches", target="red-audience", centerX=center_x,
        normal=normal, up=up, rimFront=front["polygon"], rimBack=back["polygon"],
        rimThickness=thickness, profiles=profiles,
        ballDiameter=3.6,
        source=dict(step="https://ftc-resources.firstinspires.org/ftc/field/field-cad-step",
                    sha256=hashlib.sha256(step.read_bytes()).hexdigest(), version="26-27.2",
                    manual="https://ftc-resources.firstinspires.org/ftc/archive/2027/game/manual-09",
                    ball="Larger NECTAR diameter; conservative aperture clearance for either standard ball size."))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    args = parser.parse_args()
    data = extract(args.step)
    def rounded(value):
        if isinstance(value, float): return round(value, 6)
        if isinstance(value, list): return [rounded(v) for v in value]
        if isinstance(value, dict): return {k: rounded(v) for k, v in value.items()}
        return value
    destination = Path(__file__).resolve().parents[1]/"visualizations/shooting/hive-side-geometry.js"
    destination.write_text("// Generated from the official STEP by scripts/extract_hive_side.py.\nwindow.HIVE_SIDE = "+json.dumps(rounded(data), separators=(",", ":"))+";\n")
    print(destination)
    print(f"Inner rim: {len(data['rimFront'])} points; thickness {data['rimThickness']:.4f} in; {len(data['profiles'])} side-section parts")
