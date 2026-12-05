#!/usr/bin/env python3
"""Check top-view boundary shots against major hive/frame solids in the STEP.

Requires the same optional OCP environment as extract_corner_sections.py.
Checks sphere clearance at 801 pre-entry samples, including the front-mouth
crossing. It does not model contacts or retention after entry.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

from extract_shooting_cad import parts

ROOT = Path(__file__).resolve().parents[1]
DESTINATION = ROOT / "visualizations/shooting/top-view-data.js"


def read_data():
    return json.loads(DESTINATION.read_text().split("window.TOP_SHOTS = ", 1)[1].rstrip(";\n"))


def check(step, position=None):
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.GeomAbs import GeomAbs_Line
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt

    data = read_data()
    if hashlib.sha256(step.read_bytes()).hexdigest() != data["source"]["sha256"]:
        raise ValueError("The STEP and aiming-window CAD hashes differ")
    solids, outlines = [], []

    def hull(points):
        points = sorted(set(tuple(p[:2]) for p in points))
        def cross(o, a, b):
            return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
        def half(seq):
            result = []
            for p in seq:
                while len(result) > 1 and cross(result[-2], result[-1], p) <= 0:
                    result.pop()
                result.append(p)
            return result
        return half(points)[:-1] + half(points[::-1])[:-1]

    def inspect(record, shape):
        hive = any("Red Hive" in p for p in record["path"])
        major_hive = hive and any(n in record["name"] for n in
                                  ("Goal Rib", "Hive Goal", "Basket Base Tube", "Goal Pivot Bracket", "Churro"))
        frame = any(n in record["name"] for n in ("A-Frame Leg", "Frame Foot", "A-Frame Top Bar"))
        if not (major_hive or frame):
            return
        box = record["bbox"]
        bounds = [box[0]+70.674, 70.674-box[5], box[1], box[3]+70.674, 70.674-box[2], box[4]]
        solids.append((record["name"], shape, bounds))
        if hive:
            points = []
            edges = TopExp_Explorer(shape, TopAbs_EDGE)
            while edges.More():
                curve = BRepAdaptor_Curve(TopoDS.Edge_s(edges.Current()))
                a, b = curve.FirstParameter(), curve.LastParameter()
                count = 1 if curve.GetType() == GeomAbs_Line else 16
                for i in range(count+1):
                    p = curve.Value(a+(b-a)*i/count)
                    points.append([p.X()/25.4+70.674, 70.674-p.Z()/25.4])
                edges.Next()
            outlines.append(dict(name=record["name"], raised=any("Red Cell (Audience)" in p for p in record["path"]), polygon=hull(points)))

    parts(step, inspect)
    print(f"Loaded {len(solids)} major hive/frame solids", flush=True)
    radius = 1.8
    checked_shots = {}
    for key, scenario in data["scenarios"].items():
        if position is not None and key != position:
            continue
        checks = {}
        for name in ["left", "right", "nominalShot", "hiveLeft", "hiveRight"]:
            record = scenario[name]
            shot, direction, release = record["shot"], record["direction"], record["release"]
            end = record["entryTravel"]
            shot_key = tuple(round(v, 10) for v in release+direction+[shot["k"], end])
            if shot_key in checked_shots:
                checks[name] = checked_shots[shot_key]
                print(key, name, "reused identical trajectory check", flush=True)
                continue
            minimum, first, queries = None, None, 0
            for i in range(801):
                s = end*i/800
                point = [release[0]+direction[0]*s, release[1]+direction[1]*s,
                         data["source"]["parameters"]["heightMeters"]/.0254 + s*math.tan(math.radians(data["source"]["parameters"]["angleDegrees"]))-shot["k"]*s*s]
                for part, shape, box in solids:
                    box_distance = math.sqrt(sum(max(box[j]-point[j], 0, point[j]-box[j+3])**2 for j in range(3)))
                    if box_distance > radius+.25:
                        continue
                    vertex = BRepBuilderAPI_MakeVertex(gp_Pnt((point[0]-70.674)*25.4, point[2]*25.4, (70.674-point[1])*25.4)).Vertex()
                    query = BRepExtrema_DistShapeShape(vertex, shape)
                    if not query.IsDone():
                        raise ValueError("CAD distance query failed")
                    distance = query.Value()/25.4
                    queries += 1
                    if minimum is None or distance < minimum["distance"]:
                        minimum = dict(distance=distance, part=part, point=point)
                    if distance < radius-2e-5 and first is None:
                        first = dict(distance=distance, part=part, point=point, sample=i)
            checks[name] = dict(clear=first is None, firstContact=first, minimum=minimum, samples=801, exactQueries=queries)
            checked_shots[shot_key] = checks[name]
            print(key, name, json.dumps(checks[name]), flush=True)
        scenario["cadCheck"] = dict(sha256=data["source"]["sha256"], checks=checks,
            note="Sphere-to-solid distances at 801 pre-entry samples through the front-mouth crossing; major red hive/frame parts, no fasteners or post-entry retention.")
    data["topGeometry"] = outlines
    DESTINATION.write_text("// Generated aiming windows and sampled OpenCascade clearance checks.\nwindow.TOP_SHOTS = "+json.dumps(data, separators=(",", ":"))+";\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("--position", choices=["closest", "farthest", "corner-closest", "corner-farthest"],
                        help="Refresh only this position's solid checks")
    args = parser.parse_args()
    check(args.step, args.position)
