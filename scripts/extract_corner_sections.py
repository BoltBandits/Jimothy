#!/usr/bin/env python3
"""Extract CAD sections through the two corner shots and check solid clearance.

Optional refresh with the same STEP/OCP environment as extract_hive_side.py.
Node computes the fixed launch trajectories; OpenCascade independently checks
their full-flight sphere clearance against the major hive and frame parts.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

from extract_shooting_cad import parts

ROOT = Path(__file__).resolve().parents[1]


def extract(step):
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.GeomAbs import GeomAbs_Line
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pln, gp_Pnt, gp_Dir

    source = r"""
const fs=require('node:fs'),vm=require('node:vm');const scope={window:{}};
for(const file of ['data','desmos-parameters','hive-side-geometry'])vm.runInNewContext(fs.readFileSync('visualizations/shooting/'+file+'.js','utf8'),scope);
const {SHOOTING_DATA:D,DESMOS_SHOT:P,HIVE_SIDE:H}=scope.window;
const E=require('./visualizations/shooting/hive-entry-model'),M=require('./visualizations/shooting/corner-position-model');
const positions=M.calculate(H,P,D.cad.fieldSize),result={};
for(const key of ['corner-closest','corner-farthest']){
 const position=positions[key],model=E.create(H,position.release,P),entry=model.envelope();
 const shots=entry.error?{attempt:model.bestEntry()}:{lower:entry.lower,upper:entry.upper};
 result[key]={...position,shots:Object.fromEntries(Object.entries(shots).map(([name,s])=>[name,{rpm:s.rpm,k:s.k,end:s.end,entryTravel:s.crossing(model.front),releaseHeight:P.heightMeters/.0254,samples:Array.from({length:801},(_,i)=>s.at(s.end*i/800))}]))};
}
process.stdout.write(JSON.stringify(result));
"""
    shots = json.loads(subprocess.run(["node", "-"], input=source, text=True, cwd=ROOT,
                                     check=True, capture_output=True).stdout)
    result = {key: dict(parts=[], checks={}, release=value["release"], direction=value["direction"])
              for key, value in shots.items()}
    solids = []

    def field(p):
        return [p.X()/25.4+70.674, 70.674-p.Z()/25.4, p.Y()/25.4]

    def cad(p):
        return gp_Pnt((p[0]-70.674)*25.4, p[2]*25.4, (70.674-p[1])*25.4)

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
        for key, shot in shots.items():
            dx, dy = shot["direction"]
            section = BRepAlgoAPI_Section(shape, gp_Pln(cad(shot["release"]+[0]), gp_Dir(-dy, 0, -dx)), False)
            section.Build()
            lines = []
            if section.IsDone():
                edges = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
                while edges.More():
                    curve = BRepAdaptor_Curve(TopoDS.Edge_s(edges.Current()))
                    a, b = curve.FirstParameter(), curve.LastParameter()
                    count = 1 if curve.GetType() == GeomAbs_Line else 16
                    lines.append([field(curve.Value(a+(b-a)*i/count)) for i in range(count+1)])
                    edges.Next()
            if lines:
                result[key]["parts"].append(dict(name=record["name"], lines=lines,
                    raised=any("Red Cell (Audience)" in p for p in record["path"]), frame=frame))

    parts(step, inspect)
    for key, scenario in shots.items():
        for name, shot in scenario["shots"].items():
            best, before, first, first_before = dict(distance=math.inf), dict(distance=math.inf), None, None
            for i, point in enumerate(shot["samples"]):
                for part, shape, box in solids:
                    box_distance = math.sqrt(sum(max(box[j]-point[j], 0, point[j]-box[j+3])**2 for j in range(3)))
                    if box_distance > max(1.81, best["distance"] if math.isfinite(best["distance"]) else 2):
                        continue
                    vertex = BRepBuilderAPI_MakeVertex(cad(point)).Vertex()
                    query = BRepExtrema_DistShapeShape(vertex, shape)
                    distance = query.Value()/25.4
                    if distance < best["distance"]:
                        best = dict(distance=distance, point=point, part=part)
                    pre_entry = shot["end"]*i/800 <= shot["entryTravel"]
                    if pre_entry and distance < before["distance"]:
                        before = dict(distance=distance, point=point, part=part)
                    if distance < 1.8-1e-5 and first is None:
                        first = dict(point=point, part=part, sample=i, distance=distance)
                    if pre_entry and distance < 1.8-1e-5 and first_before is None:
                        first_before = dict(point=point, part=part, sample=i, distance=distance)
            if not math.isfinite(best["distance"]):
                raise ValueError("No nearby CAD surface found for shot clearance check")
            result[key]["checks"][name] = dict(rpm=shot["rpm"], minimum=best, minimumBeforeEntry=before,
                firstContact=first, firstContactBeforeEntry=first_before)
            print(key, name, json.dumps(result[key]["checks"][name]))
    return dict(source=dict(sha256=hashlib.sha256(step.read_bytes()).hexdigest(),
                           note="Exact OpenCascade distances at 801 full-flight samples; sphere radius 1.8 inches. Major red hive and frame parts only; fasteners omitted."), sections=result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    args = parser.parse_args()
    result = extract(args.step)
    destination = ROOT/"visualizations/shooting/corner-sections.js"
    destination.write_text("// Generated by scripts/extract_corner_sections.py.\nwindow.CORNER_SECTIONS = "+json.dumps(result, separators=(",", ":"))+";\n")
    print(destination)
