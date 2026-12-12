#!/usr/bin/env python3
"""Export Pedro previews for the enabled Autonomous OpModes."""

import argparse
from bisect import bisect_left
from copy import deepcopy
import json
from math import cos, dist, radians, sin
from pathlib import Path
import re

from import_center_right_parking import (
    FLOWER_PICKUP_FIELD_Y_INCHES, FLOWER_STOP_SHORT_SEGMENTS, OPENING_FEED_SECONDS, SEGMENTS,
)

ROOT = Path(__file__).resolve().parents[1]
PROJECTS = ROOT / "visualizations/autonomous"
JAVA = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode"


def load(name):
    return json.loads((PROJECTS / f"{name}.pp.json").read_text(encoding="utf-8"))


def point(x, y):
    return {"x": round(x, 9), "y": round(y, 9)}


def line(key, name, x, y, start, end, color="#92db72"):
    heading = ({"type": "constant", "degrees": start} if start == end else
               {"type": "linear", "startDeg": start, "endDeg": end})
    return dict(id=key, color=color, name=name, locked=False, waitBeforeMs=0,
                waitAfterMs=0, waitBeforeName="", waitAfterName="", kind="atomic",
                endPoint=point(x, y), controlPoints=[], heading=heading)


def path(segment):
    return {"kind": "path", "lineId": segment["id"]}


def wait(key, name, millis=0):
    return dict(kind="wait", id=key, name=name, durationMs=millis)


def clip(value):
    return min(1, max(0, value))


def smooth(value):
    return value * value * (3 - 2 * value)


def distances(points):
    result = [0.0]
    for start, end in zip(points, points[1:]):
        result.append(result[-1] + dist(start, end))
    return result


def standard_crossing():
    # Sample the same cubic, footprint cap and heading hold as BioBuzzForward30Auto.
    controls = ((8.6019, 9.8905), (35.214286, 31.289524),
                (25.156190, 106.128571), (47.4119, 117.8305))

    def base(t):
        weights = ((1 - t)**3, 3 * t * (1 - t)**2, 3 * t*t * (1 - t), t**3)
        return tuple(sum(value * weight for value, weight in zip(axis, weights))
                     for axis in zip(*controls))

    samples = 256
    arc = distances([base(i / samples) for i in range(samples + 1)])
    middle = arc[-1] / 2
    index = bisect_left(arc, middle)
    fraction = (middle - arc[index - 1]) / (arc[index] - arc[index - 1])
    midpoint_y = base((index - 1 + fraction) / samples)[1]

    def shifted(t):
        x, y = base(t)
        requested = 5 * smooth(clip((y - midpoint_y + 6) / 6))
        available = 46.03692 - 10.5 - x
        release = smooth(clip((y - 90.15063 - 10.5) / 4))
        return x + min(requested, available + release * max(0, requested - available)), y

    parameters = sorted({i / samples for i in range(samples + 1)} | {0.3, 0.8})
    arc = dict(zip(parameters, distances([shifted(t) for t in parameters])))

    def heading(t):
        if t <= 0.3:
            return round(270 - 180 * arc[t] / arc[0.3], 6)
        if t <= 0.8:
            return 90
        return round(90 + 12.6 * (arc[t] - arc[0.8]) / (arc[1.0] - arc[0.8]), 6)

    preview = sorted({i / 32 for i in range(33)} | {0.3, 0.8})
    segments = [
        line(f"hive-approach-{i:02}", "Intake and approach second shot",
             *shifted(end), heading(start), heading(end), "#ffb45d")
        for i, (start, end) in enumerate(zip(preview, preview[1:]), 1)
    ]
    return dict(kind="compound", id="standard-hive-approach",
                name="Hive approach with clearance offset", color="#ffb45d", segments=segments)


def standard(center):
    doc = deepcopy(center)
    first, finish, _, _, _, _, park = doc["lines"]
    crossing = standard_crossing()
    shot_x, shot_y = 52.4119, 117.8305
    back_x = shot_x - 3 * cos(radians(102.6))
    back_y = shot_y - 3 * sin(radians(102.6))
    flower = [
        line("flower-backoff", "Back up 3 inches from second shot", back_x, back_y, 102.6, 102.6),
        line("flower-align", "Center on flower and turn", shot_x, back_y, 102.6, 90),
        line("flower-pickup", "Intake at flower and aim if tag is available", shot_x, 125.8305, 90, 90),
        line("flower-backup", "Back up 3 inches", shot_x, 122.8305, 90, 90),
        line("flower-reseat", "Advance 3 inches to reseat intake", shot_x, 125.8305, 90, 90),
        line("flower-retreat", "Retreat 5 inches", shot_x, 120.8305, 90, 90),
    ]
    doc["lines"] = [first, finish, crossing, *flower, park]
    doc["sequence"] = [
        wait("opening-aim", "Aim at RED AUDIENCE and spin up (variable)"),
        wait("opening-feed", "Opening shot", round(OPENING_FEED_SECONDS * 1000)),
        path(first), wait("arm-settle", "Lower flower arm", 250), path(finish),
        *(path(segment) for segment in crossing["segments"]),
        wait("second-aim", "Align to RED SCORING within 2 degrees and spin up (variable)"),
        wait("second-feed", "Second shot from first feed, subject to forced park", 4000),
        *(path(segment) for segment in flower), path(park),
        wait("park-aim", "Align to RED SCORING from park (variable)"),
        wait("park-feed", "Shoot when aligned until 30 s or OpMode stop (variable)"),
    ]
    return doc


def right_parking():
    doc = load("main-nominal")
    pickup = next(item for item in doc["lines"] if SEGMENTS.get(item["id"]) == "FLOWER_PICKUP")
    offset = pickup["endPoint"]["y"] - FLOWER_PICKUP_FIELD_Y_INCHES
    for item in doc["lines"]:
        if SEGMENTS.get(item["id"]) in FLOWER_STOP_SHORT_SEGMENTS:
            item["endPoint"]["y"] = round(item["endPoint"]["y"] - offset, 9)
    sequence = []
    for step in doc["sequence"]:
        key = step.get("id")
        if key in {"main-nominal-park-aim", "main-nominal-park-shot"}:
            continue
        if key == "main-nominal-1":
            step["name"] = "Use INIT RED AUDIENCE range and spin up (variable)"
        if key == "main-nominal-2":
            step["durationMs"] = round(OPENING_FEED_SECONDS * 1000)
        sequence.append(step)
        if step.get("lineId") == pickup["id"]:
            sequence.append(wait("flower-hold", "Hold at the flower with intake running", 1000))
    doc["sequence"] = sequence
    return doc


def park(center, right):
    doc = deepcopy(center)
    start = doc["startPoint"]
    x = start["x"] + (-1 if right else 1)
    side = "right" if right else "left"
    doc["lines"] = [
        line("sidestep", f"Strafe 1 inch {side}", x, start["y"], 270, 270),
        line("backward", "Drive 8 inches backward", x, start["y"] + 8, 270, 270),
    ]
    doc["sequence"] = [path(segment) for segment in doc["lines"]]
    doc["shapes"] = []
    doc["fieldPoints"] = []
    return doc


def for_alliance(doc, blue):
    doc = deepcopy(doc)
    if blue:
        for step in doc["sequence"]:
            if step["kind"] == "wait":
                step["name"] = step["name"].replace("RED AUDIENCE", "BLUE SCORING").replace(
                    "RED SCORING", "BLUE AUDIENCE")
    return doc


def hive_tip(normal, park_only=False):
    doc = deepcopy(normal)
    doc["startPoint"]["x"] = round(doc["startPoint"]["x"] - 23.528, 9)
    direct = [
        line("clear-front", "Clear the front of the hive", 31, 29, 270, 270),
        line("west-lane-cw", "Turn clockwise while passing west of the hive base", 31, 67, 270, 180),
        line("west-lane", "Complete the clockwise turn west of the hive base", 31, 105, 180, 90),
        line("second-pose", "Drive to second shooting pose", 52.4119, 117.8305, 90, 102.6),
    ]
    doc["sequence"] = [
        *(path(segment) for segment in direct),
        wait("hive-tip", "Wait for RED SCORING to rise; park at 24.5 s if unconfirmed (variable)"),
    ]
    if park_only:
        park = doc["lines"][-1]
        park["heading"]["startDeg"] = 102.6
        doc["lines"] = [*direct, park]
        doc["sequence"].append(path(park))
    else:
        doc["lines"] = [*direct, *doc["lines"][3:]]
        for step in normal["sequence"]:
            if step.get("lineId") == "flower-backoff":
                doc["sequence"].append(wait("lower-arm", "Lower flower arm", 250))
                break
            if step.get("id") in {"second-aim", "second-feed"}:
                doc["sequence"].append(deepcopy(step))
        start = next(i for i, step in enumerate(normal["sequence"]) if step.get("lineId") == "flower-backoff")
        doc["sequence"].extend(deepcopy(normal["sequence"][start:]))
    return doc


def export():
    center = load("red-center-route")
    center["sequence"][0]["name"] = "Use INIT RED AUDIENCE range and spin up at start (variable)"
    crossing = center["lines"][2]["segments"]
    crossing_ids = {segment["id"] for segment in crossing}
    first_crossing_step = next(i for i, step in enumerate(center["sequence"])
                               if step.get("lineId") in crossing_ids)
    center["sequence"] = [step for step in center["sequence"]
                          if step.get("lineId") not in crossing_ids]
    center["sequence"][first_crossing_step:first_crossing_step] = [
        path(segment) for segment in crossing
    ]
    normal = standard(center)
    right = right_parking()
    tip = hive_tip(normal)
    no_tip = hive_tip(normal, park_only=True)
    routes = {
        "RedCenterAutonomous": center,
        "BioBuzzForward30Auto": normal,
        "RedCenterRightParkingAuto": right,
        "RedHiveTipAutonomous": tip,
        "BlueCenterAutonomous": for_alliance(center, True),
        "BlueAutonomousMode": for_alliance(normal, True),
        "BlueCenterRightParkingAuto": for_alliance(right, True),
        "BlueHiveTipAutonomous": for_alliance(tip, True),
        "JimothyJustParkRightSide": park(center, right=True),
        "JimothyJustParkLeftSide": park(center, right=False),
    }
    enabled = {}
    for source in sorted(JAVA.glob("*.java")):
        java = source.read_text(encoding="utf-8")
        label = re.search(r'@Autonomous\(name = "([^"]+)", group = "([^"]+)"\)', java)
        if label and not re.search(r"(?m)^\s*@Disabled\b", java):
            enabled[source.stem] = label.groups()
    if enabled.keys() != routes.keys():
        raise SystemExit(f"Preview and enabled OpMode classes differ: {enabled.keys() ^ routes.keys()}")
    files = {}
    rows = []
    for klass, (name, group) in sorted(enabled.items(), key=lambda entry: entry[1][::-1]):
        slug = re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")
        filename = f"{slug}.pp.json"
        files[filename] = json.dumps(routes[klass], indent=2, ensure_ascii=False) + "\n"
        rows.append(f"| {group} | [{name}]({filename}) |")
    for alliance, project in (("red", no_tip), ("blue", for_alliance(no_tip, True))):
        files[f"{alliance}-4-hive-tip-park-fallback.pp.json"] = (
            json.dumps(project, indent=2, ensure_ascii=False) + "\n"
        )
    files["README.md"] = """# Current autonomous routes

Open these projects in the [Pedro Pathing visualizer](https://visualizer.pedropathing.com/)
using the BioBuzz field map. The links follow the Driver Station menu order.

| Driver Station group | OpMode and Pedro project |
| --- | --- |
""" + "\n".join(rows) + """

Red and Blue use the same command geometry in the shared Red field reference,
with alliance-specific AprilTag labels. The standard autonomous hive approach
uses short connected segments to preview the runtime clearance offset and heading
hold. Standalone park previews use the same illustrative start pose, since their
moves are relative to where the robot starts.

Variable alignment and spin-up appear as labeled zero-duration steps. Camera
corrections, pose tolerances, moving shots, and early parking can change a live run.

The Hive Tip projects show the route when the hive tips. The no-tip branches
are available as separate [Red fallback](red-4-hive-tip-park-fallback.pp.json)
and [Blue fallback](blue-4-hive-tip-park-fallback.pp.json) previews.

Run `python scripts/export_active_auto_routes.py` to regenerate these files.
The Center Right Parking routes use [Main Nominal](../main-nominal.pp.json) as
their editable geometry source.
"""
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    destination = PROJECTS / "active"
    files = export()
    if args.check:
        actual = {file.name for file in destination.glob("*.pp.json")}
        if actual != {name for name in files if name.endswith(".pp.json")}:
            raise SystemExit("Active preview filenames differ from the enabled OpModes.")
        for name, content in files.items():
            file = destination / name
            if not file.exists() or file.read_text(encoding="utf-8") != content:
                raise SystemExit(f"Regenerate {file}")
        print("Autonomous previews match their exports.")
    else:
        destination.mkdir(exist_ok=True)
        for name, content in files.items():
            (destination / name).write_text(content, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
