# Autonomous previews in the official Pedro visualizer

Use the [current autonomous routes](active/README.md) for the eight OpModes in the Driver Station menu. The historical exports below date back to commit `0bf3c7e`.

Open https://visualizer.pedropathing.com/ and use **File → Open from computer…** to load a `.pp.json` file. Use the BioBuzz field map. Imported projects also appear under **File → Open…** in that browser. Select a path to edit its points or heading; the play control animates the preview. Keep edited copies under a new name because regeneration replaces these exports.

The historical main Red/Blue exports use the corrected start in `working/main-bezier.pp.json` (one inch +field X). Their two intake Béziers are imported into the existing Java controller. Other autonomous previews place local origin `(0, 0, 0°)` at Tara's current start: **(54.9219, 7.7305, 270.0°)**. This uses the starting orientation as well as the position. At 270°, `fieldX = 54.9219 + localY`, `fieldY = 7.7305 - localX`. No scaling, mirroring, or recentering is applied. Blue subclasses currently inherit the Red geometry and change tag checks only.

| Autonomous class | Project | Center target bounds (0–144 in) |
| --- | --- | --- |
| Center Right Parking geometry source | [main-nominal.pp.json](main-nominal.pp.json) | Center targets inside field |
| BioBuzzForward30Auto, BlueAutoMode | [main-early-park.pp.json](main-early-park.pp.json) | Center targets inside field |
| RedAutoOpSide, BlueAutoOpSide | [op-side-OUTSIDE-FIELD.pp.json](op-side-OUTSIDE-FIELD.pp.json) | OUTSIDE FIELD |
| RedOppositeSideMainAuto | [red-opposite-side.pp.json](red-opposite-side.pp.json) | Center targets inside field |
| BlueOppositeSideMainAuto | [blue-opposite-side.pp.json](blue-opposite-side.pp.json) | Center targets inside field |
| JimothyAutoPark | [jimothy-auto-park-OUTSIDE-FIELD.pp.json](jimothy-auto-park-OUTSIDE-FIELD.pp.json) | OUTSIDE FIELD |
| JimothySimplestPark | [jimothy-simplest-park.pp.json](jimothy-simplest-park.pp.json) | Center targets inside field |
| TaraPedroPath | [tara-current.pp.json](tara-current.pp.json) | Original Pedro curves |

The Op Side and older Auto Park projects have targets beyond the field from this start. Those coordinates are preserved; the visualizer can clip them. Center targets inside the field do not establish robot-footprint or obstacle clearance, including at the starting pose.

## What these previews mean

The Center Right Parking importer reads `main-nominal.pp.json`. Its [current previews](active/README.md) include the runtime flower pickup depth and opening feed time, and end at the parking pose. Use the corresponding current previews for the Center and standard autonomous routes.

All other main exports preserve the two imported Bézier curves and their headings; other movements connect **nominal command targets with straight lines**. The Java pose controllers can rotate while translating, leave a waypoint within tolerance, overshoot, or time out. Relative moves and the Op Side final reference frame use measured arrival poses on the robot; these exports assume each preceding target was reached exactly. The main intake approaches each follow one continuous cubic; Op Side and Auto Park stop at their waypoints. Op Side drives directly from its shooting position to the composed final target; the calculated reference frame is not an extra waypoint. Blue Opposite Side is stationary and deliberately has no drive path.

Heading entries record command setpoints. Pedro's preview may turn before translating; this does not reproduce the custom controller's heading trajectory. The dedicated CCW half-turn is represented by two zero-distance 90° turns to preserve its direction. Encoder nudge lengths assume successful travel without drift or slip. The Tara and main intake exports preserve the actual Bezier control points and heading interpolators.

Shooting windows and fixed settle sleeps are included in the sequence. Variable tag, spin-up, and elapsed-time holds are labeled with zero duration rather than guessed. Preview speed, acceleration, and robot dimensions come from the visualizer settings and are **not calibrated to this robot**; displayed time is not a match-time prediction. Stops, disabled-op-mode exits, failures, forced park and mechanism behavior need robot logs to replay accurately.

Editing these generated previews changes the visualizer project only. For the main intake curves, edit `visualizations/working/main-bezier.pp.json` and run `python3 scripts/import_main_auto_curves.py` to update Java. That importer validates the rest of the motion and mechanism sequence; only the two intake curves' control points can change without reviewing the remaining autonomous code. Exporting Pedro Java does not update the existing mechanism sequence automatically.

## Regenerating and checking

Run from the repository root:

```sh
python3 scripts/import_main_auto_curves.py --check
python3 scripts/export_autonomous_previews.py
python3 -m unittest discover -s scripts -p 'test_export_autonomous_previews.py'
```

The exporter reads numeric constants, movement arguments and Tara's curve definitions from Java. It has explicit adapters for the reviewed command flows, with guards for several structural changes and coverage of registered autonomous classes. It is not a general Java interpreter: review adapters whenever control flow or helper semantics change. `manifest.json` records source hashes, source methods, local/field poses, waits, branch notes, and targets outside the field.
