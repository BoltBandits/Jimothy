# Shooting visualizations

Open [the closest head-on shot](trajectory-closest.html) directly in a browser. Everything runs locally;
there are no packages or server needed for viewing.

The [shooting strategy visualization](../strategy/index.html) brings these
top and side views together with our odometry, camera and RPM feedback strategy.
It prioritizes accuracy over firing speed and treats accurate full-field shooting
as a goal to validate through calibration and field tests. PNG/SVG exports are included.

The defaults use the team's reported **12 in camera height** and **45° upward
pitch**. Camera forward/left offsets default to zero and can be adjusted. Camera
mounting yaw and roll are assumed zero. Click or drag on the map, or focus the
map and use arrow keys. The preferred-heading mode solves for the calibrated
bearing; the fixed-heading mode shows where one heading passes the checks.

Colors indicate **range coverage**, not success probability. They project the
current TeleOp calibration onto the field, assuming the target is detected and
the shooter has reached speed. They cannot predict ball flight, clearances,
tag visibility, or flywheel behavior. The logged groups used varying speeds
and approaches and do not validate every position in a colored region.

## Ball trajectory diagram

Four diagrams show the closest and farthest head-on shots and corner shots
facing the same raised red audience CELL, each **viewed from the side** with
the lower and upper ideal entry trajectories. There are no editable launch
inputs. The shaded region lies
between the two limiting ball-center paths; the circles show the ball at the
limiting rim clearance. SVG and PNG buttons export the drawing.

[Closest head-on shot](trajectory-closest.html) and
[farthest head-on shot](trajectory-farthest.html) show the two geometric limits
along the centerline directly in front of the same raised red cell. Each has
matching `trajectory-closest` / `trajectory-farthest` PNG and SVG exports.
Both use the same scale, fixed launch geometry, front shooter, and camera line.
The robot faces the hive head-on in both, at a **90.0° field bearing**. The
farthest head-on shot is the limit along this centered approach.
The team reports a robot close to the maximum starting size, so these views
estimate **18 inches from the rear to the front shooter**, consistent with
[R102's 18-inch starting cube](https://ftc-resources.firstinspires.org/ftc/game/manual-12#page=4).
This is a footprint estimate, not a measured robot dimension or expanded size.

The closest ideal distance is **26.683 inches** horizontally from release to
opening center. The drawing rounds outward to **26.7 inches**, with an ideal
entry window of about **1068.6–1069.1 wheel RPM**. At the exact closest limit
the speed bounds merge; this is a rim-clearance boundary, not a recommended
operating point. Searching entry height instead of requiring center aim is
essential here: the center-aimed trajectory misses even though another entry
height fits. `shooting-position-model.js` finds this limit by maximizing the
spherical-ball clearance over entry height, then bisecting release position.

The farthest centered position puts the robot rear at the inside audience wall
(field Y=0), hence its front shooter at Y=18 inches. This gives **37.330 inches**
to the aperture center and an ideal entry window of **979.5–1062.0 wheel RPM**.
An actual robot one inch shorter could shoot from one inch farther away.
These two views do not search diagonal approaches, other cells, or hive states.

The additional [closest corner shot](trajectory-corner-closest.html) and
[farthest corner shot](trajectory-corner-farthest.html) views keep the **trajectory
viewed from the side**, looking perpendicular to each vertical flight plane.
A small field inset identifies the robot position. Both use the same raised
red audience cell and the same scale. Matching PNG and SVG files use the
`trajectory-corner-closest` and `trajectory-corner-farthest` names.

All four limit diagrams mark the **72° launch elevation above horizontal**
at the shooter. Each also has a labeled top-view field inset with the robot
footprint, front shooter, raised hive opening, and aiming direction. Coordinates
are CAD inches from the lower-left inside corner (+X right, +Y up); robot
coordinates refer to its center and hive coordinates to the raised opening.
The **field bearing** is the robot's horizontal aiming direction toward the
hive, measured counterclockwise from +X: 0° points right and 90° points up in
the inset. A bearing arc shows the angle in every field inset. Both head-on
shots have a 90.0° bearing; the closest corner shot uses 43.3° and the farthest
corner shot uses 148.8°. Launch elevation is measured above horizontal.
These annotations are included in the SVG and PNG exports.

`corner-position-model.js` turns the estimated 18 × 18-inch square toward the
opening center, fits its entire footprint against both inside corner walls,
and puts the shooter at the front midpoint. It compares the two corners on
the opening-facing side of the same raised hive, using the horizontal outward
mouth normal to exclude corners behind the cell. It does not put the shooter
itself at the field corner. The closest facing corner is field `(0, 0)` and
the farthest facing corner is `(141.348, 0)`, using the cached CAD coordinates.

| Corner | Horizontal release-to-opening distance | Camera-to-sticker distance | Fixed 72° result |
| --- | --- | --- | --- |
| Closest | 53.12 in | 66.5 in | Ideal rim-entry window, 1055.7–1125.1 wheel RPM |
| Farthest facing | 74.04 in | 84.2 in | Ideal rim-entry window, 1180.6–1241.7 wheel RPM |

The entry model accepts either a centered Y placement or an `[X,Y]`
release. The corner mode tracks the ball's changing lateral position across
both rim profiles; a centered 2D aperture check would be insufficient. Its
horizontal aim stays toward the opening center. It varies RPM and optimizes
entry height without searching other horizontal headings or launch angles.
Both facing-corner views show the lower and upper ideal entry trajectories
at the fixed 72° angle.

`corner-sections.js` stores actual CAD sections through both vertical flight
planes and independent OpenCascade sphere-to-solid clearance checks at 801
points along each full trajectory. The checks include major red hive and
frame parts, omitting fasteners. Both boundary trajectories at each facing
corner clear those parts before entering. Contact after entry, including
contact with the inside bottom skin, and retention are outside the flight
model. The camera line remains a true 3D distance projected into the side view.
The side views retain the full hive and frame context from CAD landmarks, and the robot remains schematic.

To refresh these optional CAD sections and contact checks:

```sh
python scripts/extract_corner_sections.py /path/to/field-cad-step.step
```

### Top views and left/right aiming limits

Four separate top views show these positions:

- [Head-on, 1 inch behind the closest position](top-closest.html)
- [Farthest head-on](top-farthest.html)
- [Closest corner](top-corner-closest.html)
- [Farthest corner](top-corner-farthest.html)

The near head-on top view moves the whole robot **1 inch away from the hive**
relative to the closest side view. Its nominal release-to-opening distance is
**27.7 inches**, and the robot center is `(57.9324, 18.6305)` inches.
The closest side view still shows the original geometric limit.

These hold the **robot center fixed**, turn the estimated 18 × 18-inch square,
and move its front shooter and the camera with that rotation. The solver
searches horizontal direction and RPM while holding the 72° launch elevation,
0.2 m release height, 50 mm wheel radius, and 3.6-inch ball fixed. It checks
the entire ball through the tilted CAD opening in 3D. Thus the top-view lines
are projections of ballistic trajectories that clear the aperture, rather
than rays aimed at the visible left/right edges.

The solid left/right paths also keep the entire robot footprint inside the
field. Dashed gray paths show the hive-only boundaries. The farthest head-on
robot has its rear at the wall, so rotating about its fixed center would cross
the wall; both in-field aiming limits coincide at 90°. The closest corner
has two separate legal orientation bands, with a wall conflict in between.
Those are static poses; turning through the gap requires repositioning.
These wall limits depend on the estimated footprint and exact wall contact.

`aim-window-model.js` bounds candidate headings using the CAD rim vertices,
optimizes full-ball clearance over entry height at each heading, then refines
the two extreme directions. `hive-entry-model.js` accepts an explicit horizontal
aim vector and solves mouth-plane intersections along that direction. The new
top-view data are cached in `top-view-data.js` for immediate offline viewing.
`check_top_shots_cad.py` independently checks major red hive/frame solids at
801 pre-entry samples. The top views show only the aperture profiles and mark the measured opening width in the enlarged detail.
Fasteners and post-entry contacts/retention are outside these checks.

The table predicts raw **`ftcPose.yaw`, `ftcPose.roll`, and `ftcPose.bearing`**
for the nominal and limiting aims. Camera height is 12 inches, pitch is +45°,
mount yaw/roll are zero, and it sits directly above the front release. The
tag axes come from CAD. The orientation matrix uses camera right/down/forward
coordinates, with SDK intrinsic YXZ extraction: yaw is minus the first angle,
pitch the second, and roll the third. The cluster origin sets positional
bearing; the physical sticker frame sets orientation. See the
[official SDK conversion](https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_intro/apriltag-intro.html)
and [cluster reference and roll guidance](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html).

These angles are camera-frame quantities, so a +45° camera pitch couples a
change in robot heading into both tag yaw and roll. Field bearing is a separate
angle on the floor. `RedTeleOp` uses mirrored roll to interpolate its calibrated
bearing window; red audience approach is `−ftcPose.roll`. Yaw face error is
telemetry only. The geometric windows do not replace the measured calibration
or change robot code. Pose predictions assume a detection; camera FOV,
occlusion, and measurement error are not modeled.

To recompute top-view limits and refresh their independent CAD checks:

```sh
node scripts/export_shooting_top_data.cjs
python scripts/check_top_shots_cad.py /path/to/field-cad-step.step
node --test scripts/test_shooting_aim.cjs
node scripts/export_shooting_trajectory.cjs --top
```

Add `--position closest` to the Python check to refresh only the relocated
head-on view; unchanged trajectories retain their existing checks.
The Python step uses the same optional OCP environment as the other extractors.
Run the exporter without `--top` to export all four positions in both views.

The inputs were read from the user's open
[Desmos graph](https://www.desmos.com/calculator/oyg0slmzjo) on December 4, 2026:

| Variable | Value | Meaning |
| --- | --- | --- |
| `R_wheel` | 0.05 m | Shooter wheel radius |
| `a_shooting` | 72° | Launch elevation, called `a_initial` in conversation |
| `h_initial` | 0.2 m | Ball release height |
| `v_rpm` | 1890 RPM | Wheel revolutions per minute |
| `v_rps` | 31.5 rev/s | Wheel revolutions per second |
| `v_initial` | 9.8960168588 m/s | Ideal wheel rim / ball exit speed |
| `g` | 9.81 m/s² | Evaluated gravity in the live graph |

The graph's stored `g=9.4` expression is clamped by its slider bounds to an
evaluated value of 9.81. The diagram uses that evaluated value. It assumes
ball exit speed equals wheel rim speed, as the Desmos equation does. Actual
ball speed depends on wheel contact, launcher geometry, and slip. The diagram
holds the launch angle, wheel radius, and release height fixed and varies RPM
only to find the two entry limits; it does not plot the graph's 1890 RPM shot.

`hive-side-geometry.js` contains actual CAD center sections of both red cells,
the connecting tubes, and projected mid-sections of the pivot brackets. The
side diagrams retain that detail and the CAD frame landmarks; the robot is an illustrative silhouette. The top diagrams focus on the opening and rim. The inner
opening is extracted from both planar faces of the forward red rib, including
the roof slopes, fillets, and small notches. The measured rim is 1 inch thick.
Its source SHA-256 matches `cad-measurements.json`.

`hive-entry-model.js` uses the intersection of the two measured aperture
profiles throughout the rim thickness. It checks a sphere against the aperture
throughout entry: the sphere's circular cross section through the rim slab
must remain within the opening. Numeric minima are refined between samples,
then the speed interval's two zero-clearance boundaries are found by bisection.
The fixed **3.6-inch ball** is the larger NECTAR size from the
[official ARENA manual](https://ftc-resources.firstinspires.org/ftc/archive/2027/game/manual-09).
It gives conservative aperture clearance relative to the 2.8-inch POLLEN size.
The boundaries just reach zero clearance; practical shots need margin.

The head-on releases align X with the raised red cell (57.932359 in), with Y
set by the closest and farthest placements described above. The illustrative
body extends behind the front shooter. The geometric center of the opening
through the rim is approximately `(57.9324, 55.3305, 59.2871)` inches, measured
from the actual aperture rather than the SDK cluster's approximate opening
reference used by the shooting-area map.

The camera sits directly above the front shooter, at the team's reported
12-inch height and 45° upward pitch. A blue line measures the **straight-line
distance to the physical AprilTag sticker cluster center**, using the CAD
decal point `(57.93236, 57.78655, 49.66611)` inches.
It differs from SDK cluster `ftcPose.range`, which uses an opening reference
and projects into the pitched camera's right/forward plane.

The ideal entry windows depend on placement, as listed above, at the fixed
72° angle, 0.2 m release height and 0.05 m wheel radius. These are ballistic,
geometric calculations, not a fit to shot logs or a scoring-success
prediction. Drag, spin, speed-transfer losses, rebounds, hive tipping and ball
retention are omitted. The camera's 12-inch height / 45° pitch remain separate
from the projectile's release height / launch angle.

**RPM/rev/s discrepancy:** Desmos uses 1890 RPM = 31.5 rev/s, while Java labels
its 31.5 calibration anchor as RPM and computes motor ticks/s by dividing that
value by 60. The side view reports wheel revolutions per minute, and makes no
changes to motor control or the calibration's unresolved units.

To verify the trajectory and regenerate all standalone exports:

```sh
node --test scripts/test_shooting_trajectory.cjs scripts/test_hive_entry.cjs scripts/test_shooting_positions.cjs scripts/test_shooting_corners.cjs scripts/test_shooting_aim.cjs
node scripts/export_shooting_trajectory.cjs
```

The exporter regenerates all four positions in side and top views. It needs Node 22+ and Chrome
with remote debugging enabled on port 9330 (`CHROME_DEBUG_PORT` can override
it). It creates and closes its own tabs.

To refresh the side-section geometry from the official STEP (optional OCP
dependency, as for the shooting-area CAD extractor):

```sh
python scripts/extract_hive_side.py /path/to/field-cad-step.step
```

## Geometry and range

Geometry is measured from the official FIRST BIOBUZZ STEP v26-27.2 associated
with the supplied [Onshape field](https://cad.onshape.com/documents/a355e772e3d24813de7852ee/w/f106353168f1f92100b81259/e/95d1e1e442b4138cccaf2d73).
The full CAD is not vendored. `cad-measurements.json` records its source and
SHA-256. Measurements use inches; STEP/OpenCascade millimeters are converted.
The coordinate transform is `field=(CAD.X+70.674,70.674-CAD.Z,CAD.Y)`.
The inside perimeter is 141.348 in, slightly smaller than the existing Pedro
field convention. The optional path overlay uses its existing coordinates
without rescaling and should be treated as approximate registration.

The opening center is inferred from the decal's oriented bounding-box center
and FTC SDK 12.0 `getBioBuzzCluster()` member positions. Mean member offset is
`(0, 7.1874, -5.622)` in the cluster's OpenCV frame. The raised opening center
is approximately 58.129 in above the CAD floor. FIRST documents that the
[cluster pose references the opening](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html),
rather than the decal center. As-built dimensions should be checked on the field.

The STEP snapshot has RED AUDIENCE and BLUE SCORING raised. The scoring-position
option models either opposite cell raised by rotating the same hive's raised
cell pose 180° about the vertical centerline. This is a symmetric pose estimate,
not a simulation of the hive flip. Lowered decals are only markers; their
printed orientation has not been verified and is not used to predict shots.
Gray rectangles are structure bounding-box projections, not collision masks.
The robot icon is not a measured footprint.

FTC SDK 12.0 converts raw pose using:

```text
range   = hypot(raw.x, raw.z)
bearing = atan2(-raw.x, raw.z)
roll    = atan2(R[1][0], R[1][1])  // intrinsic YXZ Euler third angle
```

Thus range is in the **camera right/forward plane**. It differs from both
ground distance and Euclidean distance when the camera is tilted. The model
rotates the complete target axes into the pitched camera before evaluating roll;
it does not substitute a field approach angle for the camera roll used by Java.

**Unresolved cross-check:** with the reported mounting and the inferred raised
opening height, the limiting directly aimed range is about 32.6 in even below
the opening. Successful straight-on logged ranges include 25–27 in. These cannot
all describe this directly aimed geometry. Verify mounting, target height/state during calibration,
camera intrinsics, and the range reference before using the map for field guidance.
The opening-height override permits exploring a calibration fixture at another
height; it does not alter CAD or robot code.

## Calibration

`export_shooting_view.py` reads constants from `RedTeleOp.java`, outcomes from
`scripts/plot_red_teleop_calibration.py`, and the editable autonomous path from
`visualizations/working/main-bezier.pp.json`. `BlueTeleOp` inherits the same
curve. Mirroring follows the current Red/Blue target selection methods.

The viewer reproduces piecewise speed interpolation, roll interpolation/clamping,
mirrored desired bearing/tolerances, and the minimum range. It additionally
restricts its candidate map to an upright cell, the outward side of the opening,
and the front of the decal. These geometry checks are viewer assumptions, not
additional checks added to robot Java. Java's yaw limit is informational and is
not used as a gate here. The displayed 120 in extent is the last configured speed
anchor, not a maximum-range gate in Java. The log contains no outcomes at that
anchor. Live cluster visibility, target memory, flywheel readiness, and debounce
cannot be inferred from a static field map.

The autonomous overlay does **not** change autonomous shooter settings. Current
autonomous code uses fixed fractions of maximum velocity rather than the TeleOp
RPM calibration.

## Refresh and verify

```sh
python3 scripts/export_shooting_view.py
python3 scripts/export_shooting_view.py --check
node --test scripts/test_shooting_model.cjs
```

For an optional CAD refresh, install `cadquery-ocp-novtk==8.0.1.1.0` in a separate
Python 3.12 environment, download and unzip FIRST's
[official STEP archive](https://ftc-resources.firstinspires.org/ftc/field/field-cad-step),
then run:

```sh
python scripts/extract_shooting_cad.py /path/to/field-cad-step.step
python3 scripts/export_shooting_view.py
```

The extractor is specific to this CAD version's names and transforms. Review
orientation, inside-wall coordinates, and cluster offsets before adapting it
to another field model or SDK version.
