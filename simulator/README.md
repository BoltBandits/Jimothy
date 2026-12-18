# Jimothy Flower Run

Open the **simulator** folder on the virtual branch in IntelliJ IDEA. Select Liberica JDK 17 Full with JavaFX as project SDK. Run **Flower**. Alternatively, from this folder on Windows run `./run.ps1` with that JDK on PATH. No Android build, other checkout or physical robot is needed.

## Run the example

1. Choose JimothyBot and **Jimothy - Flower Run**. Begin at field center (72,72), nose up. Before INIT, left click the center to reposition after each run. Reset game elements to clear the previous score.
2. Press INIT. Gamepad 1 up/down selects a setting, left/right adjusts it and Y resets. Press START to freeze the settings. Default practice time is 60 seconds. It is a simulation budget, not an event rule.
3. The opening shot exercises the feeder. This simulator starts empty, so that shot does not score. Curve 1 goes east to pick up pollen. Curve 2 returns to the hive with the intake on.
4. Visible tag leads to a hive shot, north flower, four half-inch round trips, return shot and parking. Missing or late tag leads directly to parking via curve 3 after two seconds. Both routes end near (132,12). Delayed and lost tags exercise the feed interlock. STOP ends a run, including the parked telemetry display.
5. Check hive deposits, actual and requested RPM, and the feed log. Try a pulse shorter than 0.5 s. BioBuzzGame requires half a second continuously in the hive zone at sufficient speed and feed power. A pulse may run without a deposit. These are simplified scoring zones. They do not measure flight, physical accuracy or competition points.

## Change your route

Open [JimothyAutoTemplate.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto/JimothyAutoTemplate.java). Change settings at the top, the sequence in runAuto(), or the firing rule in shoot(). The feeder can start only after RPM and aim have been stable and the previous pulse has recovered. Each tick checks STOP, timers and telemetry. Keep tick() in custom loops. For timed intake while driving use intake.startFor(2) followed by drive.follow(...). To wait in place use time.waitSeconds(2).

To keep the example, subclass JimothyAutoTemplate, override runAuto() and call the inherited shoot() method. Add a simulator launcher in src under the same package as FlowerRun, with a unique class and menu name.

```java
package org.firstinspires.ftc.teamcode.studentauto;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
@Autonomous(name="Sam Flower")
public class SamFlower extends FlowerRun {
    @Override protected JimothyAutoTemplate createAuto() { return new SamAuto(); }
}
```

Edit [FlowerPaths.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto/FlowerPaths.java) or import a Pedro Java export from this directory with a fresh class name.

```
java tools/ImportPedro.java ../TeamCode/archive/autonomous/students/PedroMainAutoCode.java SamPaths
```

Use drive.follow(SamPaths.CURVE_1) etc. The importer extracts named poseFactory.of(x,y,heading) points and Paths.line / Paths.curve geometry in source order. It creates a new Java file and refuses overwrites. Check start, end and branching yourself. Heading interpolation, commands, chain timing and callbacks are not imported. The shared follower samples Beziers and steers with field position feedback, independent of the Pedro SDK version. It holds no active heading control. Forward here means field north. The simulator uses a 144-inch square with (0,0) at bottom left.

## Verification and transfer

Run `./run.ps1 -Check` from PowerShell for speed recovery, STOP, drive timeout and two automated JavaFX runs on a desktop. Inspect scenario-0.log and scenario-2.log. The script needs a JDK and a graphical session. The IntelliJ configuration uses the exact same studentauto source directory as Android TeamCode.

Only transfer shared TeamCode commits to main. RobotIO is the platform boundary. FlowerRun implements it for simulation only. Real deployment needs a separate FTC OpMode adapter, verified odometry, motor and encoder ratios, camera alignment, arm limits and real shot calibration. Simulated pose comes from the physics engine. Camera and aim use scripted booleans. Arm position appears in telemetry. Configured motor RPM is not necessarily flywheel RPM. No simulation result establishes a safe physical launch speed.

Framework snapshot from Jimothy-vr-clone e9a5ec860c3faa48a83b8f5a10354160ecc0b359. See LEGAL for notices. Local fixes advance the shooter motor and call BioBuzz scoring during autonomous.
