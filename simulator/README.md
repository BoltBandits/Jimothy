# Jimothy Flower Run

Open the **simulator** folder on the virtual branch in IntelliJ IDEA. Select Liberica JDK 17 Full with JavaFX as project SDK. Run **Flower**. Alternatively, from this folder on Windows run `./run.ps1` with that JDK on PATH. No Android build, other checkout or physical robot is needed.

## Run the example

1. Choose JimothyBot and **Jimothy - Flower Run**. INIT resets the score, loads four pollen and places the robot at the first Pedro pose. The example starts at (44,14), heading 90 degrees.
2. Press INIT. Gamepad 1 up/down selects a setting, left/right adjusts it and Y resets. Press START to freeze the settings. Default practice time is 60 seconds. It is a simulation budget, not an event rule.
3. Shoot, collect in the bottom-left garden, turn 180 degrees, then travel underneath the hive to (57,125).
4. A visible tag represents a tipped hive. Shoot, collect at the north flower with the arm down, then curve into red parking. A missing or late tag skips that cycle after two seconds. Both routes aim from (14,113) at -35 degrees and fire if time remains. STOP ends the parked telemetry display.
5. Check hive deposits, actual and requested RPM, and the feed log. Try a pulse shorter than 0.5 s. BioBuzzGame requires half a second continuously within one of the three practice shooting windows at sufficient speed and feed power. A pulse may run without a deposit. These are simplified scoring zones. The simulator checks position and heading at the three sketched shot locations. It does not simulate ball flight, hive tipping physics or official parking points. Changing the shooting locations also requires adjusting BioBuzzGame.shotAt calls.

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

## Paste a Pedro Java export

1. Open [FlowerPaths.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto/FlowerPaths.java). Keep its package, imports, class name and final closing brace.
2. From the export, copy **only the contents inside public class Paths**, from the PoseFactory declaration through the last path method, including that method's closing brace. Replace the example below PASTE HERE. The wrapper is named FlowerPaths because Pedro itself imports a class named Paths.
3. In JimothyAutoTemplate.runAuto(), call the exported methods in your chosen order. Edit every call that references a path your export does not include. Branches can use different path numbers. The example uses 1-2-3-4-5 with a tag and 1-2-3-6 without one.
4. Check that path1 starts at the intended pose and that each path ends where its successor starts. INIT reads path1().get(0). For a different first method, change startPose(). Coordinates are inches from bottom left on a 144-inch simulator field, with zero degrees east and 90 north.

```java
drive.follow(paths.path1());
intake.start();
drive.follow(paths.path2());
intake.stop();
if (camera.waitForTarget(2)) {
    shoot(hiveRpm, true);
}
```

The shared follower samples Pedro Path.get(t) for both position and heading, including linear, constant and tangent interpolation. It uses its own feedback controller and timeout. The older tools/ImportPedro.java is only for converting named points to coordinate arrays and discards heading. Skip it for this workflow.

## Verification and transfer

Run `./run.ps1 -Check` from PowerShell for speed recovery, STOP, drive timeout and two automated JavaFX runs on a desktop. Inspect scenario-0.log and scenario-2.log. The script needs a JDK and a graphical session. The IntelliJ configuration uses the exact same studentauto source directory as Android TeamCode.

Only transfer shared TeamCode commits to main. RobotIO is the platform boundary. FlowerRun implements it for simulation only. Real deployment needs a separate FTC OpMode adapter, verified odometry, motor and encoder ratios, camera alignment, arm limits and real shot calibration. Simulated pose comes from the physics engine. Camera and aim use scripted booleans. Arm position appears in telemetry. Configured motor RPM is not necessarily flywheel RPM. No simulation result establishes a safe physical launch speed.

Framework snapshot from Jimothy-vr-clone e9a5ec860c3faa48a83b8f5a10354160ecc0b359. See LEGAL for notices. Local fixes advance the shooter motor and call BioBuzz scoring during autonomous.
