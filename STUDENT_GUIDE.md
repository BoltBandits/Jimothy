# Jimothy student guide • Flower Run

Start here to run the example, tune it, and build your own autonomous routine. You only need the Jimothy repository. You can leave the physical robot disconnected.

## 1. Get the simulator

1. Install [Git](https://git-scm.com/downloads), [IntelliJ IDEA](https://www.jetbrains.com/idea/download/) and [Liberica JDK 17 Full](https://bell-sw.com/pages/downloads/#jdk-17-lts). Choose **Full** for JavaFX. On a team laptop these may already be installed.
2. On Windows open PowerShell. Use a local folder outside OneDrive. If you already have the separate Jimothy-virtual checkout, skip cloning and open its simulator folder.
3. Run these commands one at a time. If GitHub asks you to sign in, use the account that has access to the team repository.

```powershell
cd $HOME
git clone --branch virtual https://github.com/boltbandits/jimothy.git Jimothy-virtual
cd Jimothy-virtual
git branch --show-current
```

The last line should print **virtual**. Keep the whole checkout together. IntelliJ loads the student Java files from TeamCode next to the simulator folder.

## 2. Run Flower Run before editing

1. In IntelliJ choose **File → Open** and select **Jimothy-virtual/simulator**. Wait for indexing to finish.
2. Under **File → Project Structure → Project**, choose Liberica 17 Full as the SDK. If missing, add the JDK from its installation directory.
3. Choose **Flower** in the run dropdown and click the green triangle. If the dropdown is empty, open VirtualRobotApplication.java and run its main method. Alternatively, in PowerShell from the repository root run `.\simulator\run.ps1`.
4. Select **Jimothy Bot** and **Jimothy - Flower Run**. Turn on **Show path**. Press **INIT**. The simulator places Jimothy at (44, 14), facing north, with four pollen.
5. Leave **Tag scenario** on **Visible** and press **START**. Look for the opening shot, garden pickup, 180° turn, crossing underneath the hive, second shot, four flower trips and a final angled shot from red parking.
6. Press **STOP** after parking. Press **INIT** again. On gamepad 1 tap up/down until you reach **Tag scenario**. Tap right until it reads **Missing**, then **START**. Jimothy should wait two seconds at the upper shooting spot and head straight to parking. It still attempts the parking shot.
7. Compare the console logs. Both runs should finish near (14, 113). In our tests the visible run took about 27 seconds and the missing run about 21. The default 60 seconds is a practice limit.

## 3. Make one quick change

During INIT, up/down selects a setting, left/right changes it, and Y resets the menu. START locks the settings for that run. Try **Pulse s** at 0.40 and compare with 0.60. The practice scorer requires 0.50 seconds of continuous feeding in a scoring window. Watch actual RPM, target RPM and feed status. Change one setting per run and write down what happened.

To keep a change, edit the Java defaults. Double Shift in IntelliJ searches by file name. Open [JimothyAutoTemplate.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto/JimothyAutoTemplate.java). Settings are at the top, runAuto() controls the sequence, and shoot() decides when to feed. Stop the application and run **Flower** again after editing Java.

## 4. Create your own OpMode without changing Flower Run

Use your own name everywhere this example uses Sam. Open a terminal at the **repository root**, the directory containing both TeamCode and simulator. If the terminal starts inside simulator, run `cd ..` first.

```powershell
git status -sb
git switch -c student/sam-garden
```

Start from a clean virtual checkout. Keep all three Java files in the package **org.firstinspires.ftc.teamcode.studentauto**.

1. Find [FlowerPaths.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto/FlowerPaths.java). Copy it alongside the original as **SamPaths.java**. Rename its public class to **SamPaths**. Keep the example methods for your first test.
2. Next to JimothyAutoTemplate.java create **SamAuto.java**. Paste the following. The startPose override tells INIT where your first curve starts. Use a different name for your path variable so the example's paths stay separate.

```java
package org.firstinspires.ftc.teamcode.studentauto;

import com.pedropathing.math.Pose;

public class SamAuto extends JimothyAutoTemplate {
    private final SamPaths route = new SamPaths();

    @Override public Pose startPose() {
        return route.path1().get(0);
    }

    @Override protected void runAuto() {
        drive.timeout = pathTimeout;
        action = "Opening shot";
        shoot(openingRpm, false);

        action = "Garden";
        intake.start();
        drive.follow(route.path1());
        time.waitSeconds(gardenSeconds);
        intake.stop();

        drive.turnTo(270);
        action = "Under the hive";
        drive.follow(route.path2());
        drive.follow(route.path3());

        if (camera.waitForTarget(tagTimeout)
                && time.remainingSeconds() > shootSeconds + parkReserve) {
            action = "Shoot at tipped hive";
            shoot(hiveRpm, true);
        }

        action = "Park";
        drive.follow(route.path6());
    }
}
```

3. Next to [FlowerRun.java](simulator/src/FlowerRun.java) in **simulator/src**, create **SamRun.java**. This registers your own menu entry.

```java
package org.firstinspires.ftc.teamcode.studentauto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Sam - Garden")
public class SamRun extends FlowerRun {
    @Override protected JimothyAutoTemplate createAuto() {
        return new SamAuto();
    }
}
```

4. Restart **Flower** and select **Sam - Garden**. This shorter example goes directly to parking after the optional second shot. Run both tag scenarios before replacing the curves.
5. To change just your shooting rule, copy the entire protected shoot method from JimothyAutoTemplate into SamAuto, add @Override and use your own parking reserve calculation. The template's parked flag is private. Keep tick() in timed loops and preserve the finally block that stops the feeder and shooter.

## 5. Design and paste your Pedro paths

1. In the team's Pedro visualizer choose the start pose. The simulator uses a 144-inch square. Bottom left is (0,0), east is 0°, north is 90°. Leave clearance for the whole 18-inch robot when turning.
2. Add a separate segment wherever the code should start or stop an action. Drag control points to bend a curve. Use constant heading to face one way, linear to turn between angles, or tangent to face along travel.
3. Draw a direct parking option from the tag decision point. Check that every possible next segment starts at the previous endpoint. For the supplied Flower Run the long route uses 1, 2, 3, 4, 5 and the shortcut uses 1, 2, 3, 6.
4. Export Java. Copy only the **inside** of the exported Paths class, from the PoseFactory declaration through the closing brace of the last path method. Leave out the imports, public class Paths line and final outer brace.
5. In **SamPaths.java**, replace the old contents below PASTE HERE. Keep the existing package, imports, class name and last brace. No conversion script is needed.
6. Update **SamAuto.java** to call the methods you actually exported. For example, if your parking segment is path4(), replace route.path6() with route.path4(). Remove unused calls. If the first path has a new name, update startPose() too.
7. Run your own OpMode with Show path enabled. Check the start, every turn, collector timing and final footprint. Try **Visible**, **Missing**, **Delayed 1s** and **Lost after 1s**. Watch for drive timeouts.

The simulator uses Pedro geometry and headings with a custom position controller. Tags and arm position are simulated. Scoring uses approximate position and heading windows in BioBuzzGame.java. A new shooting location may score zero even when the motor runs correctly. Practice scores do not predict real shot distance or official parking points. The physical robot still needs a hardware adapter and calibration.

## 6. Use Codex if you want help

Open the entire Jimothy-virtual checkout in Codex. Start on your student branch. Attach your own Pedro Java export and try this prompt.

> Check my current branch first. Work only on student/sam-garden. Read STUDENT_GUIDE.md and the Flower Run example. Create or update SamPaths, SamAuto and SamRun using my attached Pedro export. Preserve its positions and headings. Tell me if two segments do not connect. Start intake on the first curve and stop it at the end. Wait up to two seconds for a tag at my decision point. Use my shortcut to park if the tag is missing. Ask me which segment to use if that is unclear. Keep Flower Run and main unchanged. Compile my files and tell me what you tested. Do not push.

For debugging, include the console output, a screenshot with Show path enabled, the expected motion and the first place the robot went wrong. Review the changes before accepting them.

## 7. Check and share

From the repository root, run `.\simulator\run.ps1 -Check` on Windows. This compiles the student files and checks **the original Flower Run** in two simulator runs. Test your own OpMode manually as well. If JavaFX is missing, check that both java and javac use Liberica 17 Full. If your OpMode is missing, check its annotation, package and class name, then restart the application.

When ready, replace Sam and the branch below with your own names.

```powershell
git status -sb
$team = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto"
git add "$team/SamPaths.java" "$team/SamAuto.java" simulator/src/SamRun.java
git diff --cached --stat
git commit -m "Add Sam garden route and tag fallback"
git push -u origin student/sam-garden
```

On GitHub open a pull request with **base = virtual** and **compare = student/sam-garden**. Include the two route times and a screenshot. Check the base branch before submitting so your practice code stays separate from main.

