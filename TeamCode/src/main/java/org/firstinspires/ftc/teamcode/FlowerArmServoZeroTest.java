package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Flower Arm Servo Zero Test", group = "Tests")
public class FlowerArmServoZeroTest extends OpMode {
    private static final int STEPS_PER_TRAVEL = 100;
    private final Servo[] servos = new Servo[2];
    private final int[] commandedSteps = {-1, -1};
    private int selected;
    private boolean aHeld;
    private boolean leftBumperHeld;
    private boolean rightBumperHeld;
    private boolean dpadUpHeld;
    private boolean dpadDownHeld;

    @Override
    public void init() {
        Servo first = hardwareMap.tryGet(Servo.class, "flower_arm");
        Servo second = hardwareMap.tryGet(Servo.class, "flower_arm_2");
        servos[0] = atPort(first, second, 5);
        servos[1] = atPort(first, second, 1);
        showStatus();
    }

    @Override
    public void start() {
        rememberButtons();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) {
            selected = 0;
        } else if (gamepad1.dpad_right) {
            selected = 1;
        }

        if (servos[0] != null && gamepad1.dpad_up && !dpadUpHeld) {
            stepPortFive(1);
        } else if (servos[0] != null && gamepad1.dpad_down && !dpadDownHeld) {
            stepPortFive(-1);
        } else if (servos[selected] != null) {
            int steps = commandedSteps[selected];
            if (gamepad1.a && !aHeld) {
                command(0);
            } else if (gamepad1.right_bumper && !rightBumperHeld && steps >= 0) {
                command(Math.min(STEPS_PER_TRAVEL, steps + 1));
            } else if (gamepad1.left_bumper && !leftBumperHeld && steps > 0) {
                command(steps - 1);
            }
        }
        rememberButtons();
        showStatus();
    }

    private Servo atPort(Servo first, Servo second, int port) {
        boolean firstMatches = first != null && first.getPortNumber() == port;
        boolean secondMatches = second != null && second.getPortNumber() == port;
        if (firstMatches == secondMatches) {
            return null;
        }
        return firstMatches ? first : second;
    }

    private void command(int steps) {
        Servo servo = servos[selected];
        servo.setDirection(Servo.Direction.FORWARD);
        servo.setPosition((double) steps / STEPS_PER_TRAVEL);
        commandedSteps[selected] = steps;
    }

    private void stepPortFive(int delta) {
        selected = 0;
        int steps = commandedSteps[0];
        if (steps >= 0) {
            command(Math.max(0, Math.min(STEPS_PER_TRAVEL, steps + delta)));
        }
    }

    private void rememberButtons() {
        aHeld = gamepad1.a;
        leftBumperHeld = gamepad1.left_bumper;
        rightBumperHeld = gamepad1.right_bumper;
        dpadUpHeld = gamepad1.dpad_up;
        dpadDownHeld = gamepad1.dpad_down;
    }

    private void showStatus() {
        telemetry.addLine("Disconnect both servo linkages before testing.");
        telemetry.addLine("D-pad left/right selects port 5/1. A commands 0.00.");
        telemetry.addLine("D-pad up/down steps port 5 +/− 0.01 after A.");
        telemetry.addLine("Bumpers step -/+ 0.01. Use A first to establish zero.");
        showServo(0, "Control Hub port 5");
        showServo(1, "Expansion Hub port 1");
        telemetry.update();
    }

    private void showServo(int index, String label) {
        String caption = (selected == index ? "> " : "") + label;
        Servo servo = servos[index];
        int steps = commandedSteps[index];
        if (servo == null) {
            telemetry.addData(caption, "Check flower_arm / flower_arm_2 in robot config");
        } else {
            String status = steps < 0 ? "Awaiting command"
                    : steps == 0 ? "0.00 commanded (ZERO)"
                    : String.format(java.util.Locale.US, "%.2f commanded", (double) steps / STEPS_PER_TRAVEL);
            telemetry.addData(caption, "%s | %s", status, servo.getConnectionInfo());
        }
    }
}
