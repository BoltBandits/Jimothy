package org.firstinspires.ftc.teamcode.bigj;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.RobotHookups;

@TeleOp(name = "Big J Turret Test", group = "Big J Tests")
public class BigJTurretTest extends LinearOpMode {
    private static final double TEST_POWER = 0.35;
    private static final double PULSE_SECONDS = 0.25;

    @Override
    public void runOpMode() {
        CRServo turret = hardwareMap.tryGet(CRServo.class, RobotHookups.Names.TURRET);
        if (turret == null) {
            telemetry.addLine("Configure Expansion Hub port 4 as a Continuous Rotation Servo named turret.");
            telemetry.update();
            waitForStart();
            return;
        }

        turret.setPower(0.0);
        telemetry.addLine("After START, tap gamepad 2 D-pad left or right for one short pulse.");
        telemetry.update();
        waitForStart();

        boolean previousPressed = gamepad2.dpad_left || gamepad2.dpad_right;
        double pulseEnd = 0.0;
        double power = 0.0;
        try {
            while (opModeIsActive()) {
                boolean left = gamepad2.dpad_left;
                boolean right = gamepad2.dpad_right;
                boolean pressed = left || right;
                double now = getRuntime();
                if (left != right && !previousPressed) {
                    pulseEnd = now + PULSE_SECONDS;
                    power = left ? -TEST_POWER : TEST_POWER;
                } else if (left && right || now >= pulseEnd) {
                    power = 0.0;
                }
                previousPressed = pressed;
                turret.setPower(power);
                telemetry.addData("Commanded turret power", "%+.2f", power);
                telemetry.addLine("Watch the turret during the pulse. Press STOP if it binds.");
                telemetry.update();
                sleep(15);
            }
        } finally {
            turret.setPower(0.0);
        }
    }
}
