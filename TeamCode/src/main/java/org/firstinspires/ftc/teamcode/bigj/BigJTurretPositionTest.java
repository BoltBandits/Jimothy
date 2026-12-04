package org.firstinspires.ftc.teamcode.bigj;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotHookups;

@TeleOp(name = "Big J Turret Position Test", group = "Big J Tests")
public class BigJTurretPositionTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo turret = hardwareMap.tryGet(Servo.class, RobotHookups.Names.TURRET);
        if (turret == null) {
            telemetry.addLine("Configure turret as a positional Servo.");
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addLine("Gamepad 2: hold D-pad left or right briefly for a position test.");
        telemetry.update();
        waitForStart();

        boolean ready = false;
        while (opModeIsActive()) {
            boolean left = gamepad2.dpad_left;
            boolean right = gamepad2.dpad_right;
            if (!left && !right) {
                ready = true;
            }
            if (ready && left != right) {
                double target = left ? 0.48 : 0.52;
                turret.setPosition(target);
                telemetry.addData("Last position test", "%.2f", target);
                telemetry.update();
                sleep(250);
                if (opModeIsActive()) {
                    turret.setPosition(0.50);
                }
                ready = false;
            }
            idle();
        }
    }
}
