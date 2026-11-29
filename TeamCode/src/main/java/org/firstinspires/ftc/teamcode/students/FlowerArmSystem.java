package org.firstinspires.ftc.teamcode.students;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Reusable controller for the flower-arm servo. */
public class FlowerArmSystem {
    public static final double UP_POSITION = 0.50;
    public static final double DOWN_POSITION = 0.05;

    private final Servo flowerArm;

    public FlowerArmSystem(HardwareMap hardwareMap) {
        flowerArm = hardwareMap.get(Servo.class, "flower_arm");
        flowerArm.setDirection(Servo.Direction.REVERSE);
        raiseFlowerArm();
    }

    public void raiseFlowerArm() {
        flowerArm.setPosition(UP_POSITION);
    }

    public void lowerFlowerArm() {
        flowerArm.setPosition(DOWN_POSITION);
    }

}
