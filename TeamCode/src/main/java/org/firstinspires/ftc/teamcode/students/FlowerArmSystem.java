package org.firstinspires.ftc.teamcode.students;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Commands the flower-arm servos with mirrored directions. */
public class FlowerArmSystem {
    public static final double UP_POSITION = 0.50;
    public static final double DOWN_POSITION = 0.05;

    private final Servo flowerArm;
    private final Servo secondFlowerArm;

    public FlowerArmSystem(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public FlowerArmSystem(HardwareMap hardwareMap, boolean raiseOnInit) {
        flowerArm = hardwareMap.get(Servo.class, "flower_arm");
        flowerArm.setDirection(Servo.Direction.REVERSE);
        secondFlowerArm = hardwareMap.tryGet(Servo.class, "flower_arm_2");
        if (secondFlowerArm != null) {
            secondFlowerArm.setDirection(Servo.Direction.FORWARD);
        }
        if (raiseOnInit) {
            raiseFlowerArm();
        }
    }

    public double upPosition() {
        return secondFlowerArm == null ? UP_POSITION : 1.00;
    }

    public double downPosition() {
        return secondFlowerArm == null ? DOWN_POSITION : 0.57;
    }

    public void raiseFlowerArm() {
        setPosition(upPosition());
    }

    public void lowerFlowerArm() {
        setPosition(downPosition());
    }

    private void setPosition(double position) {
        flowerArm.setPosition(position);
        if (secondFlowerArm != null) {
            secondFlowerArm.setPosition(position);
        }
    }

}
