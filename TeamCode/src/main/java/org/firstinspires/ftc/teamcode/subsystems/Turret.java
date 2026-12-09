package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Turret implements Mechanism {

    private final NextServo servo = Hardware.turretServo;
    private double currentPosition = 0;
    private double targetPosition = 0.455;
    private boolean shouldHoldPosition = true;

    @Override
    public void periodic() {
        currentPosition = servo.getPosition();
        if (shouldHoldPosition) {
            servo.setPosition(targetPosition);
        }
    }
}
