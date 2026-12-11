package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Turret implements Mechanism {

    private final NextServo servo = Hardware.turretServo;
    private double currentPosition = 0;
    private double defaultPosition = 0.455;
    private double targetPosition = defaultPosition;
    private boolean shouldHoldTarget = true;

    @Override
    public void periodic() {
        currentPosition = servo.getPosition();
        Telemetry.log("Turret/Position", currentPosition);
        Telemetry.log("Turret/TargetPosition", targetPosition);
        Telemetry.log("Turret/IsHoldingTarget", shouldHoldTarget);
        if (shouldHoldTarget) {
            servo.setPosition(targetPosition);
        }
    }

    public void setTargetPosition(double position) {
        targetPosition = position;
    }

    public void setShouldHoldTarget(boolean shouldHold) {
        shouldHoldTarget = shouldHold;
    }

    public Command holdTarget(boolean shouldHold){
        return instant(()-> {
            setShouldHoldTarget(shouldHold);
        });
    }

    public Command toggleHoldTarget() {
        return instant(() -> shouldHoldTarget = !shouldHoldTarget);
    }
}
