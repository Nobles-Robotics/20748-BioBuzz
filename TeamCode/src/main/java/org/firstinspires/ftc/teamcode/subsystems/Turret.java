package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Turret implements Mechanism {

    private final NextServo servo = Hardware.turretServo;
    private double currentPosition = 0;
    private double targetPosition = 0;
    private double defaultPosition = 0.455;
    private boolean shouldHoldDefaultPosition = true;

    @Override
    public void periodic() {
        currentPosition = servo.getPosition();
        Telemetry.log("Turret/Position", currentPosition);
        Telemetry.log("Turret/IsHoldingDefault", shouldHoldDefaultPosition);
        if (shouldHoldDefaultPosition) {
            servo.setPosition(defaultPosition);
        }
    }

    public void setTargetPosition(double position) {
        targetPosition = position;
    }

    public void setShouldHoldDefaultPosition(boolean shouldHold) {
        shouldHoldDefaultPosition = shouldHold;
    }

    public Command holdDefault(boolean shouldHold){
        return instant(()-> {
            setShouldHoldDefaultPosition(shouldHold);
        });
    }

    public Command toggleHoldDefault() {
        return instant(() -> shouldHoldDefaultPosition = !shouldHoldDefaultPosition);
    }
}
