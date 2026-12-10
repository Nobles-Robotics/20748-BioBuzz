package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Transition implements Mechanism {

    public enum TransitionServoState {
        HIGH(0.0),
        LOW(0.35);
        private final Double position;

        TransitionServoState(Double position) {
            this.position = position;
        }
        public Double getPosition() {
            return position;
        }
    }

    private final NextMotor motor = Hardware.transitionMotor;
    private final NextServo servo = Hardware.transitionServo;

    private double servoTarget = TransitionServoState.LOW.getPosition();


    @Override
    public void periodic() {
        servo.setPosition(servoTarget);
        Telemetry.log("Transition/Servo", servoTarget);
    }

    public Command setServoState(TransitionServoState newState) {
        return instant(() -> servoTarget = newState.getPosition());
    }

    public Command incrementServoPosition(){
        return instant(() -> servoTarget += 0.01);
    }

    public Command decrementServoPosition(){
        return instant(() -> servoTarget -= 0.01);
    }

    public void reset() {
        servoTarget = TransitionServoState.LOW.getPosition();
    }
}
