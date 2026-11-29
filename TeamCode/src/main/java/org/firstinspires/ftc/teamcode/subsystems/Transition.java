package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Transition implements Mechanism {
    public enum TransitionMotorState {
        FORWARD(1.0),
        REVERSE(-1.0),
        OFF(0.0);

        private final Double throttle;
        TransitionMotorState(Double throttle) {
            this.throttle = throttle;
        }
        public Double getThrottle() {
            return throttle;
        }
    }

    public enum TransitionServoState {
        HIGH(0.66),
        LOW(0.33);
        private final Double position;

        TransitionServoState(Double position) {
            this.position = position;
        }
        public Double getPosition() {
            return position;
        }
    }

    private TransitionMotorState motorState = TransitionMotorState.OFF;

    private final NextMotor motor = Hardware.transitionMotor;
    private final NextServo servo = Hardware.transitionServo;

    private double servoTarget = TransitionServoState.LOW.getPosition();


    @Override
    public void periodic() {
        motor.setThrottle(motorState.getThrottle());
        servo.setPosition(servoTarget);
        Telemetry.log("Transition/Motor", motorState.name());
        Telemetry.log("Transition/Servo", servoTarget);
    }

    public Command setMotorState(TransitionMotorState newState) {
        return instant(() -> motorState = newState);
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
        motorState = TransitionMotorState.OFF;
        servoTarget = TransitionServoState.LOW.getPosition();
    }
}
