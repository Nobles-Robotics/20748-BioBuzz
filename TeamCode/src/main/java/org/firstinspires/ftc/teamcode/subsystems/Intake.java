package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Intake implements Mechanism {
    public enum IntakeState {
        FORWARD(1.0),
        FORWARD_SLOW(.875),
        REVERSE(-1.0),
        OFF(0.0);

        private final Double throttle;
        IntakeState(Double throttle) {
            this.throttle = throttle;
        }
        public Double getThrottle() {
            return throttle;
        }
    }

    public Intake() {
        motor.setDirection(NextMotor.Direction.REVERSE);
    }

    private IntakeState state = IntakeState.OFF;
    private final NextMotor motor = Hardware.intakeMotor;
    public Command setState(IntakeState newState) { return instant(() -> state = newState); }

    @Override
    public void periodic() {
        motor.setThrottle(state.getThrottle());
        Telemetry.log("Intake/State", state.name());
    }

    public void reset() {
        state = IntakeState.OFF;
    }
}
