package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

import static dev.nextftc.units.Units.RotationsPerMinute;

public class Shooter implements Mechanism {

    private final NextMotor motor = Hardware.shooterMotor;
    private final double TOLERANCE = 25;
    private final double kV = 0.000043;
    private final double kP = 0.00025;
    private final double kI = 0.01;
    private double kS = 0.16;
    private double currentVelocity = 0.0;
    private double targetVelocity = 0.0;
    private boolean velocityControlled = false;

    public Shooter() {
        motor.getVelocityConstants().setKV(kV);
        motor.getVelocityConstants().setKS(kS);
        motor.getVelocityConstants().setKP(kP);
        motor.getVelocityConstants().setKI(kI);
        motor.setDirection(NextMotor.Direction.REVERSE);
    }

    @Override
    public void periodic() {
        currentVelocity = motor.getEncoderVelocity().into(RotationsPerMinute);
        Telemetry.log("Shooter/kS", kS);
        Telemetry.log("Shooter/TargetRPM", targetVelocity);
        Telemetry.log("Shooter/VelocityRPM", currentVelocity);
        Telemetry.log("Shooter/AtVelocity", isAtVelocity());
        Telemetry.log("Shooter/VelocityMode", velocityControlled);
        Telemetry.log("Shooter/Power", motor.getThrottle());
        PanelsTelemetry.INSTANCE.getTelemetry().addData("ShooterTargetRPM", targetVelocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("ShooterVelocityRPM", currentVelocity);
    }

    private void setTargetVelocity(double newTargetVelocity){
        this.targetVelocity = newTargetVelocity;
        this.velocityControlled = true;
        motor.setVelocitySetpoint(RotationsPerMinute.of(newTargetVelocity));
    }

    public Command setVelocity(double newTargetVelocity){
        return instant(()-> setTargetVelocity(newTargetVelocity));
    }

    public Command setThrottle(double throttle){
        return instant(()-> {
            velocityControlled = false;
            motor.setThrottle(throttle);
        });
    }

    public Command stop(){
        return instant(()-> setTargetVelocity(0));
    }

    public boolean isAtVelocity(){
        return velocityControlled && Math.abs(currentVelocity - targetVelocity) <= TOLERANCE;
    }
    public double getCurrentVelocity(){
        return currentVelocity;
    }

    public Command incrementVelocity(double DELTA){
        return instant(()-> {
            this.targetVelocity += DELTA;
            setTargetVelocity(targetVelocity);
        });
    }
    public Command decrementVelocity(double DELTA){
        return instant(()-> {
            this.targetVelocity -= DELTA;
            setTargetVelocity(targetVelocity);
        });
    }
    public Command incrementKS(){
        return instant(()-> {
            kS += 0.01;
            motor.getVelocityConstants().setKS(kS);
        });
    }
    public Command decrementKS(){
        return instant(()-> {
            kS -= 0.01;
            motor.getVelocityConstants().setKS(kS);
        });
    }

    public void reset(){
        targetVelocity = 0.0;
        velocityControlled = false;
    }
}
