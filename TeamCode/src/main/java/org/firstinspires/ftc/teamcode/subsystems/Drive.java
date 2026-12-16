package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;
import dev.nextftc.control.drive.DriveInput;
import dev.nextftc.control.drive.MecanumKinematics;
import dev.nextftc.control.drive.MecanumWheelPowers;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Hardware;

public class Drive implements Mechanism {
    private final NextMotor frontLeft = Hardware.frontLeft;
    private final NextMotor frontRight = Hardware.frontRight;
    private final NextMotor backLeft = Hardware.backLeft;
    private final NextMotor backRight = Hardware.backRight;
    private final MecanumKinematics kinematics = new MecanumKinematics();

    public Drive(){
        frontRight.setDirection(NextMotor.Direction.REVERSE);
        backRight.setDirection(NextMotor.Direction.REVERSE);

    }

    public void startDrive(Gamepad gamepad) {
        DriveCommands.mecanumDrive(frontLeft, frontRight, backLeft, backRight, gamepad).schedule();
    }

    /**
     * Drives from code instead of a gamepad, with the same mixing as teleop (powers -1..1):
     * forward = like pushing the left stick up, strafeRight = left stick right,
     * turnClockwise = right stick right.
     */
    public void driveRobotCentric(double forward, double strafeRight, double turnClockwise) {
        MecanumWheelPowers p = kinematics.calculate(new DriveInput(forward, strafeRight, turnClockwise));
        frontLeft.setThrottle(p.getFrontLeft());
        frontRight.setThrottle(p.getFrontRight());
        backLeft.setThrottle(p.getBackLeft());
        backRight.setThrottle(p.getBackRight());
    }

    public void stop() {
        driveRobotCentric(0, 0, 0);
    }

    @Override
    public void periodic() {
        Telemetry.log("Drive/Scalar", DriveCommands.getScalar());
    }

    public void reset() {
        DriveCommands.setScalar(1.0);
    }
}
