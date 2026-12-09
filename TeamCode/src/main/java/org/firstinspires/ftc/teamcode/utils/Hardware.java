package org.firstinspires.ftc.teamcode.utils;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;

public class Hardware {
    private static final double SERVO_CACHE_TOLERANCE = 0.001;

    public static final NextMotor frontLeft = new NextMotor(RobotController.controlHub(), 0);
    public static final NextMotor frontRight = new NextMotor(RobotController.controlHub(), 1);
    public static final NextMotor backLeft = new NextMotor(RobotController.controlHub(), 2);
    public static final NextMotor backRight =  new NextMotor(RobotController.controlHub(), 3);
    public static final NextMotor intakeMotor = new NextMotor(RobotController.expansionHub(), 0);
    public static final NextMotor transitionMotor = new NextMotor(RobotController.expansionHub(), 2);
    public static final NextMotor shooterMotor = new NextMotor(RobotController.expansionHub(), 1);
    public static final NextServo transitionServo =
            new NextServo(RobotController.controlHub(), 1, SERVO_CACHE_TOLERANCE);
    public static final NextServo turretServo =
            new NextServo(RobotController.controlHub(), 3, SERVO_CACHE_TOLERANCE);

}
