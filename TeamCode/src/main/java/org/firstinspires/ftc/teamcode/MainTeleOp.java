package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.commands.Commands;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Transition;
import org.firstinspires.ftc.teamcode.utils.Alliance;

@NextTeleop(name = "MainTeleOp", group = "TeleOp")
public class MainTeleOp extends NextOpMode {

    private static final double SHOOTER_TARGET_RPM = 3000;

    public CommandGamepad gp1 = new CommandGamepad(gamepad1);
    private final Robot robot;

    public MainTeleOp(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;

        gp1.leftBumper().whileTrue(
                Commands.infinite(() -> DriveCommands.setScalar(0.4))
                        .setEnd(end -> DriveCommands.setScalar(1.0))
        );

        gp1.rightTrigger().isOver(0.3)
                .onTrue(robot.intake.setState(Intake.IntakeState.FORWARD))
                .onFalse(robot.intake.setState(Intake.IntakeState.OFF));
        gp1.leftTrigger().isOver(0.3)
                .onTrue(robot.intake.setState(Intake.IntakeState.REVERSE))
                .onFalse(robot.intake.setState(Intake.IntakeState.OFF));

        gp1.rightBumper()
                .onTrue(robot.transition.setMotorState(Transition.TransitionMotorState.FORWARD))
                .onFalse(robot.transition.setMotorState(Transition.TransitionMotorState.OFF));
        gp1.back()
                .onTrue(robot.transition.setMotorState(Transition.TransitionMotorState.REVERSE))
                .onFalse(robot.transition.setMotorState(Transition.TransitionMotorState.OFF));
        gp1.y().onTrue(robot.transition.setServoState(Transition.TransitionServoState.HIGH));
        gp1.a().onTrue(robot.transition.setServoState(Transition.TransitionServoState.LOW));

        gp1.x().onTrue(Commands.instant(() -> robot.shooter.setTargetVelocity(SHOOTER_TARGET_RPM)));
        gp1.dpadUp().onTrue(robot.shooter.setThrottle(1.0));
        gp1.dpadDown().onTrue(robot.shooter.setThrottle(0.5));
        gp1.b().onTrue(robot.shooter.stop());

        gp1.dpadRight().onTrue(robot.shooter.incrementKS());
        gp1.dpadLeft().onTrue(robot.shooter.decrementKS());
    }

    @Override
    public void disabledPeriodic(){
        Telemetry.log("Alliance", Robot.currentAlliance.name());
        if (gamepad1.dpad_left) {
            Robot.currentAlliance = Alliance.BLUE;
        }
        if (gamepad1.dpad_right) {
            Robot.currentAlliance = Alliance.RED;
        }
    }

    @Override
    public void start() {
        robot.reset();
        robot.drive.startDrive(gamepad1);
    }

    @Override
    public void periodic() {
        Telemetry.log("Status", "Running");
    }

    /*
    Blaze?
    @Override
    public void onExpansionHubBulkData() {
        //Run PID loops here
    }
    */
}
