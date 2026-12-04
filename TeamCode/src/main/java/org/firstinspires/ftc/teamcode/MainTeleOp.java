package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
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

    public CommandGamepad gp1 = new CommandGamepad(gamepad1);
    public CommandGamepad gp2 = new CommandGamepad(gamepad2);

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
                .onTrue(robot.intake.setState(Intake.IntakeState.FORWARD_SLOW))
                .onFalse(robot.intake.setState(Intake.IntakeState.OFF));
        gp1.back()
                .onTrue(robot.transition.setMotorState(Transition.TransitionMotorState.REVERSE))
                .onFalse(robot.transition.setMotorState(Transition.TransitionMotorState.OFF));
        gp1.y().onTrue(robot.transition.setServoState(Transition.TransitionServoState.HIGH));
        gp1.a().onTrue(robot.transition.setServoState(Transition.TransitionServoState.LOW));

        gp1.x().onTrue(robot.shooter.setVelocity(14700));
        gp1.dpadUp().onTrue(robot.shooter.setThrottle(1.00));
        gp1.dpadDown().onTrue(robot.shooter.setThrottle(0));
        gp1.b().onTrue(robot.shooter.stop());

        gp1.dpadRight().onTrue(robot.shooter.incrementKS());
        gp1.dpadLeft().onTrue(robot.shooter.decrementKS());

        gp2.dpadRight().onTrue(robot.shooter.incrementVelocity(100));
        gp2.dpadLeft().onTrue(robot.shooter.decrementVelocity(100));
        gp2.dpadUp().onTrue(robot.shooter.incrementVelocity(1000));
        gp2.dpadDown().onTrue(robot.shooter.decrementVelocity(1000));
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
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    /*
    Blaze?
    @Override
    public void onExpansionHubBulkData() {
        //Run PID loops here
    }
    */
}
