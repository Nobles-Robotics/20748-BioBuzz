package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;
import com.pedropathing.ivy.Command;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Robot implements NextRobot {

    public Drive drive = new Drive();
    public Intake intake = new Intake();
    public Transition transition = new Transition();
    public Shooter shooter = new Shooter();
    public Turret turret = new Turret();
    /** Limelight. Only connected in OpModes that pass it as a hook: super(robot, ..., robot.vision). */
    public Vision vision = new Vision();
    public static Alliance currentAlliance = Alliance.BLUE;

    private final Set<Mechanism> mechanisms = Collections.unmodifiableSet(
            new LinkedHashSet<>(List.of(drive, intake, transition, shooter, turret, vision)));
    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }
    public Command setAlliance(Alliance newAlliance) {
        return instant(() -> currentAlliance = newAlliance);
    }
    public void reset() {
        drive.reset();
        intake.reset();
        transition.reset();
        shooter.reset();
    }
}
