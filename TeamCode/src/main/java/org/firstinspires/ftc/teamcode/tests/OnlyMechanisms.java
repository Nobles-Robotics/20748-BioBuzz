package org.firstinspires.ftc.teamcode.tests;

import androidx.annotation.NonNull;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * A NextFTC robot made of just some of Robot's mechanisms, for test OpModes:
 * {@code super(new OnlyMechanisms(robot.vision), ...)}. Mechanisms left out are never ticked, so a
 * test doesn't touch (or crash on) hardware it doesn't use, e.g. the shooter on the Expansion Hub.
 *
 * Package-private on purpose: NextFTC's scanner only picks up PUBLIC NextRobot classes, so this
 * doesn't compete with Robot.
 */
class OnlyMechanisms implements NextRobot {
    private final Set<Mechanism> mechanisms;

    OnlyMechanisms(Mechanism... mechanisms) {
        this.mechanisms = Collections.unmodifiableSet(new LinkedHashSet<>(List.of(mechanisms)));
    }

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }
}
