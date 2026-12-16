package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * Switch the Limelight between AprilTags and balls, and show what it sees on the Driver Station.
 *
 *   A : AprilTag pipeline (pipeline 0)
 *   B : Ball pipeline     (pipeline 1)
 *
 * Works during init and after START.
 */
@NextTeleop(name = "Vision Test", group = "Test")
public class VisionTest extends NextOpMode {

    private final Vision vision;

    public VisionTest(Robot robot) {
        // Only vision runs here (no shooter etc.). robot.vision as a hook: it connects to the
        // Limelight and updates itself every loop.
        super(new OnlyMechanisms(robot.vision), BulkReadHook.INSTANCE, robot.vision);
        vision = robot.vision;
    }

    @Override
    public void disabledPeriodic() {
        loop();
    }

    @Override
    public void periodic() {
        loop();
    }

    private void loop() {
        if (gamepad1.a) vision.setMode(Vision.Mode.APRILTAGS);
        if (gamepad1.b) vision.setMode(Vision.Mode.BALLS);

        Telemetry.log("Buttons", "A = AprilTags    B = Balls");
        Telemetry.log("Mode", vision.getMode() + (vision.isModeReady() ? " (ready)" : " (switching...)"));
        LLResult raw = vision.getRawResult();
        Telemetry.log("Limelight on", raw == null ? "no data"
                : "pipeline " + raw.getPipelineIndex() + " (" + raw.getPipelineType() + ")");

        if (vision.getMode() == Vision.Mode.APRILTAGS) {
            Telemetry.log("AprilTags", vision.getVisibleTags().size());
            for (LLResultTypes.FiducialResult tag : vision.getVisibleTags()) {
                Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
                double dist = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                Telemetry.log("  Tag " + tag.getFiducialId(), String.format("tx=%.1f  ty=%.1f  dist=%.2f m",
                        tag.getTargetXDegrees(), tag.getTargetYDegrees(), dist));
            }

            // Hive cell center, relative to the camera (x right, y down, z forward)
            if (vision.seesHive()) {
                Telemetry.log("Hive (in)", String.format("x=%+.1f  y=%+.1f  z=%+.1f",
                        vision.getHiveXInches(), vision.getHiveYInches(), vision.getHiveZInches()));
                Telemetry.log("Hive aim", String.format("tx=%.1f  ty=%.1f  dist=%.1f in  (%d tags)",
                        vision.getHiveTx(), vision.getHiveTy(), vision.getHiveDistanceInches(),
                        vision.getHiveTagsUsed()));
                double check = vision.getHiveRotationCheckMm();
                Telemetry.log("Hive rotation check", String.format("%.0f mm %s", check,
                        check > Vision.HIVE_ROTATION_CHECK_MM ? "!! rotation suspect" : "ok"));
            } else {
                Telemetry.log("Hive", "no strip tags (34-37) in view");
            }
        } else {
            Telemetry.log("Balls", vision.getBalls().size());
            int i = 1;
            for (Vision.Ball ball : vision.getBalls()) {
                Telemetry.log("  " + i++ + " " + ball.color, String.format("tx=%.1f  ty=%.1f  dist=%.1f in",
                        ball.tx, ball.ty, ball.distanceInches()));
            }
        }
    }
}
