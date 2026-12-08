package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/**
 * Switch the Limelight between AprilTags and balls, and show what it sees on the Driver Station.
 *
 *   A : AprilTag pipeline (pipeline 0)
 *   B : Ball pipeline     (pipeline 1)
 *
 * Works during init and after START.
 */
@TeleOp(name = "Vision Test", group = "Test")
public class VisionTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Vision vision = new Vision(hardwareMap, Alliance.BLUE);
        vision.start();

        while (!isStopRequested()) {
            if (gamepad1.a) vision.setMode(Vision.Mode.APRILTAGS);
            if (gamepad1.b) vision.setMode(Vision.Mode.BALLS);
            vision.update();

            telemetry.addLine("A = AprilTags    B = Balls");
            telemetry.addData("Mode", "%s %s", vision.getMode(),
                    vision.isModeReady() ? "(ready)" : "(switching...)");
            LLResult raw = vision.getRawResult();
            telemetry.addData("Limelight on", raw == null ? "no data"
                    : "pipeline " + raw.getPipelineIndex() + " (" + raw.getPipelineType() + ")");

            if (vision.getMode() == Vision.Mode.APRILTAGS) {
                telemetry.addData("AprilTags", vision.getVisibleTags().size());
                for (LLResultTypes.FiducialResult tag : vision.getVisibleTags()) {
                    Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
                    double dist = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                    telemetry.addData("  Tag " + tag.getFiducialId(), "tx=%.1f  ty=%.1f  dist=%.2f m",
                            tag.getTargetXDegrees(), tag.getTargetYDegrees(), dist);
                }
            } else {
                telemetry.addData("Balls", vision.getBalls().size());
                for (Vision.Ball ball : vision.getBalls()) {
                    telemetry.addData("  " + ball.color, "tx=%.1f  ty=%.1f  dist=%.1f in",
                            ball.tx, ball.ty, ball.distanceInches());
                }
            }
            telemetry.update();
        }

        vision.stop();
    }
}
