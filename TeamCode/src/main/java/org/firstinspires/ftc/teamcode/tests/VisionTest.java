package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/**
 * Shows everything the Limelight sees on the Driver Station.
 *
 * Controls (gamepad1):
 *   A               : AprilTag mode (pipeline 0)
 *   B               : Ball mode (pipeline 1)
 *   D-pad up / down : change which AprilTag ID is tracked
 */
@TeleOp(name = "Vision Test", group = "Test")
public class VisionTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Vision vision = new Vision(hardwareMap, Alliance.BLUE);
        vision.start();

        boolean lastUp = false, lastDown = false;

        // Show live data during init too, so you can check the camera before pressing START
        while (opModeInInit()) {
            vision.update();
            telemetry.addLine("Press START. A = AprilTags, B = balls, D-pad up/down = tracked tag.");
            vision.addTelemetry(telemetry);
            telemetry.update();
        }

        while (opModeIsActive()) {
            // Switch camera mode (setMode ignores repeats, so holding the button is fine)
            if (gamepad1.a) vision.setMode(Vision.Mode.APRILTAGS);
            if (gamepad1.b) vision.setMode(Vision.Mode.BALLS);

            // Change tracked tag on button press (not hold)
            if (gamepad1.dpad_up && !lastUp) vision.setTrackedTag(vision.getTrackedTagId() + 1);
            if (gamepad1.dpad_down && !lastDown) vision.setTrackedTag(vision.getTrackedTagId() - 1);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            vision.update();
            vision.addTelemetry(telemetry);
            telemetry.update();
        }

        vision.stop();
    }
}
