package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/**
 * Shows everything the Limelight sees on the Driver Station AND on your computer.
 *
 * Computer: connect to the robot's Wi-Fi and open Panels at http://192.168.43.1:8001
 * (Telemetry tab for the readout, Graph tab for the numeric "LL/..." values).
 *
 * AprilTag mode only counts 36h11 tags 34-37. Pipeline 0 in the Limelight web UI
 * (http://192.168.43.1:5801) must be an AprilTag pipeline with family 36h11.
 *
 * Pose estimation modes (same as tools/limelight_live.py):
 *   STRIP (default) : every visible strip tag estimates the camera position; tags that
 *                     disagree are rejected and the rest averaged. Origin = strip center.
 *   SINGLE TAG      : camera position relative to one tag only, for comparison.
 *
 * Controls (gamepad1):
 *   A               : AprilTag mode (pipeline 0)
 *   B               : Ball mode (pipeline 1)
 *   X               : switch pose mode, STRIP <-> SINGLE TAG
 *   Y               : flip strip direction (use if tags disagree by about their spacing)
 *   D-pad up / down : SINGLE TAG mode: cycle the tracked tag through 34-37
 */
@TeleOp(name = "Vision Test", group = "Test")
public class VisionTest extends LinearOpMode {

    private static final int FIRST_TAG = 34;
    private static final int LAST_TAG = 37;

    @Override
    public void runOpMode() {
        // Everything written to `out` goes to both the Driver Station and Panels.
        // `panels` is Panels only, for numbers to graph without cluttering the Driver Station.
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        Telemetry out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        Vision vision = new Vision(hardwareMap, Alliance.BLUE);
        vision.setTagFilter(34, 35, 36, 37);
        vision.setTrackedTag(FIRST_TAG);
        vision.setPoseMode(Vision.PoseMode.STRIP);
        vision.start();

        boolean lastUp = false, lastDown = false, lastX = false, lastY = false;

        // Show live data during init too, so you can check the camera before pressing START
        while (opModeInInit()) {
            vision.update();
            out.addLine("Press START. A = AprilTags, B = balls, X = strip/single, Y = flip-x, D-pad = tag.");
            report(vision, out, panels);
        }

        while (opModeIsActive()) {
            // Switch camera mode (setMode ignores repeats, so holding the button is fine)
            if (gamepad1.a) vision.setMode(Vision.Mode.APRILTAGS);
            if (gamepad1.b) vision.setMode(Vision.Mode.BALLS);

            // Cycle the tracked tag through 34-37 on button press (not hold)
            if (gamepad1.dpad_up && !lastUp) vision.setTrackedTag(nextTag(vision.getTrackedTagId(), +1));
            if (gamepad1.dpad_down && !lastDown) vision.setTrackedTag(nextTag(vision.getTrackedTagId(), -1));
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // Pose mode and strip flip, on button press (not hold)
            if (gamepad1.x && !lastX) {
                vision.setPoseMode(vision.getPoseMode() == Vision.PoseMode.STRIP
                        ? Vision.PoseMode.SINGLE_TAG : Vision.PoseMode.STRIP);
            }
            if (gamepad1.y && !lastY) vision.setStripFlipX(!vision.isStripFlipX());
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            vision.update();
            report(vision, out, panels);
        }

        vision.stop();
    }

    /** Readable telemetry to both screens, plus plain numbers to Panels for graphing. */
    private static void report(Vision vision, Telemetry out, TelemetryManager panels) {
        vision.addTelemetry(out);

        if (vision.getMode() == Vision.Mode.APRILTAGS && vision.isTagVisible()) {
            panels.addData("LL/tagX", vision.getTagX());
            panels.addData("LL/tagY", vision.getTagY());
            panels.addData("LL/tagZ", vision.getTagZ());
            panels.addData("LL/tagYaw", vision.getTagYaw());
            panels.addData("LL/tagRange", vision.getTagRange());
            panels.addData("LL/tagRangeRate", vision.getTagRangeRate());
            panels.addData("LL/tagSpeed", vision.getTagSpeed());
            panels.addData("LL/tagsUsed", vision.getTagsUsed());
            panels.addData("LL/spreadMm", vision.getSpread() * 1000);
            double[] noise = vision.getNoiseMm();
            if (noise != null) {
                panels.addData("LL/noiseXmm", noise[0]);
                panels.addData("LL/noiseYmm", noise[1]);
                panels.addData("LL/noiseZmm", noise[2]);
            }
        }
        Vision.Ball ball = vision.getClosestBall();
        if (ball != null) {
            panels.addData("LL/ballTx", ball.tx);
            panels.addData("LL/ballTy", ball.ty);
            panels.addData("LL/ballDistIn", ball.distanceInches());
        }

        out.update();   // sends to Panels and the Driver Station
    }

    /** Steps through FIRST_TAG..LAST_TAG, wrapping around at either end. */
    private static int nextTag(int current, int step) {
        int count = LAST_TAG - FIRST_TAG + 1;
        int index = Math.floorMod(current - FIRST_TAG + step, count);
        return FIRST_TAG + index;
    }
}
