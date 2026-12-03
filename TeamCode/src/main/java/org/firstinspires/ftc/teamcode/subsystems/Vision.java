package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Vision subsystem for the Limelight 3A.
 *
 * Setup:
 *  1. Plug the Limelight into the Control Hub's USB 3.0 (blue) port.
 *  2. On the Driver Station: Configure Robot -> Scan, name the Ethernet Device "limelight".
 *  3. In the Limelight web UI (http://192.168.43.1:5801), make pipeline 0 an AprilTag pipeline.
 *  4. For ball detection: make pipeline 1 a Python pipeline running tools/snapscripts/ball_detector.py
 *     (python3 tools/ball_live.py --upload does this from a laptop).
 *
 * Modes: the Limelight runs ONE pipeline at a time. Use setMode(Mode.APRILTAGS) or
 * setMode(Mode.BALLS) to switch, then wait for isModeReady() before trusting the data.
 *
 * Usage in an OpMode:
 * <pre>
 *     Vision vision = new Vision(hardwareMap, Alliance.BLUE);
 *     vision.start();
 *     waitForStart();
 *     while (opModeIsActive()) {
 *         vision.update();                 // call ONCE per loop
 *         if (vision.seesGoal()) {
 *             double error = vision.getGoalTx();   // aim the turret until this is ~0
 *         }
 *         if (vision.isTagVisible()) {
 *             double distance = vision.getTagRange();      // meters to the tracked tag
 *             double closing  = vision.getTagRangeRate();  // m/s, negative = getting closer
 *         }
 *
 *         if (gamepad1.b) vision.setMode(Vision.Mode.BALLS);   // switch the camera to balls
 *         Vision.Ball ball = vision.getClosestBall(Vision.BallColor.RED);
 *         if (ball != null) {
 *             double error = ball.tx;                          // aim the intake until this is ~0
 *         }
 *     }
 *     vision.stop();
 * </pre>
 */
public class Vision {
    // ---- Config ----
    public static final String DEVICE_NAME = "limelight"; // must match the robot configuration
    public static final int APRILTAG_PIPELINE = 0;        // pipeline index in the Limelight UI
    public static final int BALL_PIPELINE = 1;            // Python pipeline running ball_detector.py
    public static final long SWITCH_RETRY_MS = 500;       // re-send a pipeline switch if it hasn't taken effect
    public static final int POLL_RATE_HZ = 100;           // how often the SDK asks the Limelight for data
    public static final long MAX_STALENESS_MS = 100;      // ignore results older than this

    // ---- Tag tracking tuning ----
    public static double VELOCITY_SMOOTHING = 0.3;  // 0..1, lower = smoother but slower to react
    public static long TAG_LOST_TIMEOUT_MS = 250;   // tag gone longer than this -> velocity resets to 0
    public static double MAX_FRAME_GAP_S = 0.5;     // ignore bigger gaps between frames when computing velocity

    // ---- DECODE AprilTag IDs ----
    public static final int BLUE_GOAL_TAG = 20;
    public static final int RED_GOAL_TAG = 24;

    /** The obelisk pattern, read from tags 21-23 (G = green, P = purple). */
    public enum Motif {
        GPP(21),
        PGP(22),
        PPG(23);

        public final int tagId;

        Motif(int tagId) {
            this.tagId = tagId;
        }

        /** Returns the motif for a tag ID, or null if the tag isn't an obelisk tag. */
        public static Motif fromTagId(int id) {
            for (Motif m : values()) {
                if (m.tagId == id) return m;
            }
            return null;
        }
    }

    /** What the camera is currently looking for. Each mode is one Limelight pipeline. */
    public enum Mode {
        APRILTAGS(APRILTAG_PIPELINE),
        BALLS(BALL_PIPELINE);

        public final int pipeline;

        Mode(int pipeline) {
            this.pipeline = pipeline;
        }
    }

    /** Ball colors, with the codes and diameters ball_detector.py uses. Keep them in sync. */
    public enum BallColor {
        RED(1, 4.0),
        BLUE(2, 4.0),
        YELLOW(3, 2.5);

        public final int code;
        public final double diameterInches;   // used by Ball.distanceInches()

        BallColor(int code, double diameterInches) {
            this.code = code;
            this.diameterInches = diameterInches;
        }

        static BallColor fromCode(int code) {
            for (BallColor c : values()) {
                if (c.code == code) return c;
            }
            return null;
        }
    }

    /** One detected ball. */
    public static class Ball {
        public final BallColor color;
        public final double tx;           // horizontal angle to the ball center, degrees (+ = right)
        public final double ty;           // vertical angle to the ball center, degrees (+ = up)
        public final double sizeDegrees;  // angular diameter, degrees

        Ball(BallColor color, double tx, double ty, double sizeDegrees) {
            this.color = color;
            this.tx = tx;
            this.ty = ty;
            this.sizeDegrees = sizeDegrees;
        }

        /** Straight-line distance from the camera to the ball center, in inches. */
        public double distanceInches() {
            if (sizeDegrees <= 0.01) return Double.POSITIVE_INFINITY;
            return (color.diameterInches / 2) / Math.tan(Math.toRadians(sizeDegrees / 2));
        }
    }

    // ball_detector.py sends 3 values per ball: colorSize, tx, ty (up to 10 balls).
    // colorSize = color * COLOR_PACK + size, so the color and angular size share one number.
    private static final int VALUES_PER_BALL = 3;
    private static final int COLOR_PACK = 100;

    private final Limelight3A limelight;
    private final Alliance alliance;
    private Mode mode;                               // set in the constructor
    private long lastSwitchRequestMs;
    private LLResult modeResult;                     // latest fresh result from the current mode's pipeline, or null
    private final List<Ball> balls = new ArrayList<>();
    private LLResult result;                         // latest fresh AprilTag result with targets, or null
    private LLResultTypes.FiducialResult goalTag;    // our alliance's goal tag, or null
    private boolean usingMegaTag2 = false;

    // ---- Tag tracking state: camera relative to the tracked tag (tag = origin) ----
    private int trackedTagId;
    private boolean tagVisible = false;
    private double tagX, tagY, tagZ;                // meters
    private double tagYaw, tagPitch, tagRoll;       // degrees
    private double tagVx, tagVy, tagVz;             // m/s (filtered)
    private double tagRange, tagRangeRate;          // meters, m/s
    private boolean hasPreviousFrame = false;
    private double lastFrameTimestamp = Double.NaN; // Limelight's own frame timestamp
    private double lastCaptureMs;                   // Control Hub time the last frame was captured
    private long lastTagSeenMs;

    public Vision(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        this.trackedTagId = getGoalTagId();
        limelight = hardwareMap.get(Limelight3A.class, DEVICE_NAME);
        limelight.setPollRateHz(POLL_RATE_HZ);
        setMode(Mode.APRILTAGS);
    }

    /** Starts polling the Limelight. Call this in init, before waitForStart(). */
    public void start() {
        limelight.start();
    }

    /** Stops polling. Call this at the end of the OpMode. */
    public void stop() {
        limelight.stop();
    }

    /** Grabs the newest result. Call this once at the top of every loop. */
    public void update() {
        LLResult latest = limelight.getLatestResult();

        // If the Limelight isn't on our mode's pipeline (switch failed, or someone changed it
        // in the web UI), ask again, but not every loop.
        if (latest != null && latest.getPipelineIndex() != mode.pipeline
                && System.currentTimeMillis() - lastSwitchRequestMs > SWITCH_RETRY_MS) {
            requestPipelineSwitch();
        }

        // Only trust results that are recent AND come from the current mode's pipeline.
        // Right after setMode(), a few frames from the old pipeline can still arrive.
        boolean fresh = latest != null
                && latest.getStaleness() < MAX_STALENESS_MS
                && latest.getPipelineIndex() == mode.pipeline;
        modeResult = fresh ? latest : null;
        result = (fresh && mode == Mode.APRILTAGS && latest.isValid()) ? latest : null;

        goalTag = findTag(getGoalTagId());
        updateTagTracking();
        updateBalls();
    }

    /**
     * Same as update(), but also sends the robot's heading to the Limelight so
     * MegaTag2 can give a more stable field position (see getBotPose()).
     *
     * @param headingDegrees robot heading from the IMU / Pinpoint, in degrees
     */
    public void update(double headingDegrees) {
        limelight.updateRobotOrientation(headingDegrees);
        usingMegaTag2 = true;
        update();
    }

    // ---- Mode (which pipeline the camera runs) ----

    /**
     * Switches what the camera looks for. Takes a few frames to take effect: until
     * isModeReady() is true, the getters for the new mode return nothing.
     *
     * This sends a network request to the Limelight, so call it when the mode should
     * change, not every loop. Calling it with the current mode does nothing.
     */
    public void setMode(Mode newMode) {
        if (newMode == mode) return;
        mode = newMode;
        requestPipelineSwitch();

        // Data from the old mode no longer applies
        modeResult = null;
        result = null;
        goalTag = null;
        balls.clear();
        tagVisible = false;
        resetTagMotion();
    }

    public Mode getMode() {
        return mode;
    }

    /** True once fresh results are arriving from the current mode's pipeline. */
    public boolean isModeReady() {
        return modeResult != null;
    }

    private void requestPipelineSwitch() {
        limelight.pipelineSwitch(mode.pipeline);
        lastSwitchRequestMs = System.currentTimeMillis();
    }

    // ---- Balls (Mode.BALLS) ----

    /** Decodes ball_detector.py's output. Called from update(). */
    private void updateBalls() {
        balls.clear();
        if (mode != Mode.BALLS || modeResult == null) return;

        double[] out = modeResult.getPythonOutput();
        int maxBalls = (out.length - 1) / VALUES_PER_BALL;
        int count = Math.min((int) out[0], maxBalls);
        for (int i = 0; i < count; i++) {
            int j = 1 + i * VALUES_PER_BALL;
            int code = (int) Math.floor(out[j] / COLOR_PACK);
            double size = out[j] - code * COLOR_PACK;
            BallColor color = BallColor.fromCode(code);
            if (color != null) {
                balls.add(new Ball(color, out[j + 1], out[j + 2], size));
            }
        }
    }

    /** All balls in view, closest first. Empty unless in Mode.BALLS. */
    public List<Ball> getBalls() {
        return Collections.unmodifiableList(balls);
    }

    /** The closest ball of any color, or null if none. */
    public Ball getClosestBall() {
        return balls.isEmpty() ? null : balls.get(0);
    }

    /** The closest ball of one color, or null if none of that color is in view. */
    public Ball getClosestBall(BallColor color) {
        for (Ball b : balls) {
            if (b.color == color) return b;  // list is sorted closest first
        }
        return null;
    }

    // ---- Goal targeting ----

    /** The goal tag ID for our alliance. */
    public int getGoalTagId() {
        return alliance == Alliance.RED ? RED_GOAL_TAG : BLUE_GOAL_TAG;
    }

    /** True if our alliance's goal tag is in view. */
    public boolean seesGoal() {
        return goalTag != null;
    }

    /** Horizontal angle to our goal in degrees (+ = right). Returns 0 if not visible; check seesGoal() first. */
    public double getGoalTx() {
        return goalTag != null ? goalTag.getTargetXDegrees() : 0;
    }

    /** Vertical angle to our goal in degrees (+ = up). Useful for estimating distance. Returns 0 if not visible. */
    public double getGoalTy() {
        return goalTag != null ? goalTag.getTargetYDegrees() : 0;
    }

    /** How much of the image the goal tag fills (0-100%). Bigger = closer. Returns 0 if not visible. */
    public double getGoalArea() {
        return goalTag != null ? goalTag.getTargetArea() : 0;
    }

    // ---- Obelisk / motif ----

    /** The motif shown on the obelisk, or null if no obelisk tag is visible. */
    public Motif getMotif() {
        if (result == null) return null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            Motif m = Motif.fromTagId(tag.getFiducialId());
            if (m != null) return m;
        }
        return null;
    }

    // ---- Tag tracking (relative position, velocity, orientation) ----

    /**
     * Choose which tag to track. Defaults to our alliance's goal tag.
     * Changing it resets velocity.
     */
    public void setTrackedTag(int tagId) {
        if (tagId != trackedTagId) {
            trackedTagId = tagId;
            tagVisible = false;
            resetTagMotion();
        }
    }

    public int getTrackedTagId() {
        return trackedTagId;
    }

    /** Updates position/velocity/orientation for the tracked tag. Called from update(). */
    private void updateTagTracking() {
        long now = System.currentTimeMillis();
        LLResultTypes.FiducialResult tag = findTag(trackedTagId);

        if (tag == null) {
            tagVisible = false;
            if (now - lastTagSeenMs > TAG_LOST_TIMEOUT_MS) resetTagMotion();
            return;
        }

        tagVisible = true;
        lastTagSeenMs = now;

        // The SDK can hand us the same camera frame more than once. Only process new
        // frames, otherwise velocity would read 0 between real frames.
        double frameTimestamp = result.getTimestamp();
        if (frameTimestamp == lastFrameTimestamp) return;
        lastFrameTimestamp = frameTimestamp;

        // When the image was actually captured, on the Control Hub's clock (ms)
        double captureMs = result.getControlHubTimeStamp()
                - result.getCaptureLatency()
                - result.getTargetingLatency();

        Pose3D pose = tag.getCameraPoseTargetSpace();
        Position p = pose.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles o = pose.getOrientation();

        double x = p.x, y = p.y, z = p.z;
        double range = Math.sqrt(x * x + y * y + z * z);

        if (hasPreviousFrame) {
            double dt = (captureMs - lastCaptureMs) / 1000.0;
            if (dt > 1e-3 && dt < MAX_FRAME_GAP_S) {
                tagVx = smooth(tagVx, (x - tagX) / dt);
                tagVy = smooth(tagVy, (y - tagY) / dt);
                tagVz = smooth(tagVz, (z - tagZ) / dt);
                tagRangeRate = smooth(tagRangeRate, (range - tagRange) / dt);
            } else {
                resetTagMotion();
            }
        }

        tagX = x;
        tagY = y;
        tagZ = z;
        tagRange = range;
        tagYaw = o.getYaw(AngleUnit.DEGREES);
        tagPitch = o.getPitch(AngleUnit.DEGREES);
        tagRoll = o.getRoll(AngleUnit.DEGREES);
        lastCaptureMs = captureMs;
        hasPreviousFrame = true;
    }

    /** Low-pass filter: moves part of the way from the old value toward the new one. */
    private static double smooth(double previous, double raw) {
        return previous + VELOCITY_SMOOTHING * (raw - previous);
    }

    private void resetTagMotion() {
        tagVx = tagVy = tagVz = tagRangeRate = 0;
        hasPreviousFrame = false;
    }

    /** True if the tracked tag is in view this loop. */
    public boolean isTagVisible() { return tagVisible; }

    /** Camera position relative to the tracked tag, in meters (last seen value). */
    public double getTagX() { return tagX; }
    public double getTagY() { return tagY; }
    public double getTagZ() { return tagZ; }

    /** Camera orientation relative to the tracked tag, in degrees. */
    public double getTagYaw() { return tagYaw; }
    public double getTagPitch() { return tagPitch; }
    public double getTagRoll() { return tagRoll; }

    /** Camera velocity relative to the tracked tag, in m/s (smoothed). */
    public double getTagVx() { return tagVx; }
    public double getTagVy() { return tagVy; }
    public double getTagVz() { return tagVz; }
    public double getTagSpeed() { return Math.sqrt(tagVx * tagVx + tagVy * tagVy + tagVz * tagVz); }

    /** Straight-line distance from camera to tag, in meters. */
    public double getTagRange() { return tagRange; }

    /** How fast the distance is changing, in m/s. Negative = getting closer. */
    public double getTagRangeRate() { return tagRangeRate; }

    // ---- Localization ----

    /**
     * Robot position on the field from the Limelight, or null if no tags are visible.
     * Units are METERS with the origin at the field center. Convert before passing to Pedro.
     * Uses MegaTag2 if you've been calling update(headingDegrees), otherwise MegaTag1.
     */
    public Pose3D getBotPose() {
        if (result == null) return null;
        return usingMegaTag2 ? result.getBotpose_MT2() : result.getBotpose();
    }

    // ---- Helpers ----

    /** True if the Limelight is plugged in and responding. */
    public boolean isConnected() {
        return limelight.isConnected();
    }

    /** The latest fresh result, or null if nothing valid this loop. */
    public LLResult getResult() {
        return result;
    }

    /** True if the Limelight sees any target at all. */
    public boolean hasTarget() {
        return result != null;
    }

    /** Finds a specific tag in the latest result, or null if not visible. */
    public LLResultTypes.FiducialResult findTag(int id) {
        if (result == null) return null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == id) return tag;
        }
        return null;
    }

    /** Adds vision info to telemetry. Remember to call telemetry.update() yourself. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("LL connected", isConnected());
        telemetry.addData("Mode", "%s (pipeline %d) %s", mode, mode.pipeline,
                isModeReady() ? "READY" : "switching / no data");

        if (mode == Mode.BALLS) {
            telemetry.addData("Balls", balls.size());
            for (int i = 0; i < balls.size(); i++) {
                Ball b = balls.get(i);
                telemetry.addData("  " + (i + 1) + " " + b.color, "tx=%.1f  ty=%.1f  dist=%.1f in",
                        b.tx, b.ty, b.distanceInches());
            }
            return;
        }

        telemetry.addData("LL sees goal (" + getGoalTagId() + ")", seesGoal());
        if (seesGoal()) {
            telemetry.addData("Goal tx / ty", "%.1f / %.1f", getGoalTx(), getGoalTy());
        }
        telemetry.addData("Motif", getMotif());
        telemetry.addData("Tracked tag " + trackedTagId, tagVisible ? "VISIBLE" : "not seen");
        if (tagVisible) {
            telemetry.addData("  Pos (m)", "x=%.3f  y=%.3f  z=%.3f", tagX, tagY, tagZ);
            telemetry.addData("  Rot (deg)", "yaw=%.1f  pitch=%.1f  roll=%.1f", tagYaw, tagPitch, tagRoll);
            telemetry.addData("  Vel (m/s)", "vx=%.3f  vy=%.3f  vz=%.3f", tagVx, tagVy, tagVz);
            telemetry.addData("  Range", "%.3f m  (rate %.3f m/s)", tagRange, tagRangeRate);
        }
        Pose3D pose = getBotPose();
        if (pose != null) {
            telemetry.addData("Bot pose (m)", "x=%.2f y=%.2f",
                    pose.getPosition().x, pose.getPosition().y);
        }
    }
}
