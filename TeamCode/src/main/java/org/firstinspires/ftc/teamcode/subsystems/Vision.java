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

import androidx.annotation.NonNull;
import dev.nextftc.hardware.webcams.NextLimelight;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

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
 * Usage in a NextFTC OpMode (the normal way): Robot owns one Vision (robot.vision). Pass it as a
 * hook so it grabs the Limelight, updates itself every loop (init too), and stops at the end:
 * <pre>
 *     public MyOpMode(Robot robot) {
 *         super(robot, BulkReadHook.INSTANCE, robot.vision);
 *         robot.vision.setHiveRuns(34, 38);     // settings go here; they reset after each OpMode
 *     }
 *     // in disabledPeriodic() / periodic(): just read robot.vision. Don't call update().
 * </pre>
 *
 * Usage in a plain LinearOpMode:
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
public class Vision implements Mechanism, OpModeHook {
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

    // ---- Pose estimation (same modes and math as tools/limelight_live.py) ----
    /**
     * SINGLE_TAG: camera pose relative to the one tracked tag.
     * STRIP: every visible strip tag gives its own estimate of the camera position relative to
     *        the strip center. Tags that disagree are thrown out, the rest are averaged (closer
     *        tags count more).
     */
    public enum PoseMode { SINGLE_TAG, STRIP }

    public static final double METERS_PER_INCH = 0.0254;
    /**
     * Center of each strip tag along the strip, measured from the middle of the strip (inches).
     * Layout, black edge to black edge:  [34] 0.5" [35] 2.25" [36] 0.5" [37]
     * Keep in sync with STRIP_OFFSETS_IN in tools/limelight_live.py.
     */
    public static final Map<Integer, Double> STRIP_OFFSETS_IN;
    static {
        Map<Integer, Double> m = new LinkedHashMap<>();
        m.put(34, -6.5);
        m.put(35, -2.75);
        m.put(36, 2.75);
        m.put(37, 6.5);
        STRIP_OFFSETS_IN = Collections.unmodifiableMap(m);
    }
    public static double OUTLIER_M = 0.05;  // a strip tag this far from the median estimate is rejected
    public static int STATS_WINDOW = 60;    // frames used for the noise (std dev) readout

    // ---- Hive target (the cell whose tag strip is in view) ----
    /**
     * The point to aim at, relative to the CENTER OF THE TAG PANEL, in mm, using the hive CAD's
     * panel axes: x along the panel's 17" length, y toward the cell's open end, z up into the box
     * (the side away from the camera). Assumes the 34-37 strip is centered on the panel.
     *
     * Default = middle of the cell's inside: halfway from the back skin (y = -116.3) to the open
     * edge (y = +187.3), at the centroid height of the house-shaped cross-section (~140 mm; floor
     * z = 0, roof apex z = 355.7). For the middle of the opening instead, use y = 187.3.
     */
    public static double HIVE_TARGET_X_MM = 0;
    public static double HIVE_TARGET_Y_MM = 35.5;
    public static double HIVE_TARGET_Z_MM = 140;
    /**
     * Which way the open end is along the tags' up/down: -1 = toward the TOP of the printed tags,
     * +1 = toward the bottom. Only moves the point by 2 * HIVE_TARGET_Y_MM (~2.8 in).
     */
    public static int HIVE_OPEN_END_SIGN = -1;
    public static double HIVE_OUTLIER_M = 0.08;      // a tag's hive estimate this far from the median is rejected

    // ---- Hive views: any 4-tag run -> hive pose + mouth (same math as tools/hive_live.py) ----
    public static double HIVE_MOUTH_Y_MM = 187.3;           // mouth center: open edge of the skin...
    public static double HIVE_MOUTH_Z_MM = 140;             // ...at the area-centroid height of the opening
    public static double RUN_ABOVE_PANEL_CENTER_IN = 0.25;  // tag center line sits this far above the panel center
    /** Tag centers from the middle of a run, smallest ID (leftmost) first: [n] 0.5" [n+1] 2.25" [n+2] 0.5" [n+3]. */
    private static final double[] RUN_SLOT_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    public static double HIVE_ROTATION_CHECK_MM = 30; // above this, the tag rotation looks wrong (see getHiveRotationCheckMm)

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

    /** Balls farther than this are ignored (8 ft). ball_detector.py uses the same limit (MAX_DISTANCE_IN). */
    public static double MAX_BALL_DISTANCE_IN = 96;

    // NextFTC wrapper: finds the "limelight" device lazily, fresh for each OpMode
    private final NextLimelight limelight;
    private boolean active = false;                  // polling started in this OpMode
    private final Alliance alliance;                 // null = follow Robot.currentAlliance
    private Mode mode = Mode.APRILTAGS;
    private long lastSwitchRequestMs;
    private LLResult modeResult;                     // latest fresh result from the current mode's pipeline, or null
    private final List<Ball> balls = new ArrayList<>();
    private LLResult result;                         // latest fresh AprilTag result with targets, or null
    private LLResult rawResult;                      // latest result exactly as received, for diagnostics
    private LLResultTypes.FiducialResult goalTag;    // our alliance's goal tag, or null
    private boolean usingMegaTag2 = false;
    private Set<Integer> tagFilter = null;           // only these tag IDs count, or null for all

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

    // ---- Pose estimation state ----
    private PoseMode poseMode = PoseMode.SINGLE_TAG;
    private boolean flipStripX = false;
    private final List<TagEstimate> stripEstimates = new ArrayList<>();
    private final List<SpacingCheck> spacingChecks = new ArrayList<>();
    private int tagsUsed, tagsSeen;
    private double spread;                          // meters, how much the used strip tags disagree
    private final ArrayDeque<double[]> noiseWindow = new ArrayDeque<>();

    // ---- Hive state: hive target in CAMERA space (x right, y down, z forward), meters ----
    private boolean hiveVisible = false;
    private double hiveX, hiveY, hiveZ;
    private int hiveTagsUsed;
    private double hiveRotationCheckM;              // worst |R^T t + c| over the used tags
    private int[] hiveRunFirstTags = new int[0];    // first tag ID of each run to look for (setHiveRuns)
    private final List<HiveView> hiveViews = new ArrayList<>();

    /**
     * For NextFTC: Robot creates this once. Pass it as a hook to each OpMode that uses it
     * (super(robot, ..., robot.vision)); the hook connects to the Limelight for that OpMode.
     * Alliance follows Robot.currentAlliance.
     */
    public Vision() {
        this.alliance = null;
        this.limelight = new NextLimelight(DEVICE_NAME);
    }

    /** For a plain LinearOpMode: call start() in init, then update() every loop, stop() at the end. */
    public Vision(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        this.limelight = new NextLimelight(() -> hardwareMap.get(Limelight3A.class, DEVICE_NAME));
    }

    /** Sets the poll rate and the current mode's pipeline, then starts polling. */
    public void start() {
        trackedTagId = getGoalTagId();
        clearData();
        limelight.startReading(mode.pipeline, POLL_RATE_HZ);
        lastSwitchRequestMs = System.currentTimeMillis();
        active = true;
    }

    /** Stops polling. */
    public void stop() {
        if (active) limelight.stop();
        active = false;
    }

    // ---- NextFTC hooks (when passed to the OpMode as a hook) ----

    /** After the OpMode's constructor, so its settings (setHiveRuns, setMode, ...) are kept. */
    @Override
    public void afterConstruction(@NonNull NextOpMode opMode) {
        start();
    }

    /** Fresh data before every init loop... */
    @Override
    public void beforeDisabled() {
        update();
    }

    /** ...and before every loop after START. */
    @Override
    public void beforePeriodic() {
        update();
    }

    /** Disconnects and puts every setting back to default, ready for the next OpMode. */
    @Override
    public void afterEnd() {
        stop();
        mode = Mode.APRILTAGS;
        tagFilter = null;
        hiveRunFirstTags = new int[0];
        poseMode = PoseMode.SINGLE_TAG;
        flipStripX = false;
        usingMegaTag2 = false;
        rawResult = null;
        clearData();
    }

    /** Forgets all measurements (not settings). */
    private void clearData() {
        modeResult = null;
        result = null;
        goalTag = null;
        balls.clear();
        tagVisible = false;
        hiveVisible = false;
        hiveViews.clear();
        resetTagMotion();
        noiseWindow.clear();
        lastFrameTimestamp = Double.NaN;
    }

    /** Grabs the newest result. Plain LinearOpMode: call once per loop. NextFTC: the hook does it. */
    public void update() {
        if (!active) return;
        // Through getCamera(): the SDK can return null before the first poll, and NextLimelight's
        // own latestResult is declared non-null in Kotlin, so it would throw instead.
        LLResult latest = limelight.getCamera().getLatestResult();
        rawResult = latest;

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
        updateHive();
        updateHiveViews();
        updateBalls();
    }

    /**
     * Same as update(), but also sends the robot's heading to the Limelight so
     * MegaTag2 can give a more stable field position (see getBotPose()).
     *
     * @param headingDegrees robot heading from the IMU / Pinpoint, in degrees
     */
    public void update(double headingDegrees) {
        if (!active) return;
        limelight.getCamera().updateRobotOrientation(headingDegrees);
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
        clearData();   // data from the old mode no longer applies
    }

    public Mode getMode() {
        return mode;
    }

    /** True once fresh results are arriving from the current mode's pipeline. */
    public boolean isModeReady() {
        return modeResult != null;
    }

    private void requestPipelineSwitch() {
        if (!active) return;   // not started yet: start() sends it
        limelight.setPipeline(mode.pipeline);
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
            if (color == null) continue;
            Ball ball = new Ball(color, out[j + 1], out[j + 2], size);
            if (ball.distanceInches() <= MAX_BALL_DISTANCE_IN) balls.add(ball);
        }
        // Closest first. ball_detector.py already sends them in this order, but sorting here
        // means the robot doesn't depend on which version of the script is on the Limelight.
        balls.sort((a, b) -> Double.compare(a.distanceInches(), b.distanceInches()));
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
        Alliance a = alliance != null ? alliance : Robot.currentAlliance;
        return a == Alliance.RED ? RED_GOAL_TAG : BLUE_GOAL_TAG;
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
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) {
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
            noiseWindow.clear();
        }
    }

    public int getTrackedTagId() {
        return trackedTagId;
    }

    /** SINGLE_TAG (default) or STRIP. Changing it resets velocity and noise stats. */
    public void setPoseMode(PoseMode newMode) {
        if (newMode != poseMode) {
            poseMode = newMode;
            tagVisible = false;
            resetTagMotion();
            noiseWindow.clear();
        }
    }

    public PoseMode getPoseMode() {
        return poseMode;
    }

    /**
     * Flips the strip direction. Use it if the per-tag estimates disagree by about their
     * spacing (the strip is mounted the other way round from STRIP_OFFSETS_IN).
     */
    public void setStripFlipX(boolean flip) {
        if (flip != flipStripX) {
            flipStripX = flip;
            tagVisible = false;
            resetTagMotion();
            noiseWindow.clear();
        }
    }

    public boolean isStripFlipX() {
        return flipStripX;
    }

    /** Updates position/velocity/orientation using the current pose mode. Called from update(). */
    private void updateTagTracking() {
        long now = System.currentTimeMillis();
        stripEstimates.clear();
        spacingChecks.clear();

        // Camera {x, y, z (meters), yaw, pitch, roll (degrees)}, or null if nothing to measure
        double[] m;
        if (poseMode == PoseMode.STRIP) {
            m = estimateStrip();
            computeSpacingChecks();
        } else {
            m = estimateSingleTag();
        }

        if (m == null) {
            tagVisible = false;
            tagsUsed = tagsSeen = 0;
            spread = 0;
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

        double x = m[0], y = m[1], z = m[2];
        double range = norm(x, y, z);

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
        tagYaw = m[3];
        tagPitch = m[4];
        tagRoll = m[5];
        lastCaptureMs = captureMs;
        hasPreviousFrame = true;
        addNoiseSample(x, y, z);
    }

    // ---- Pose estimators (same math as tools/limelight_live.py) ----

    /** One strip tag's estimate of where the camera is, relative to the strip center. */
    public static class TagEstimate {
        public final int id;
        public final double x, y, z;            // meters, strip center = origin
        public final double yaw, pitch, roll;   // degrees
        public final double range;              // meters from the camera to this tag
        final double weight;                    // noise grows ~distance^2, so closer tags count more
        boolean used = true;                    // false if rejected for disagreeing with the others

        TagEstimate(int id, double x, double y, double z,
                    double yaw, double pitch, double roll, double range) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.z = z;
            this.yaw = yaw;
            this.pitch = pitch;
            this.roll = roll;
            this.range = range;
            double r = Math.max(range, 0.05);
            this.weight = 1.0 / (r * r);
        }

        public boolean isUsed() { return used; }
    }

    /** Camera-measured distance between two strip tags vs. the real spacing, in inches. */
    public static class SpacingCheck {
        public final int idA, idB;
        public final double measuredIn, expectedIn;

        SpacingCheck(int idA, int idB, double measuredIn, double expectedIn) {
            this.idA = idA;
            this.idB = idB;
            this.measuredIn = measuredIn;
            this.expectedIn = expectedIn;
        }
    }

    /** Camera pose relative to one tag: {x, y, z (meters), yaw, pitch, roll (degrees)}. */
    private static double[] cameraPoseInTagSpace(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getCameraPoseTargetSpace();
        Position p = pose.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles o = pose.getOrientation();
        return new double[] {p.x, p.y, p.z,
                o.getYaw(AngleUnit.DEGREES), o.getPitch(AngleUnit.DEGREES), o.getRoll(AngleUnit.DEGREES)};
    }

    private double[] estimateSingleTag() {
        LLResultTypes.FiducialResult tag = findTag(trackedTagId);
        if (tag == null) return null;
        tagsUsed = tagsSeen = 1;
        spread = 0;
        return cameraPoseInTagSpace(tag);
    }

    /** Averages the camera position over every visible strip tag, or returns null if none. */
    private double[] estimateStrip() {
        double sign = flipStripX ? -1.0 : 1.0;
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) {
            Double offsetIn = STRIP_OFFSETS_IN.get(tag.getFiducialId());
            if (offsetIn == null) continue;
            double[] c = cameraPoseInTagSpace(tag);
            double range = norm(c[0], c[1], c[2]);
            // All tags are on the same flat sheet, so each tag's axes point the same way as the
            // strip's. Going from "camera relative to this tag" to "camera relative to the strip
            // center" is just a shift along x by where this tag sits on the strip.
            double offset = sign * offsetIn * METERS_PER_INCH;
            stripEstimates.add(new TagEstimate(tag.getFiducialId(),
                    c[0] + offset, c[1], c[2], c[3], c[4], c[5], range));
        }

        tagsSeen = stripEstimates.size();
        if (stripEstimates.isEmpty()) {
            tagsUsed = 0;
            spread = 0;
            return null;
        }

        // Reject tags that disagree with the median (e.g. one tag's pose flipped)
        if (stripEstimates.size() >= 2) {
            int n = stripEstimates.size();
            double[] xs = new double[n], ys = new double[n], zs = new double[n];
            for (int i = 0; i < n; i++) {
                TagEstimate e = stripEstimates.get(i);
                xs[i] = e.x;
                ys[i] = e.y;
                zs[i] = e.z;
            }
            double mx = median(xs), my = median(ys), mz = median(zs);
            boolean anyUsed = false;
            for (TagEstimate e : stripEstimates) {
                e.used = norm(e.x - mx, e.y - my, e.z - mz) <= OUTLIER_M;
                anyUsed |= e.used;
            }
            if (!anyUsed) {
                // Everyone disagrees: trust the closest tag only
                TagEstimate closest = stripEstimates.get(0);
                for (TagEstimate e : stripEstimates) {
                    if (e.range < closest.range) closest = e;
                }
                closest.used = true;
            }
        }

        // Weighted average of the used tags; angles averaged correctly across the +/-180 wrap
        double wTotal = 0, x = 0, y = 0, z = 0;
        double[] sin = new double[3], cos = new double[3];
        int used = 0;
        for (TagEstimate e : stripEstimates) {
            if (!e.used) continue;
            used++;
            double w = e.weight;
            wTotal += w;
            x += w * e.x;
            y += w * e.y;
            z += w * e.z;
            double[] angles = {e.yaw, e.pitch, e.roll};
            for (int i = 0; i < 3; i++) {
                sin[i] += w * Math.sin(Math.toRadians(angles[i]));
                cos[i] += w * Math.cos(Math.toRadians(angles[i]));
            }
        }
        x /= wTotal;
        y /= wTotal;
        z /= wTotal;

        // How much the used tags agree with each other (0 = perfectly)
        double sq = 0;
        for (TagEstimate e : stripEstimates) {
            if (!e.used) continue;
            double d = norm(e.x - x, e.y - y, e.z - z);
            sq += e.weight * d * d;
        }
        spread = Math.sqrt(sq / wTotal);
        tagsUsed = used;

        return new double[] {x, y, z,
                Math.toDegrees(Math.atan2(sin[0], cos[0])),
                Math.toDegrees(Math.atan2(sin[1], cos[1])),
                Math.toDegrees(Math.atan2(sin[2], cos[2]))};
    }

    /**
     * Distance between each pair of visible strip tags as measured by the camera, vs. the real
     * spacing. If these are off, the tag size setting or camera calibration is wrong.
     */
    private void computeSpacingChecks() {
        List<Integer> ids = new ArrayList<>();
        List<Position> centers = new ArrayList<>();
        for (int id : STRIP_OFFSETS_IN.keySet()) {
            LLResultTypes.FiducialResult tag = findTag(id);
            if (tag == null) continue;
            ids.add(id);
            centers.add(tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER));
        }
        for (int i = 0; i < ids.size(); i++) {
            for (int j = i + 1; j < ids.size(); j++) {
                Position a = centers.get(i), b = centers.get(j);
                double measured = norm(a.x - b.x, a.y - b.y, a.z - b.z) / METERS_PER_INCH;
                double expected = Math.abs(STRIP_OFFSETS_IN.get(ids.get(i)) - STRIP_OFFSETS_IN.get(ids.get(j)));
                spacingChecks.add(new SpacingCheck(ids.get(i), ids.get(j), measured, expected));
            }
        }
    }

    private void addNoiseSample(double x, double y, double z) {
        noiseWindow.addLast(new double[] {x, y, z});
        while (noiseWindow.size() > STATS_WINDOW) noiseWindow.removeFirst();
    }

    private static double norm(double x, double y, double z) {
        return Math.sqrt(x * x + y * y + z * z);
    }

    private static double median(double[] values) {
        double[] s = values.clone();
        Arrays.sort(s);
        int n = s.length;
        return n % 2 == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    }

    /** Low-pass filter: moves part of the way from the old value toward the new one. */
    private static double smooth(double previous, double raw) {
        return previous + VELOCITY_SMOOTHING * (raw - previous);
    }

    private void resetTagMotion() {
        tagVx = tagVy = tagVz = tagRangeRate = 0;
        hasPreviousFrame = false;
    }

    /** True if there's a pose this loop (the tracked tag, or any strip tag in STRIP mode). */
    public boolean isTagVisible() { return tagVisible; }

    /** STRIP mode: each visible strip tag's estimate, for display. Empty in SINGLE_TAG mode. */
    public List<TagEstimate> getStripEstimates() { return Collections.unmodifiableList(stripEstimates); }

    /** STRIP mode: measured vs. real spacing for each pair of visible strip tags. */
    public List<SpacingCheck> getSpacingChecks() { return Collections.unmodifiableList(spacingChecks); }

    /** How many tags went into the pose this loop, and how many were seen (STRIP can reject some). */
    public int getTagsUsed() { return tagsUsed; }
    public int getTagsSeen() { return tagsSeen; }

    /** STRIP mode: how much the used tags disagree, in meters (0 = perfectly). */
    public double getSpread() { return spread; }

    /**
     * Std dev of the camera position over the last STATS_WINDOW new frames, in mm {x, y, z}:
     * how noisy the measurement is. Null until there are 2 frames.
     */
    public double[] getNoiseMm() {
        int n = noiseWindow.size();
        if (n < 2) return null;
        double[] mean = new double[3];
        for (double[] p : noiseWindow) {
            for (int i = 0; i < 3; i++) mean[i] += p[i] / n;
        }
        double[] std = new double[3];
        for (double[] p : noiseWindow) {
            for (int i = 0; i < 3; i++) std[i] += (p[i] - mean[i]) * (p[i] - mean[i]) / n;
        }
        for (int i = 0; i < 3; i++) std[i] = Math.sqrt(std[i]) * 1000;
        return std;
    }

    public int getNoiseSampleCount() { return noiseWindow.size(); }

    /** Camera position relative to the tracked tag (or strip center in STRIP mode), meters. */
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

    // ---- Hive target ----

    /**
     * Finds the hive target (HIVE_TARGET_*_MM from the panel center) in camera space. Every
     * visible strip tag (34-37) gives its own estimate; outliers are dropped and the rest are
     * averaged, closer tags counting more. Called from update().
     */
    private void updateHive() {
        hiveVisible = false;
        hiveTagsUsed = 0;
        hiveRotationCheckM = 0;
        if (mode != Mode.APRILTAGS) return;

        List<double[]> estimates = new ArrayList<>();   // {x, y, z, weight, rotationCheck}
        double stripSign = flipStripX ? -1.0 : 1.0;
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) {
            Double offsetIn = STRIP_OFFSETS_IN.get(tag.getFiducialId());
            if (offsetIn == null) continue;
            double[] e = hiveFromTag(tag, stripSign * offsetIn * METERS_PER_INCH);
            if (e != null) estimates.add(e);
        }
        if (estimates.isEmpty()) return;

        // Reject estimates far from the median (e.g. one tag's rotation flipped)
        int n = estimates.size();
        double[] xs = new double[n], ys = new double[n], zs = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = estimates.get(i)[0];
            ys[i] = estimates.get(i)[1];
            zs[i] = estimates.get(i)[2];
        }
        double mx = median(xs), my = median(ys), mz = median(zs);
        double w = 0, x = 0, y = 0, z = 0, check = 0;
        for (double[] e : estimates) {
            if (n >= 3 && norm(e[0] - mx, e[1] - my, e[2] - mz) > HIVE_OUTLIER_M) continue;
            w += e[3];
            x += e[3] * e[0];
            y += e[3] * e[1];
            z += e[3] * e[2];
            check = Math.max(check, e[4]);
            hiveTagsUsed++;
        }
        if (hiveTagsUsed == 0) return;
        hiveX = x / w;
        hiveY = y / w;
        hiveZ = z / w;
        hiveRotationCheckM = check;
        hiveVisible = true;
    }

    /**
     * One strip tag's estimate of the hive target in camera space:
     * {x, y, z (m), weight, rotationCheck (m)}, or null if the pose is missing.
     *
     * @param tagOffsetM where this tag sits along the strip's x axis, from the strip center (m)
     */
    private static double[] hiveFromTag(LLResultTypes.FiducialResult tag, double tagOffsetM) {
        Pose3D tagPose = tag.getTargetPoseCameraSpace();     // tag in camera space
        Pose3D camPose = tag.getCameraPoseTargetSpace();     // camera in tag space
        if (tagPose == null || camPose == null) return null;
        Position t = tagPose.getPosition().toUnit(DistanceUnit.METER);
        Position c = camPose.getPosition().toUnit(DistanceUnit.METER);
        double[] checkOut = new double[1];
        double[][] r = tagRotation(tagPose, camPose, checkOut);
        double check = checkOut[0];

        // Panel axes in tag space. Panel z (into the box) points away from the camera, and the
        // camera sits at c, so z flips if the camera is on the tag's +z side.
        double zSign = c.z > 0 ? -1.0 : 1.0;
        double ySign = HIVE_OPEN_END_SIGN;
        double xSign = ySign * zSign;   // panel x = panel y cross panel z (right-handed)
        double[] fromTag = {
                xSign * HIVE_TARGET_X_MM / 1000.0 - tagOffsetM,
                ySign * HIVE_TARGET_Y_MM / 1000.0,
                zSign * HIVE_TARGET_Z_MM / 1000.0};

        double[] p = matVec(r, fromTag);
        double range = Math.max(norm(t.x, t.y, t.z), 0.05);
        return new double[] {t.x + p[0], t.y + p[1], t.z + p[2], 1.0 / (range * range), check};
    }

    /**
     * Rotation taking tag-space vectors into camera space. The exact angle convention isn't
     * documented, so try the likely ones and keep the one that agrees with the Limelight's own
     * camera-in-tag position: for the right rotation R, R^T * t = -c. The leftover error (meters)
     * goes in checkOut[0]: near 0 = rotation trusted.
     */
    private static double[][] tagRotation(Pose3D tagPose, Pose3D camPose, double[] checkOut) {
        Position t = tagPose.getPosition().toUnit(DistanceUnit.METER);
        Position c = camPose.getPosition().toUnit(DistanceUnit.METER);
        double[] tv = {t.x, t.y, t.z};
        double[] cv = {c.x, c.y, c.z};
        YawPitchRollAngles o = tagPose.getOrientation();
        double yaw = o.getYaw(AngleUnit.RADIANS);
        double pitch = o.getPitch(AngleUnit.RADIANS);
        double roll = o.getRoll(AngleUnit.RADIANS);
        double[][] zyx = matMul(matMul(rotZ(yaw), rotY(pitch)), rotX(roll));
        double[][] xyz = matMul(matMul(rotX(roll), rotY(pitch)), rotZ(yaw));
        double[][][] candidates = {zyx, transpose(zyx), xyz, transpose(xyz)};
        double[][] r = null;
        double check = Double.POSITIVE_INFINITY;
        for (double[][] cand : candidates) {
            double[] back = matVec(transpose(cand), tv);
            double err = norm(back[0] + cv[0], back[1] + cv[1], back[2] + cv[2]);
            if (err < check) {
                check = err;
                r = cand;
            }
        }
        checkOut[0] = check;
        return r;
    }

    private static double[][] rotX(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{1, 0, 0}, {0, c, -s}, {0, s, c}};
    }

    private static double[][] rotY(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
    }

    private static double[][] rotZ(double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[][] {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
    }

    private static double[][] matMul(double[][] a, double[][] b) {
        double[][] m = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++) m[i][j] += a[i][k] * b[k][j];
        return m;
    }

    private static double[][] transpose(double[][] a) {
        double[][] m = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) m[i][j] = a[j][i];
        return m;
    }

    private static double[] matVec(double[][] a, double[] v) {
        double[] out = new double[3];
        for (int i = 0; i < 3; i++) out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2];
        return out;
    }

    /** True if a strip tag (34-37) is in view this loop, so the hive target is known. */
    public boolean seesHive() { return hiveVisible; }

    /**
     * Hive target relative to the camera, in INCHES, Limelight camera axes:
     * x = right, y = down, z = straight out of the lens.
     */
    public double getHiveXInches() { return hiveX / METERS_PER_INCH; }
    public double getHiveYInches() { return hiveY / METERS_PER_INCH; }
    public double getHiveZInches() { return hiveZ / METERS_PER_INCH; }

    /** Straight-line distance from the camera to the hive target, in inches. */
    public double getHiveDistanceInches() { return norm(hiveX, hiveY, hiveZ) / METERS_PER_INCH; }

    /** Horizontal angle to the hive target, degrees (+ = right), same sense as tag tx. */
    public double getHiveTx() { return Math.toDegrees(Math.atan2(hiveX, hiveZ)); }

    /** Vertical angle to the hive target, degrees (+ = up), same sense as tag ty. */
    public double getHiveTy() { return Math.toDegrees(Math.atan2(-hiveY, Math.hypot(hiveX, hiveZ))); }

    /** How many strip tags went into the hive estimate this loop. */
    public int getHiveTagsUsed() { return hiveTagsUsed; }

    /**
     * Self-check of the tag rotation, in mm: how far the rotated tag position misses the
     * Limelight's own camera position. Near 0 = rotation trusted. Above HIVE_ROTATION_CHECK_MM,
     * the hive point can be off; the tag-to-camera position itself is still fine.
     */
    public double getHiveRotationCheckMm() { return hiveRotationCheckM * 1000; }

    // ---- Hive views: every 4-tag run in view -> hive pose + mouth ----

    /**
     * One hive half seen through its 4-tag run. Everything is in CAMERA space, meters
     * (Limelight axes: x right, y down, z out of the lens).
     */
    public static class HiveView {
        public final int firstTag;
        public final int tagsSeen, tagsUsed;
        public final boolean directionMeasured;   // false = only 1 tag, run direction assumed
        public final double rotationCheckMm;      // see getHiveRotationCheckMm()
        public final double[] panelCenter;        // tag panel center
        public final double[] mouth;              // center of the cell's mouth
        /** Hive axes (unit vectors): x across the panel, y toward the open end, z up into the box. */
        public final double[] axisX, axisY, axisZ;

        HiveView(int firstTag, int tagsSeen, int tagsUsed, boolean directionMeasured, double rotationCheckMm,
                 double[] panelCenter, double[] mouth, double[] axisX, double[] axisY, double[] axisZ) {
            this.firstTag = firstTag;
            this.tagsSeen = tagsSeen;
            this.tagsUsed = tagsUsed;
            this.directionMeasured = directionMeasured;
            this.rotationCheckMm = rotationCheckMm;
            this.panelCenter = panelCenter;
            this.mouth = mouth;
            this.axisX = axisX;
            this.axisY = axisY;
            this.axisZ = axisZ;
        }
    }

    /** One visible tag of a run, while solving it. */
    private static class RunTag {
        int slot;
        double[] t;          // tag center, camera space (m)
        double[][] r;        // tag rotation, tag -> camera
        double check, weight;
        double[] center;     // this tag's estimate of the run's center
        boolean used = true;
    }

    /**
     * Which 4-tag runs to look for: the first (smallest) tag ID of each, e.g. setHiveRuns(34, 38)
     * for tags 34-37 and 38-41. Negative IDs are ignored. Results: getHiveViews().
     */
    public void setHiveRuns(int... firstTags) {
        hiveRunFirstTags = firstTags.clone();
    }

    /** Every requested run in view this loop (APRILTAGS mode only). Empty if none. */
    public List<HiveView> getHiveViews() {
        return Collections.unmodifiableList(hiveViews);
    }

    private void updateHiveViews() {
        hiveViews.clear();
        if (mode != Mode.APRILTAGS) return;
        for (int first : hiveRunFirstTags) {
            if (first < 0) continue;
            HiveView v = solveRun(first);
            if (v != null) hiveViews.add(v);
        }
    }

    /**
     * Combines one run's visible tags into the hive pose. The direction along the run comes from
     * the tag positions (2+ tags), the panel's facing direction from the tags' rotations, and the
     * mouth from the hive CAD offsets.
     */
    private HiveView solveRun(int first) {
        List<RunTag> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) {
            int slot = tag.getFiducialId() - first;
            if (slot < 0 || slot > 3) continue;
            Pose3D tagPose = tag.getTargetPoseCameraSpace();
            Pose3D camPose = tag.getCameraPoseTargetSpace();
            if (tagPose == null || camPose == null) continue;
            Position p = tagPose.getPosition().toUnit(DistanceUnit.METER);
            double range = norm(p.x, p.y, p.z);
            if (range < 1e-6) continue;   // no 3D pose
            RunTag rt = new RunTag();
            rt.slot = slot;
            rt.t = new double[] {p.x, p.y, p.z};
            double[] checkOut = new double[1];
            rt.r = tagRotation(tagPose, camPose, checkOut);
            rt.check = checkOut[0];
            rt.weight = 1.0 / Math.pow(Math.max(range, 0.05), 2);   // noise grows ~distance^2
            tags.add(rt);
        }
        if (tags.isEmpty()) return null;
        tags.sort((a, b) -> Integer.compare(a.slot, b.slot));

        // Panel normal: each tag's z axis, pointed away from the camera (= into the box)
        double[] n = new double[3];
        for (RunTag rt : tags) {
            double[] z = column(rt.r, 2);
            double s = dot(z, rt.t) > 0 ? rt.weight : -rt.weight;
            for (int i = 0; i < 3; i++) n[i] += s * z[i];
        }
        n = normalize(n);

        // Along the run, toward bigger IDs (left to right)
        double[] u;
        boolean measured = tags.size() >= 2;
        if (measured) {
            double[] a = tags.get(0).t, b = tags.get(tags.size() - 1).t;
            u = new double[] {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        } else {
            u = column(tags.get(0).r, 0);
            if (u[0] < 0) u = scale(u, -1);   // smallest ID is leftmost
        }
        double un = dot(u, n);
        u = normalize(new double[] {u[0] - un * n[0], u[1] - un * n[1], u[2] - un * n[2]});
        double[] down = cross(n, u);   // toward the bottom of the printed tags

        // Each tag's estimate of the run center; drop outliers if 3+ tags
        for (RunTag rt : tags) {
            double off = RUN_SLOT_OFFSETS_IN[rt.slot] * METERS_PER_INCH;
            rt.center = new double[] {rt.t[0] - off * u[0], rt.t[1] - off * u[1], rt.t[2] - off * u[2]};
        }
        if (tags.size() >= 3) {
            int k = tags.size();
            double[] xs = new double[k], ys = new double[k], zs = new double[k];
            for (int i = 0; i < k; i++) {
                xs[i] = tags.get(i).center[0];
                ys[i] = tags.get(i).center[1];
                zs[i] = tags.get(i).center[2];
            }
            double mx = median(xs), my = median(ys), mz = median(zs);
            boolean any = false;
            for (RunTag rt : tags) {
                rt.used = norm(rt.center[0] - mx, rt.center[1] - my, rt.center[2] - mz) <= OUTLIER_M;
                any |= rt.used;
            }
            if (!any) {
                RunTag closest = tags.get(0);
                for (RunTag rt : tags) if (rt.weight > closest.weight) closest = rt;
                closest.used = true;
            }
        }
        double w = 0, check = 0;
        double[] runCenter = new double[3];
        int used = 0;
        for (RunTag rt : tags) {
            if (!rt.used) continue;
            used++;
            w += rt.weight;
            for (int i = 0; i < 3; i++) runCenter[i] += rt.weight * rt.center[i];
            check = Math.max(check, rt.check);
        }
        runCenter = scale(runCenter, 1.0 / w);

        // Hive axes and points
        double[] panel = add(runCenter, scale(down, RUN_ABOVE_PANEL_CENTER_IN * METERS_PER_INCH));
        double[] axisY = scale(down, HIVE_OPEN_END_SIGN);   // toward the open end
        double[] axisZ = n;                                 // into the box
        double[] axisX = cross(axisY, axisZ);               // right-handed
        double[] mouth = add(panel, add(scale(axisY, HIVE_MOUTH_Y_MM / 1000.0), scale(axisZ, HIVE_MOUTH_Z_MM / 1000.0)));
        return new HiveView(first, tags.size(), used, measured, check * 1000, panel, mouth, axisX, axisY, axisZ);
    }

    private static double[] column(double[][] m, int j) {
        return new double[] {m[0][j], m[1][j], m[2][j]};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[] {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }

    private static double[] scale(double[] a, double s) {
        return new double[] {a[0] * s, a[1] * s, a[2] * s};
    }

    private static double[] add(double[] a, double[] b) {
        return new double[] {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
    }

    private static double[] normalize(double[] a) {
        double len = norm(a[0], a[1], a[2]);
        return len > 1e-9 ? scale(a, 1.0 / len) : a;
    }

    // ---- Helpers ----

    /** True if the Limelight is plugged in and responding. */
    public boolean isConnected() {
        return active && limelight.isConnected();
    }

    /** The latest fresh result, or null if nothing valid this loop. */
    public LLResult getResult() {
        return result;
    }

    /** The latest result exactly as received (any pipeline, any age), or null if none yet. */
    public LLResult getRawResult() {
        return rawResult;
    }

    /** True if the Limelight sees any target at all. */
    public boolean hasTarget() {
        return result != null;
    }

    /** Finds a specific tag in the latest result, or null if not visible. */
    public LLResultTypes.FiducialResult findTag(int id) {
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) {
            if (tag.getFiducialId() == id) return tag;
        }
        return null;
    }

    /**
     * Only count AprilTags with these IDs; every other tag is ignored (goal, motif, tracking).
     * Call with no IDs to accept all tags again. The tag family (e.g. 36h11) is set in the
     * Limelight web UI, not here.
     */
    public void setTagFilter(int... ids) {
        if (ids.length == 0) {
            tagFilter = null;
            return;
        }
        tagFilter = new HashSet<>();
        for (int id : ids) tagFilter.add(id);
    }

    /** All tags in view this loop that pass the tag filter. Empty if none. */
    public List<LLResultTypes.FiducialResult> getVisibleTags() {
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        if (result == null) return tags;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tagFilter == null || tagFilter.contains(tag.getFiducialId())) tags.add(tag);
        }
        return tags;
    }

    /**
     * What the Limelight is sending, BEFORE Vision's freshness / pipeline / tag filters.
     * Use it to find out why tags aren't showing up. Remember to call telemetry.update().
     */
    public void addDiagnostics(Telemetry telemetry) {
        telemetry.addLine("--- Limelight raw (before filters) ---");
        if (!active) {
            telemetry.addLine("Vision not connected (in NextFTC, pass robot.vision as an OpMode hook)");
            return;
        }
        telemetry.addData("Since last poll", "%d ms", limelight.getCamera().getTimeSinceLastUpdate());
        if (rawResult == null) {
            telemetry.addLine("No result from the Limelight yet (check USB cable / config name)");
            return;
        }
        telemetry.addData("Pipeline", "%d (%s), want %d",
                rawResult.getPipelineIndex(), rawResult.getPipelineType(), mode.pipeline);
        telemetry.addData("Staleness", "%d ms (limit %d)", rawResult.getStaleness(), MAX_STALENESS_MS);
        telemetry.addData("Has target (v)", rawResult.isValid());
        List<Integer> ids = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : rawResult.getFiducialResults()) ids.add(tag.getFiducialId());
        telemetry.addData("Raw tag IDs", ids.isEmpty() ? "none" : ids.toString());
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

        // Most common setup mistake: pipeline 0 was never switched to an AprilTag pipeline
        if (modeResult != null) {
            String type = String.valueOf(modeResult.getPipelineType());
            if (!type.toLowerCase().contains("fiducial")) {
                telemetry.addLine("!! Pipeline " + APRILTAG_PIPELINE + " is '" + type + "', NOT an AprilTag pipeline.");
                telemetry.addLine("!! Web UI (192.168.43.1:5801) -> pipeline " + APRILTAG_PIPELINE
                        + " -> Pipeline Type: Fiducial/AprilTag, family 36h11.");
            }
        }

        List<Integer> ids = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : getVisibleTags()) ids.add(tag.getFiducialId());
        telemetry.addData("Tags in view", ids.isEmpty() ? "none" : ids.toString());
        if (tagFilter != null) telemetry.addData("Tag filter", tagFilter.toString());

        telemetry.addData("LL sees goal (" + getGoalTagId() + ")", seesGoal());
        if (seesGoal()) {
            telemetry.addData("Goal tx / ty", "%.1f / %.1f", getGoalTx(), getGoalTy());
        }
        telemetry.addData("Motif", getMotif());
        if (poseMode == PoseMode.STRIP) {
            telemetry.addData("Pose mode", "STRIP AVERAGE %s%s",
                    STRIP_OFFSETS_IN.keySet(), flipStripX ? "  (flip-x)" : "");
            telemetry.addLine("Per-tag camera estimates (strip center = origin):");
            for (TagEstimate e : stripEstimates) {
                telemetry.addData("  " + e.id, "r=%.3f  x=%+.3f y=%+.3f z=%+.3f  %s",
                        e.range, e.x, e.y, e.z, e.used ? "used" : "REJECTED (disagrees)");
            }
            if (stripEstimates.isEmpty()) telemetry.addLine("  (no strip tags in view)");
            for (SpacingCheck s : spacingChecks) {
                telemetry.addData("  Spacing " + s.idA + "<->" + s.idB, "%.2f vs %.2f in  (%+.2f)",
                        s.measuredIn, s.expectedIn, s.measuredIn - s.expectedIn);
            }
            if (tagsSeen > 0) {
                telemetry.addData("Averaged", "using %d/%d tags, spread %.1f mm",
                        tagsUsed, tagsSeen, spread * 1000);
                if (tagsSeen >= 2 && tagsUsed == 1) {
                    telemetry.addLine("  ! Tags disagree. If off by about their spacing, toggle flip-x");
                }
            }
        } else {
            telemetry.addData("Pose mode", "SINGLE TAG %d", trackedTagId);
        }

        telemetry.addData("Camera", tagVisible ? "VISIBLE" : "not seen");
        if (tagVisible) {
            telemetry.addData("  Pos (m)", "x=%+.3f  y=%+.3f  z=%+.3f", tagX, tagY, tagZ);
            telemetry.addData("  Rot (deg)", "yaw=%+.1f  pitch=%+.1f  roll=%+.1f", tagYaw, tagPitch, tagRoll);
            telemetry.addData("  Vel (m/s)", "vx=%+.3f  vy=%+.3f  vz=%+.3f", tagVx, tagVy, tagVz);
            telemetry.addData("  Range", "%.3f m  (rate %+.3f m/s)", tagRange, tagRangeRate);
            double[] noise = getNoiseMm();
            if (noise != null) {
                telemetry.addData("  Noise, last " + noiseWindow.size() + " fr",
                        "x=%.1f  y=%.1f  z=%.1f mm (std dev)", noise[0], noise[1], noise[2]);
            }
        }
        Pose3D pose = getBotPose();
        if (pose != null) {
            telemetry.addData("Bot pose (m)", "x=%.2f y=%.2f",
                    pose.getPosition().x, pose.getPosition().y);
        }
    }
}
