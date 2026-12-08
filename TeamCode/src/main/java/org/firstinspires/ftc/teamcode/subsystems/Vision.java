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
        noiseWindow.clear();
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

    // ---- Helpers ----

    /** True if the Limelight is plugged in and responding. */
    public boolean isConnected() {
        return limelight.isConnected();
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
        telemetry.addData("Since last poll", "%d ms", limelight.getTimeSinceLastUpdate());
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
