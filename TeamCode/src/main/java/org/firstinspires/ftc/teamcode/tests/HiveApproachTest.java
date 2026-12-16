package org.firstinspires.ftc.teamcode.tests;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * Drives the robot to about 2 ft directly in front of whichever hive half is in the "up" position,
 * facing it. Uses only what the camera sees (no odometry): every loop it re-measures the hive and
 * corrects, so it keeps working if the robot slips.
 *
 * HOLD A on gamepad 1 to drive. Let go and the robot stops. During init (and while A is released)
 * it only shows what it sees, so you can check the numbers before anything moves.
 *
 * How "up" is decided: each half's open end points along the hive. The up half's open end points
 * about 30 deg above horizontal, the down half's below. Gravity comes from the camera mount angle.
 *
 * Before the first run:
 *   1. Set HALF_A_FIRST_TAG / HALF_B_FIRST_TAG to the first (smallest) tag ID on each half.
 *   2. Check Vision.HIVE_OPEN_END_SIGN with tools/hive_live.py (key o). If it's wrong, the up half
 *      reads as pointing down and the target lands behind the hive.
 *   3. Set CAMERA_PITCH_DEG to the real mount angle. A few degrees off shifts distances by a few
 *      inches and can blur "up" vs "down".
 */
@NextTeleop(name = "Hive Approach Test", group = "Test")
public class HiveApproachTest extends NextOpMode {

    // ---- YOUR INPUT: first (smallest) 36h11 tag ID of the 4-tag run on each half of the hive ----
    public static int HALF_A_FIRST_TAG = 34;
    public static int HALF_B_FIRST_TAG = 38;    // -1 = not set

    // ---- Goal ----
    public static double STANDOFF_IN = 24;      // stop this far in front of the up half's mouth, along the floor

    // ---- Camera mount: at the robot's center, facing the front, tilted up from horizontal ----
    public static double CAMERA_PITCH_DEG = 35;
    // Lens height above the floor. Not needed for driving (the target is along the floor); only used
    // to show the mouth's height above the floor, as a sanity check against a tape measure.
    public static double CAMERA_HEIGHT_IN = 12;

    // ---- Up vs. down ----
    public static double UP_MIN_ELEVATION_DEG = 10;  // open end must point at least this far above horizontal

    // ---- Driving (powers are -1..1) ----
    // Deliberately SLOW for testing. If it stops short without reaching the target, the power is too
    // low to overcome friction: raise MAX_DRIVE / MAX_TURN a little at a time.
    public static double KP_DRIVE = 0.015;           // power per inch of position error
    public static double KP_TURN = 0.006;            // power per degree of heading error
    public static double MAX_DRIVE = 0.15;
    public static double MAX_TURN = 0.12;
    public static double POSITION_TOLERANCE_IN = 1.5;
    public static double HEADING_TOLERANCE_DEG = 3;
    public static double SMOOTHING = 0.5;            // 0..1, weight of each new measurement (lower = smoother)
    public static long LOST_TIMEOUT_MS = 250;        // stop if the up hive hasn't been seen for this long

    private static final double IN = Vision.METERS_PER_INCH;

    private final Robot robot;
    private final Vision vision;

    // Target in ROBOT frame: forward / left of the robot center (in), and heading error (deg, + = turn left)
    private boolean haveTarget = false;
    private double targetForward, targetLeft, headingError;
    private long lastSeenMs;

    public HiveApproachTest(Robot robot) {
        // Only the drive and vision run here (no shooter etc.). robot.vision as a hook: it connects
        // to the Limelight and updates itself every loop.
        super(new OnlyMechanisms(robot.drive, robot.vision), BulkReadHook.INSTANCE, robot.vision);
        this.robot = robot;
        vision = robot.vision;
        vision.setHiveRuns(HALF_A_FIRST_TAG, HALF_B_FIRST_TAG);
    }

    @Override
    public void disabledPeriodic() {
        loop(false);
    }

    @Override
    public void start() {
        robot.drive.reset();
        robot.drive.stop();
    }

    @Override
    public void periodic() {
        loop(gamepad1.a);
    }

    @Override
    public void end() {
        robot.drive.stop();
    }

    private void loop(boolean driveEnabled) {
        long now = System.currentTimeMillis();

        Telemetry.log("Hive Approach", "hold A to drive, release to stop");
        if (HALF_B_FIRST_TAG < 0) Telemetry.log("!", "HALF_B_FIRST_TAG not set, only half A is looked for");

        // Pick the up half: the one whose open end points most upward
        Vision.HiveView up = null;
        double upElevation = -90;
        for (Vision.HiveView v : vision.getHiveViews()) {
            double[] d = toRobot(v.axisY);
            double elevation = Math.toDegrees(Math.asin(clamp(d[2], -1, 1)));
            Telemetry.log("Half " + v.firstTag, String.format("open end %+.0f deg -> %s   (%d/%d tags, rot check %.0f mm)",
                    elevation, elevation >= UP_MIN_ELEVATION_DEG ? "UP" : "down", v.tagsUsed, v.tagsSeen,
                    v.rotationCheckMm));
            if (elevation >= UP_MIN_ELEVATION_DEG && elevation > upElevation) {
                up = v;
                upElevation = elevation;
            }
        }
        if (vision.getHiveViews().isEmpty()) Telemetry.log("Half", "no hive tags in view");

        if (up != null) measureTarget(up, now);
        if (haveTarget && now - lastSeenMs > LOST_TIMEOUT_MS) haveTarget = false;

        if (!haveTarget) {
            robot.drive.stop();
            Telemetry.log("Status", up == null && !vision.getHiveViews().isEmpty()
                    ? "no half in the UP position" : "up hive not in view: STOPPED");
            return;
        }

        Telemetry.log("Target", String.format("forward %+.1f in   left %+.1f in   turn %+.1f deg",
                targetForward, targetLeft, headingError));

        boolean posOk = Math.hypot(targetForward, targetLeft) <= POSITION_TOLERANCE_IN;
        boolean headingOk = Math.abs(headingError) <= HEADING_TOLERANCE_DEG;
        if (posOk && headingOk) {
            robot.drive.stop();
            Telemetry.log("Status", "AT TARGET");
            return;
        }
        if (!driveEnabled) {
            robot.drive.stop();
            Telemetry.log("Status", "ready (hold A)");
            return;
        }

        // Translate less while badly turned away, so the hive stays in the camera's view
        double translateScale = Math.max(0, Math.cos(Math.toRadians(headingError)));
        double forward = posOk ? 0 : KP_DRIVE * targetForward * translateScale;
        double strafeRight = posOk ? 0 : -KP_DRIVE * targetLeft * translateScale;
        double mag = Math.hypot(forward, strafeRight);
        if (mag > MAX_DRIVE) {
            forward *= MAX_DRIVE / mag;
            strafeRight *= MAX_DRIVE / mag;
        }
        double turnClockwise = headingOk ? 0 : clamp(-KP_TURN * headingError, -MAX_TURN, MAX_TURN);
        robot.drive.driveRobotCentric(forward, strafeRight, turnClockwise);
        Telemetry.log("Status", String.format("DRIVING  fwd %.2f  strafe %.2f  turn %.2f",
                forward, strafeRight, turnClockwise));
    }

    /** Where the robot should be, from what the camera sees of the up half. */
    private void measureTarget(Vision.HiveView up, long now) {
        double[] mouth = toRobot(up.mouth);       // meters: forward, left, up
        double[] openEnd = toRobot(up.axisY);
        double h = Math.hypot(openEnd[0], openEnd[1]);
        if (h < 0.2) return;                       // open end nearly vertical: "in front" is undefined
        double fx = openEnd[0] / h, fy = openEnd[1] / h;   // "in front of the mouth", along the floor

        double forward = mouth[0] / IN + STANDOFF_IN * fx;
        double left = mouth[1] / IN + STANDOFF_IN * fy;
        double heading = Math.toDegrees(Math.atan2(-fy, -fx));   // face back toward the mouth

        if (!haveTarget) {
            targetForward = forward;
            targetLeft = left;
            headingError = heading;
        } else {
            targetForward += SMOOTHING * (forward - targetForward);
            targetLeft += SMOOTHING * (left - targetLeft);
            headingError += SMOOTHING * (heading - headingError);
        }
        haveTarget = true;
        lastSeenMs = now;

        Telemetry.log("Mouth", String.format("forward %.1f  left %+.1f in (from camera),  %.1f in above floor",
                mouth[0] / IN, mouth[1] / IN, mouth[2] / IN + CAMERA_HEIGHT_IN));
    }

    /**
     * Camera-space vector (x right, y down, z out of the lens) -> robot frame {forward, left, up}.
     * The camera faces the robot's front, tilted up by CAMERA_PITCH_DEG, at the robot's center.
     */
    private static double[] toRobot(double[] v) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double s = Math.sin(p), c = Math.cos(p);
        return new double[] {v[1] * s + v[2] * c, -v[0], -v[1] * c + v[2] * s};
    }

    private static double clamp(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }
}
