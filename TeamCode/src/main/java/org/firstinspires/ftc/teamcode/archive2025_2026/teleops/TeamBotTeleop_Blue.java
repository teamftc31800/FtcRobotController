package org.firstinspires.ftc.teamcode.archive2025_2026.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import org.firstinspires.ftc.teamcode.mechanisms.CameraSettings;
import org.firstinspires.ftc.teamcode.archive2025_2026.mechanisms.RPM_per_dist;
import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.teamcode.mechanisms.RGBIndicatorLight;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

@TeleOp(name="TeamBotTeleop_Blue", group="Drive")
@Disabled
public class TeamBotTeleop_Blue extends OpMode {

    // -----------------------------
    // RGB Indicator Light
    // -----------------------------
    private final RGBIndicatorLight light = new RGBIndicatorLight();
    private final RPM_per_dist distToRPM = new RPM_per_dist();

    // AprilTag tracking
    private static final int BLUE_GOAL_TAG_ID = 20;

    // -----------------------------
    // WEBCAM APRILTAG AUTO-ORIENTATION
    // -----------------------------
    private Limelight3A limelight;

    // Auto-orientation is active only while X button is HELD down (not toggled)

    private double webcamBearing = 0.0;         // Bearing from webcam
    private double webcamDistance = 0.0;        // Distance from webcam
    private boolean webcamTagDetected = false;  // Whether webcam sees tag

    // Auto-orientation control parameters
    private static final double ORIENTATION_KP = 0.02;           // Proportional gain for turning
    private static final double ORIENTATION_TOLERANCE = 3.0;     // Degrees - consider "aligned" within this
    private static final double ORIENTATION_MIN_POWER = 0.1;     // Minimum turn power to overcome friction
    private static final double ORIENTATION_MAX_POWER = 0.5;     // Maximum turn power for safety

    // Drivetrain motors (312 rpm goBILDA)
    private DcMotor frontLeft  = null;
    private DcMotor frontRight = null;
    private DcMotor backLeft   = null;
    private DcMotor backRight  = null;

    // Intake (312 rpm goBILDA)
    private DcMotor intake = null;

    // Flywheel (high-speed shooter)
    private DcMotorEx flywheel = null;
    private DcMotorEx flywheel2 = null;

    // Feeder motor (312 rpm goBILDA)
    private DcMotorEx feederMotor;

    // TWO feeder servos (dual feeder)
    private CRServo feederServoLeft  = null;
    private CRServo feederServoRight = null;

    private boolean hasFlywheel = false;      // flywheel  = "launcher_right"
    private boolean hasFlywheel2 = false;     // flywheel2 = "launcher_left"
    private boolean hasAnyFlywheel = false;   // true if EITHER launcher is plugged in

    // -----------------------------
    // LAUNCHER SPIN DIRECTIONS
    // Left and right must always be OPPOSITE of each other.
    // If a wheel spins the wrong way on the robot, swap BOTH lines
    // (FORWARD <-> REVERSE) so they stay opposite.
    // -----------------------------
    private static final DcMotor.Direction LAUNCHER_LEFT_DIRECTION  = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction LAUNCHER_RIGHT_DIRECTION = DcMotor.Direction.REVERSE;
    private boolean hasFeederMotor = false;
    private boolean hasFeederServoLeft = false;
    private boolean hasFeederServoRight = false;

    private boolean flywheelActive = false;
    private String activePreset = "";  // "" = auto-aim, "Y"/"RT"/"LT"/"Manual" = active preset

    private boolean lastButtonState = false;

    // Convenience: did each motor initialize?
    private boolean hasFrontLeft  = false;
    private boolean hasFrontRight = false;
    private boolean hasBackLeft   = false;
    private boolean hasBackRight  = false;
    private boolean hasIntake     = false;

    // Flywheel performance stats — tracked only during auto-shoot (feedingActive)
    private double overshootSum = 0;
    private int overshootCount = 0;
    private double undershootSum = 0;
    private int undershootCount = 0;
    private boolean wasAtSpeed = false;
    private long recoveryStartTime = 0;
    private long recoverySum = 0;
    private int recoveryCount = 0;

    // Throttle flywheel getVelocity() reads — blocking USB call, run every 5th loop only
    private int loopCount = 0;
    private double cachedFlywheelRPM = 0.0;
    private double cachedFlywheel2RPM = 0.0;

    // -----------------------------
    // BATTERY (estimated % from voltage — FTC batteries don't report real %)
    // -----------------------------
    private VoltageSensor batterySensor = null;
    private double batteryVolts = 0.0;          // smoothed reading
    private static final double BATTERY_FULL_V  = 13.8;  // ~100% (fresh off the charger)
    private static final double BATTERY_EMPTY_V = 12.0;  // ~0%   (swap well before this)
    private static final double BATTERY_LOW_V   = 12.5;  // show "SWAP" warning below this

    // -----------------------------
    // POWER USAGE — current draw per motor + battery used since PLAY
    // -----------------------------
    private static final boolean SHOW_POWER_USAGE = false;      // true = show per-motor amps / mAh on telemetry
    private static final double BATTERY_CAPACITY_MAH = 3000.0;  // FTC 12V NiMH pack
    // Channels: 0-3 drive (FL FR BL BR), 4 intake, 5 FW left, 6 FW right, 7 feeder motor
    private static final int CH_FL = 0, CH_FR = 1, CH_BL = 2, CH_BR = 3,
                             CH_INTAKE = 4, CH_FW_L = 5, CH_FW_R = 6, CH_FEEDER = 7,
                             NUM_MOTOR_CH = 8;
    private final DcMotorEx[] powerMotors = new DcMotorEx[NUM_MOTOR_CH];  // null = not plugged in
    private final double[] motorAmps  = new double[NUM_MOTOR_CH];         // latest reading
    private final double[] motorMah   = new double[NUM_MOTOR_CH];         // used since PLAY
    private final long[]   motorLastNs = new long[NUM_MOTOR_CH];
    private List<LynxModule> hubs = null;
    private double hubAmps = 0.0;        // total drawn through all hubs (motors + servos + Limelight + hub)
    private double hubMah  = 0.0;
    private long   hubLastNs = 0;
    private int    powerReadIdx = 0;     // round-robin: read ONE channel per loop to keep the loop fast

    // -----------------------------
    // LOOP-TIME OPTIMIZATIONS (behavior unchanged)
    // -----------------------------
    // Only send velocity commands when the value changes (each send is a hub message).
    // Still re-send every RESEND_EVERY_LOOPS loops as a safety net in case a hub resets.
    private static final int RESEND_EVERY_LOOPS = 50;
    private double lastSentFlywheelTPS = Double.NaN;
    private double lastSentFeederTPS   = Double.NaN;
    private int    loopsSinceFlywheelSend = 0;
    private int    loopsSinceFeederSend   = 0;
    // Limelight getStatus() asks the camera over the network; only needed for the FPS display
    private static final long LL_STATUS_PERIOD_MS = 1000;
    private long   lastLlStatusMs = 0;
    private double cachedLlFps = 0.0;
    // Limelight diagnostics (why can't it see tags?)
    private int    cachedLlPipeIndex = -1;     // pipeline the camera is ACTUALLY running
    private String cachedLlPipeType  = "?";    // e.g. "pipe_fiducial" = AprilTag
    private long   llFrameAgeMs = -1;          // how old the latest camera result is
    private boolean llHaveResult = false;      // got any result object at all this loop
    private int    llResultPipeIndex = -1;     // pipeline that produced the latest result

    // -----------------------------
    // EXPOSURE AUTO-SCAN (Limelight pipelines with different exposures)
    // Set these up in the Limelight web page: each one = AprilTag pipeline,
    // family 36h11, same settings, ONLY the exposure differs (dark -> bright).
    // First entry is tried first, so put your usual best exposure there.
    // -----------------------------
    private static final int[]  EXPOSURE_PIPELINES = { 0, 1, 2, 3 };
    private static final long   PIPE_SETTLE_MS      = 400;   // wait after a switch before judging
    private static final long   LOST_BEFORE_SCAN_MS = 1000;  // tags gone this long -> start scanning
    private int     exposurePipeIdx = 0;       // index into EXPOSURE_PIPELINES
    private boolean exposureLocked = false;    // true once tags were found on this pipeline
    private int     exposureFullPasses = 0;    // times we tried every pipeline without success
    private long    lastPipeSwitchMs = 0;
    private long    lastBlueTagSeenMs = 0;
    // SAVED EXPOSURE — survives stopping the code AND rebooting the robot
    // (stored on the Control Hub, same way CameraSettings saves the webcam exposure)
    private static final String LL_PREFS = "LimelightSettings";
    private static final String KEY_EXPOSURE_PIPE = "exposurePipeline";
    private int     savedExposurePipe = -1;    // pipeline number on disk (-1 = nothing saved yet)

    // -----------------------------
    // SIDE ANGLE AROUND THE HIVE
    // From where the camera sits relative to the tags (Limelight "camera pose in
    // target space"), work out which direction around the HIVE we're looking from.
    // gamepad1 BACK = "I'm straight on right now" -> sets 0°, saved on the Control Hub.
    // -----------------------------
    private static final String KEY_SIDE_ZERO = "hiveSideZeroDeg";
    private boolean sideAngleValid = false;    // got a side angle this loop
    private double  sideAngleRawDeg = 0.0;     // raw angle around the tag (before zeroing)
    // One zero per CELL — the two CELLs' tags face opposite ways, so each needs its own
    private final double[] sideZeroDeg = { Double.NaN, Double.NaN };  // [0]=audience CELL, [1]=far CELL
    private boolean lastGp1Back = false;
    // Loop timing display
    private long   lastLoopNs = 0;
    private double loopMsAvg = 0.0;      // smoothed loop time
    private double loopMsMax = 0.0;      // worst loop in the last second
    private double loopMsMaxShown = 0.0;
    private long   loopMaxResetMs = 0;

    // Limelight diagnostics (for telemetry)
    private boolean llResultValid = false;   // Limelight returned a valid frame this loop
    private int     llTagCount = 0;          // total AprilTags in view (any ID)
    private String  llTagIds = "";           // IDs of every tag in view, e.g. "38 40 3"
    private int     webcamTagId = -1;        // ID of the blue CELL tag we locked onto

    // -----------------------------
    // BLUE HIVE — 4-tag clusters (one per CELL)
    // Manual 9.9: IDs 38-41 = blue CELL on the AUDIENCE side.
    // The other blue CELL's IDs are cut off in our copy of the manual —
    // 42-45 is assumed. CHECK on a real field (telemetry shows the IDs seen).
    // -----------------------------
    private static final int AUDIENCE_CELL_FIRST_ID = 38, AUDIENCE_CELL_LAST_ID = 41;
    private static final int FAR_CELL_FIRST_ID      = 42, FAR_CELL_LAST_ID      = 45;
    private static final double CELL_SWITCH_MARGIN_DEG = 3.0;  // other CELL must be this much higher to switch
    private static final String[] CELL_NAMES = { "AUDIENCE", "FAR" };

    private int    upCell = -1;            // 0 = audience CELL, 1 = far CELL, -1 = unknown yet
    private int    clusterTagCount = 0;    // how many of the up CELL's 4 tags are visible
    private String clusterTagIds = "";     // which of them, e.g. "38 39 41"
    private int    hiveFlipCount = 0;      // times the target CELL switched (≈ HIVE TIPS seen)
    private static final double F                = 400.0;  // suggested feed speed
    private static final double FEEDER_HOLD_RPM  = 0.0;    // stop when not ready

    // Ticks per revolution (output shaft)
    private static final double FLYWHEEL_TPR = 28.0;
    private static final double FEEDER_TPR   = 537.7;

    private static final double FEEDER_RPM = 400;

    // Targets
    // Default launcher speed. Every time the OpMode starts, the target resets to this.
    private static final double DEFAULT_LAUNCHER_RPM = 2400.0;  // +150 for corrected F=13.8

    // Current target — NOT static, so D-pad / preset / auto-aim changes
    // are thrown away when the OpMode ends instead of carrying into the next run.
    private double FLYWHEEL_TARGET_RPM = DEFAULT_LAUNCHER_RPM;
    private static final double FLYWHEEL_TOLERANCE   = 100.0;  // Tighter tolerance to prevent firing during overshoot

    // PIDF tuning for flywheel velocity controller (tuned values from FlyWheelTuner.java)
    private static final double FLYWHEEL_P = 20.9;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 13.8;


    // Debounce: require N consecutive "in-tolerance" reads before feeding
    private int inToleranceCount = 0;
    private int dpad_pressed = 0;
    private boolean dpadPressed = false;

    private static final int IN_TOLERANCE_REQUIRED = 3;  // Require 3 stable readings before feeding

    private static final double targetDist = 36;
    private static final double targetDistTol = 6;

    private static final double targetBearing = -3;
    private static final double targetBearingTol = 7;

    public static double remainingDistIn = targetDist;

    // Standard servo (positional)
    private Servo armServo = null;
    private boolean hasArmServo = false;

    // Servo positions
    private static final double SERVO_HOME = 0.0;
    private static final double SERVO_ACTIVE = 0.1;
    private static final double SERVO_MIN = 0.0;
    private static final double SERVO_MAX = 1.0;
    private static final double SERVO_STEP = 0.1; // speed per loop

    // --- Arm servo angle mapping (EDIT to match your mechanism) ---
    private static final double ARM_MIN_DEG = 0.0;    // angle at SERVO_MIN
    private static final double ARM_MAX_DEG = 300.0;  // angle at SERVO_MAX

    // --- Arm servo bumper edge-detect (one step per press) ---
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper  = false;

    // -----------------------------
    // ARM AUTO-AIM (distance -> angle) for RED GOAL Tag 24
    // -----------------------------
    // Distance-to-angle mapping (tune these values based on testing)
    private static final double ARM_DIST_NEAR_IN = 24.0;   // Close distance
    private static final double ARM_DIST_FAR_IN  = 60.0;   // Far distance

    private static final double ARM_DEG_NEAR = 120.0;      // Arm angle for close shots
    private static final double ARM_DEG_FAR  = 150.0;      // Arm angle for far shots

    private boolean armAutoAim = false;       // auto-aim mode: no button turns this on now (presets removed); hold gamepad1 X to auto-align
    private static final double AUTO_AIM_STICK_OVERRIDE = 0.2;  // turn stick beyond this = driver takes over
    private boolean lastArmToggle = false;    // edge detect for toggle

//    private final FlyWheelTuner flywheeltuner = new FlyWheelTuner();

    // launcher_rights
//    private final Feederlauncher_right leftFeederlauncher_right  = new Feederlauncher_right();
//    private final Feederlauncher_right rightFeederlauncher_right = new Feederlauncher_right();

    // -----------------------------
    // SYNCHRONIZED FEEDER/INTAKE CONTROL
    // -----------------------------
    private double leftServoDelay = 0.0;     // Left servo starts immediately (no delay)
    private double rightServoDelay = 1.0;    // Right servo starts after 1 second delay
    private static final double DELAY_STEP = 0.1;  // 0.1 second (100ms) per press
    private static final double MIN_DELAY = 0.0;
    private static final double MAX_DELAY = 5.0;

    // Servo speed matching
    // Left servo: 300° speed servo (standard speed)
    // Right servo: 5-turn super speed servo (needs to be slowed down to match left)
    private static final double LEFT_SERVO_POWER = 1.0;   // 300° servo at full speed
    private static final double RIGHT_SERVO_POWER = 0.5;   // Super speed servo - opposite direction, 50% power to match speed (290 RPM * 0.5 ≈ 145 RPM)

    // Auto-shoot duration multiplier (when auto-aim is active)
    private static final double AUTO_SHOOT_DURATION_MULTIPLIER = 1.4;  // Run servos 40     % longer when auto-aiming
    private static final double AUTO_SHOOT_GAP_SECONDS = 0.5;  // 0.5 second gap between servos in auto-shoot mode

    // Edge detection for delay adjustment (gamepad2)
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // Edge detection for RPM adjustment (gamepad1) 
    private boolean lastGp1DpadUp = false;
    private boolean lastGp1DpadDown = false;
    private static final double RPM_STEP = 50.0;
    private static final double MAX_LAUNCHER_RPM = 2500.0;  // highest launcher speed allowed (D-pad and auto-aim)

    // Edge detection for RPM adjustment (gamepad2 D-pad left/right)
    private boolean lastGp2DpadLeft  = false;
    private boolean lastGp2DpadRight = false;

    // Synchronized feeding state
    private boolean feedingActive = false;
    private long feedingStartTime = 0;
    private boolean lastYButton = false;    // Edge detect for GP2 Y preset
    private boolean lastRTrigger = false;   // Edge detect for GP2 RT preset
    private boolean lastLTrigger = false;   // Edge detect for GP2 LT preset
    private boolean lastAButton = false;    // Edge detect for A button toggle (feeding)
    private boolean cameraRecoveryAttempted = false;  // One-shot camera recovery flag

    // Camera exposure — adjustable via GP1 bumpers (LB/RB) and D-pad L/R (gain)
    private long currentExposure = CameraSettings.exposure;
    private int  currentGain    = CameraSettings.gain;
    private static final long EXPOSURE_STEP = 1;  // ms per click
    private static final int  GAIN_STEP     = 25; // per click
    private boolean lastGp1LB = false;
    private boolean lastGp1RB = false;
    private boolean lastGp1DpadLeft  = false;
    private boolean lastGp1DpadRight = false;

    @Override
    public void init() {
        // Load saved camera settings (survives reboot)
        CameraSettings.load(hardwareMap);
        currentExposure = CameraSettings.exposure;
        currentGain = CameraSettings.gain;

        // Motors
        frontLeft  = getMotor("left_front_drive");
        frontRight = getMotor("right_front_drive");
        backLeft   = getMotor("left_back_drive");
        backRight  = getMotor("right_back_drive");
        intake     = getMotor("intake");
        flywheel   = getMotorEx("launcher_right"); // needs DcMotorEx for velocity
        flywheel2  = getMotorEx("launcher_left"); // needs DcMotorEx for velocity


//        flywheel   = flywheeltuner.init(telemetry, hardwareMap, gamepad1);

        hasFrontLeft  = (frontLeft  != null);
        hasFrontRight = (frontRight != null);
        hasBackLeft   = (backLeft   != null);
        hasBackRight  = (backRight  != null);
        hasIntake     = (intake     != null);
        hasFlywheel   = (flywheel   != null);
        hasFlywheel2  = (flywheel2  != null);
        hasAnyFlywheel = hasFlywheel || hasFlywheel2;

        // Drivetrain directions
        if (hasFrontLeft)  frontLeft.setDirection(DcMotor.Direction.REVERSE);
        if (hasBackLeft)   backLeft.setDirection(DcMotor.Direction.REVERSE);
        if (hasFrontRight) frontRight.setDirection(DcMotor.Direction.FORWARD);
        if (hasBackRight)  backRight.setDirection(DcMotor.Direction.FORWARD);

        if (hasFrontLeft)  frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (hasBackLeft)  backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (hasFrontRight)  frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (hasBackRight)  backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Brake
        if (hasFrontLeft)  frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (hasFrontRight) frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (hasBackLeft)   backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (hasBackRight)  backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (hasIntake) {
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setDirection(DcMotor.Direction.REVERSE);
        }

        if (hasFlywheel) {
            // Shooter usually FLOATS on zero, so wheel can spin down naturally.
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            // We'll switch to RUN_USING_ENCODER so .setVelocity() works in loop()
            flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setDirection(LAUNCHER_RIGHT_DIRECTION);   // opposite of left

            // Apply tuned PIDF for faster recovery after each ball (must come after RUN_USING_ENCODER)
            PIDFCoefficients flywheelPIDF = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        }

        if (hasFlywheel2) {
            // Shooter usually FLOATS on zero, so wheel can spin down naturally.
            flywheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            // We'll switch to RUN_USING_ENCODER so .setVelocity() works in loop()
            flywheel2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel2.setDirection(LAUNCHER_LEFT_DIRECTION);   // opposite of right

            // Apply tuned PIDF for faster recovery after each ball (must come after RUN_USING_ENCODER)
            PIDFCoefficients flywheel2PIDF = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
            flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheel2PIDF);
        }

        // Feeder motor
        try {
            feederMotor = hardwareMap.get(DcMotorEx.class, "feeder");
            feederMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            feederMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            feederMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            hasFeederMotor = true;
        } catch (Exception e) {
            telemetry.addLine("⚠️ Feeder motor not found (name: 'feeder').");
        }

        // LEFT feeder servo
        try {
            feederServoLeft = hardwareMap.get(CRServo.class, "feeder");
            feederServoLeft.setPower(0.0);
            hasFeederServoLeft = true;
        } catch (Exception e) {
            telemetry.addLine("⚠️ Feeder servo not found (name: 'feeder').");
        }

        // RIGHT feeder servo
        try {
            feederServoRight = hardwareMap.get(CRServo.class, "feederServoRight");
            feederServoRight.setPower(0.0);
            hasFeederServoRight = true;
        } catch (Exception e) {
//            telemetry.addLine("⚠️ Right feeder servo not found (name: 'feederServoRight').");
        }
        // ARM SERVO
        try {
            armServo = hardwareMap.get(Servo.class, "armServo");
            armServo.scaleRange(0.2,0.8);
            armServo.setPosition(degToServoPos(120.0));  // start at 120° (close/medium shooting position)
            hasArmServo = true;
        } catch (Exception e) {
            telemetry.addLine("⚠️ Arm servo not found (name: 'armServo').");
        }

        // Limelight 3A AprilTag detection
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.setPollRateHz(100);
            // Start on the exposure that worked last time (if one was saved)
            loadSavedExposure();
            loadSideZero();
            limelight.pipelineSwitch(EXPOSURE_PIPELINES[exposurePipeIdx]);
            lastPipeSwitchMs = System.currentTimeMillis();
            limelight.start();
            telemetry.addLine("✅ Limelight connected");
        } catch (Exception e) {
            limelight = null;
            telemetry.addLine("⚠️ Limelight not found (name: 'limelight') — running without camera");
        }

        // RGB
        light.init(hardwareMap, telemetry, "indicator");
        light.blue();

        // Power monitoring: hubs + every motor that is plugged in
        hubs = hardwareMap.getAll(LynxModule.class);
        // BULK READS: all encoder/velocity reads on a hub come back in ONE message per loop
        // instead of one message each. Cache is cleared at the top of every loop().
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        powerMotors[CH_FL]     = asEx(frontLeft);
        powerMotors[CH_FR]     = asEx(frontRight);
        powerMotors[CH_BL]     = asEx(backLeft);
        powerMotors[CH_BR]     = asEx(backRight);
        powerMotors[CH_INTAKE] = asEx(intake);
        powerMotors[CH_FW_L]   = flywheel2;                         // launcher_left
        powerMotors[CH_FW_R]   = flywheel;                          // launcher_right
        powerMotors[CH_FEEDER] = hasFeederMotor ? feederMotor : null;

        // Battery voltage sensor (built into the Control Hub)
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            if (vs.getVoltage() > 0) {
                batterySensor = vs;
                batteryVolts = vs.getVoltage();
                break;
            }
        }
    }

    @Override
    public void loop() {
        loopCount++;

        // Fresh bulk data for this loop (must happen before any encoder/velocity read)
        if (hubs != null) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
        }

        // Loop timing (for the "Loop" telemetry line)
        long nowNs = System.nanoTime();
        if (lastLoopNs != 0) {
            double ms = (nowNs - lastLoopNs) / 1e6;
            loopMsAvg = (loopMsAvg == 0.0) ? ms : 0.9 * loopMsAvg + 0.1 * ms;
            if (ms > loopMsMax) loopMsMax = ms;
        }
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();
        if (nowMs - loopMaxResetMs >= 1000) {   // show the worst loop of the last second
            loopMsMaxShown = loopMsMax;
            loopMsMax = 0.0;
            loopMaxResetMs = nowMs;
        }

        // -----------------------------
        // LIMELIGHT: read tags, then auto-pick exposure if needed
        // -----------------------------
        readLimelight();
        // Scan exposures only when the driver is trying to aim (X held / auto-aim on)
        updateExposureScan(gamepad1.x || armAutoAim);

        // gamepad1 BACK: "the robot is straight in front of the HIVE now" -> set side angle 0°
        boolean backNow = gamepad1.back;
        if (backNow && !lastGp1Back && sideAngleValid && upCell >= 0) {
            sideZeroDeg[upCell] = sideAngleRawDeg;          // zero for the CELL we're looking at
            saveSideZero(upCell, sideZeroDeg[upCell]);
        }
        lastGp1Back = backNow;

        // RGB indicator:
        //   GREEN  = tag detected, aligned (<5°)
        //   BLUE   = tag detected, not yet aligned
        //   WHITE  = no tag detected (always on)
        // When feedingActive: blinks 0.25s normal color / 0.25s red so driver knows feed is running
        if (feedingActive) {
            boolean normalPhase = (System.currentTimeMillis() % 500) < 250;
            if (normalPhase) {
                if (webcamTagDetected && Math.abs(webcamBearing) < 5.0) {
                    light.green();   // aligned
                } else if (webcamTagDetected) {
                    light.blue();    // tag visible, not aligned
                } else {
                    light.white();   // no tag — white so blink is visible even without tag
                }
            } else {
                light.red();         // blink phase — always red so driver sees feed is active
            }
        } else {
            // Not feeding — solid color based on tag state
            if (webcamTagDetected && Math.abs(webcamBearing) < 5.0) {
                light.green();       // aligned
            } else if (webcamTagDetected) {
                light.blue();        // tag visible, not aligned
            } else {
                light.white();       // no tag — stays on (white) instead of going red
            }
        }

        //----------------------------------
        // 1. DRIVE: mecanum with gamepad1 + AUTO-ORIENTATION
        //----------------------------------
        double y  = -gamepad1.left_stick_y;   // forward = +1
        double x  =  gamepad1.left_stick_x;   // strafe right = +1
        double rx =  gamepad1.right_stick_x;  // rotate right = +1

        // AUTO-ORIENTATION: Override rotation when X button is HELD and tag detected
        // Turn toward the HIVE when:
        //   - gamepad1 X is held (any mode), OR
        //   - auto-aim is ON and the driver isn't using the turn stick
        //     (push the right stick past 0.2 to take over turning yourself)
        boolean driverTurning = Math.abs(gamepad1.right_stick_x) > AUTO_AIM_STICK_OVERRIDE;
        boolean autoOrientActive = gamepad1.x || (armAutoAim && !driverTurning);

        if (autoOrientActive && webcamTagDetected) {
            // Calculate correction based on bearing error
            // Bearing: Positive = tag is to the right, Negative = tag is to the left
            // At >85": aim 2° off-center to compensate for long-range arc; otherwise aim straight (0°)
            double targetBearing = (webcamDistance > 85.0) ? 2.0 : 0.0;
            double bearingError = -webcamBearing + targetBearing;

            // Only apply correction if outside tolerance
            if (Math.abs(bearingError) > ORIENTATION_TOLERANCE) {
                // Proportional control: turn to face tag
                double correctionPower = bearingError * ORIENTATION_KP;

                // Clamp to min/max power
                if (Math.abs(correctionPower) < ORIENTATION_MIN_POWER) {
                    correctionPower = Math.signum(correctionPower) * ORIENTATION_MIN_POWER;
                }
                correctionPower = Math.max(-ORIENTATION_MAX_POWER, Math.min(ORIENTATION_MAX_POWER, correctionPower));

                // Override rotation stick with auto-orientation
                rx = correctionPower;
            } else {
                // Within tolerance - stop rotating
                rx = 0.0;
            }
        }

        double flPower = y + x + rx;
        double blPower = y - x + rx;
        double frPower = y - x - rx;
        double brPower = y + x - rx;

        double max = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        flPower /= max;
        blPower /= max;
        frPower /= max;
        brPower /= max;

        if (hasFrontLeft)  frontLeft.setPower(flPower);
        if (hasBackLeft)   backLeft.setPower(blPower);
        if (hasFrontRight) frontRight.setPower(frPower);
        if (hasBackRight)  backRight.setPower(brPower);

        //----------------------------------
        // 2. DELAY ADJUSTMENT (D-PAD UP/DOWN)
        // Adjusts delay between left and right feeder servos
        //----------------------------------
        boolean dpadUpNow = gamepad2.dpad_up;
        boolean dpadDownNow = gamepad2.dpad_down;

        // Rising edge detect for UP - increase right servo delay
        if (dpadUpNow && !lastDpadUp) {
            rightServoDelay += DELAY_STEP;
            if (rightServoDelay > MAX_DELAY) {
                rightServoDelay = MAX_DELAY;
            }
        }

        // Rising edge detect for DOWN - decrease right servo delay
        if (dpadDownNow && !lastDpadDown) {
            rightServoDelay -= DELAY_STEP;
            if (rightServoDelay < MIN_DELAY) {
                rightServoDelay = MIN_DELAY;
            }
        }

        lastDpadUp = dpadUpNow;
        lastDpadDown = dpadDownNow;

        //----------------------------------
        // 2b. GAMEPAD1 D-PAD: ADJUST FLYWHEEL RPM ±50
        //----------------------------------
        boolean gp1DpadUpNow   = gamepad1.dpad_up;
        boolean gp1DpadDownNow = gamepad1.dpad_down;

        if (gp1DpadUpNow && !lastGp1DpadUp) {
            FLYWHEEL_TARGET_RPM += RPM_STEP;
            if (FLYWHEEL_TARGET_RPM > MAX_LAUNCHER_RPM) FLYWHEEL_TARGET_RPM = MAX_LAUNCHER_RPM;
            activePreset = "Manual";
        }
        if (gp1DpadDownNow && !lastGp1DpadDown) {
            FLYWHEEL_TARGET_RPM -= RPM_STEP;
            if (FLYWHEEL_TARGET_RPM < 0) FLYWHEEL_TARGET_RPM = 0;
            activePreset = "Manual";
        }

        lastGp1DpadUp   = gp1DpadUpNow;
        lastGp1DpadDown = gp1DpadDownNow;

        //----------------------------------
        // 2c. GAMEPAD2 D-PAD LEFT/RIGHT: ADJUST LAUNCHER RPM ±50
        //     LEFT = slower (-50), RIGHT = faster (+50). One step per press.
        //----------------------------------
        boolean gp2DpadLeftNow  = gamepad2.dpad_left;
        boolean gp2DpadRightNow = gamepad2.dpad_right;

        if (gp2DpadRightNow && !lastGp2DpadRight) {
            FLYWHEEL_TARGET_RPM += RPM_STEP;
            if (FLYWHEEL_TARGET_RPM > MAX_LAUNCHER_RPM) FLYWHEEL_TARGET_RPM = MAX_LAUNCHER_RPM;
            activePreset = "Manual";
        }
        if (gp2DpadLeftNow && !lastGp2DpadLeft) {
            FLYWHEEL_TARGET_RPM -= RPM_STEP;
            if (FLYWHEEL_TARGET_RPM < 0) FLYWHEEL_TARGET_RPM = 0;
            activePreset = "Manual";
        }

        lastGp2DpadLeft  = gp2DpadLeftNow;
        lastGp2DpadRight = gp2DpadRightNow;



        //----------------------------------
        // 3. AUTO-AIM — now ONLY turns the robot to face the HIVE (see section 1).
        //    It does NOT change launcher RPM or arm angle anymore; those stay
        //    wherever the presets / D-pad / bumpers put them.
        //    (Old distance -> RPM/angle code is still in RPM_per_dist if we want it back.)
        //----------------------------------

        //----------------------------------
        // 4. SYNCHRONIZED FEEDER/INTAKE (A BUTTON)
        // Sequence: Left servo immediately -> Right servo after delay
        //----------------------------------
        boolean aButtonNow = gamepad2.a;

        // Rising edge detect: toggle feeding state
        if (aButtonNow && !lastAButton) {
            feedingActive = !feedingActive;
            if (feedingActive) {
                feedingStartTime = System.currentTimeMillis();
                // Reset flywheel stats for this feeding session
                overshootSum = 0; overshootCount = 0;
                undershootSum = 0; undershootCount = 0;
                recoverySum = 0; recoveryCount = 0;
                wasAtSpeed = false;
            }
        }
        lastAButton = aButtonNow;

        // Execute synchronized feeding sequence
        if (feedingActive) {
            long elapsedMs = System.currentTimeMillis() - feedingStartTime;
            double elapsedSeconds = elapsedMs / 1000.0;

            // Apply duration multiplier and gap when auto-aim is active
            double effectiveServoDelay = rightServoDelay;
            double gapDuration = 0.0;  // Gap between servos (only in auto-shoot mode)

            if (armAutoAim) {
                effectiveServoDelay *= AUTO_SHOOT_DURATION_MULTIPLIER;
                gapDuration = AUTO_SHOOT_GAP_SECONDS;
            }

            // Calculate cycle time with gap
            // Cycle: left servo → gap → right servo → gap → repeat
            double cycleTime = effectiveServoDelay * 2.0 + gapDuration * 2.0;

            // Loop the sequence by taking modulo of elapsed time
            double timeInCycle = elapsedSeconds % cycleTime;

            // Run intake during shooting (hold gamepad2 X to reverse/unjam)
            if (hasIntake) {
                intake.setPower(gamepad2.x ? 1.0 : -1.0);
            }

            // SINGLE FEEDER: run continuously while feeding is active
            if (hasFeederServoLeft) {
                feederServoLeft.setPower(LEFT_SERVO_POWER);
            }
        } else {
            // Feeding stopped: turn everything off
            if (hasIntake) {
                intake.setPower(0.0);
            }
            if (hasFeederServoLeft) {
                feederServoLeft.setPower(0.0);
            }
            if (hasFeederServoRight) {
                feederServoRight.setPower(0.0);
            }
        }

        //----------------------------------
        // 5. MANUAL INTAKE CONTROL (gamepad2 B = forward, X = reverse/unjam)
        //----------------------------------
        // Allow manual override when NOT in feeding mode
        if (!feedingActive) {
            if (hasIntake) {
                if (gamepad2.x) {
                    intake.setPower(1.0);   // X held = reverse (unjam)
                } else if (gamepad2.b) {
                    intake.setPower(-1.0);  // B held = normal intake
                } else {
                    intake.setPower(0.0);
                }
            }
        }

        //----------------------------------
        // 5. FEEDER SERVOS OFF WHEN NOT FEEDING
        //    (D-pad left/right used to run these by hand; they now adjust
        //     launcher RPM — see section 2c. Use gamepad2 A to feed.)
        //----------------------------------
        if (!feedingActive) {
            if (hasFeederServoLeft)  feederServoLeft.setPower(0.0);
            if (hasFeederServoRight) feederServoRight.setPower(0.0);
        }

        //----------------------------------
        // 6. ARM SERVO CONTROL (ONE STEP PER PRESS)
        // Works in every mode — auto-aim no longer moves the arm
        //----------------------------------
        if (hasArmServo) {
            double servoPos = armServo.getPosition();

            boolean rbNow = gamepad2.right_bumper;
            boolean lbNow = gamepad2.left_bumper;

            // Rising-edge detect: only step once when bumper is first pressed
            if (rbNow && !lastRightBumper) {
                servoPos += SERVO_STEP;
            } else if (lbNow && !lastLeftBumper) {
                servoPos -= SERVO_STEP;
            }

            // Save states for next loop
            lastRightBumper = rbNow;
            lastLeftBumper  = lbNow;

            // Clamp and apply
            servoPos = Math.max(SERVO_MIN, Math.min(SERVO_MAX, servoPos));
            armServo.setPosition(servoPos);
        }

        // ----------------------------------
        // 7. PRESETS — REMOVED (Y / RT / LT no longer change RPM or arm angle).
        //    Launcher RPM: D-pad (gamepad1 up/down, gamepad2 left/right).
        //    Arm angle:    gamepad2 bumpers.
        // ----------------------------------

        //----------------------------------
        // 9. FLYWHEEL + FEEDER MOTOR SEQUENCE
        //----------------------------------
        if (hasAnyFlywheel) {
            // Spin up whichever launcher(s) are plugged in. Same speed for both;
            // the opposite spin comes from LAUNCHER_LEFT/RIGHT_DIRECTION set in init().
            double targetTPS = rpmToTicksPerSec(FLYWHEEL_TARGET_RPM, FLYWHEEL_TPR);
            // Only send when the target changed (or as a periodic safety re-send)
            loopsSinceFlywheelSend++;
            if (targetTPS != lastSentFlywheelTPS || loopsSinceFlywheelSend >= RESEND_EVERY_LOOPS) {
                if (hasFlywheel)  flywheel.setVelocity(targetTPS);
                if (hasFlywheel2) flywheel2.setVelocity(targetTPS);
                lastSentFlywheelTPS = targetTPS;
                loopsSinceFlywheelSend = 0;
            }

            // Read actual RPM — throttled to every 5th loop to reduce blocking USB reads
            // (PIDF runs on motor controller hardware, so flywheel stays at speed between reads)
            if (loopCount % 5 == 0) {
                if (hasFlywheel) {
                    cachedFlywheelRPM = ticksPerSecToRPM(flywheel.getVelocity(), FLYWHEEL_TPR);
                }
                if (hasFlywheel2) {
                    cachedFlywheel2RPM = ticksPerSecToRPM(flywheel2.getVelocity(), FLYWHEEL_TPR);
                }
            }

            // "At speed" only when EVERY launcher that is plugged in is within tolerance
            boolean rightOk = !hasFlywheel  || Math.abs(cachedFlywheelRPM  - FLYWHEEL_TARGET_RPM) <= FLYWHEEL_TOLERANCE;
            boolean leftOk  = !hasFlywheel2 || Math.abs(cachedFlywheel2RPM - FLYWHEEL_TARGET_RPM) <= FLYWHEEL_TOLERANCE;
            boolean atSpeed = rightOk && leftOk;

            // For stats: average of the launchers that are present
            double currentRPM = (hasFlywheel && hasFlywheel2)
                    ? (cachedFlywheelRPM + cachedFlywheel2RPM) / 2.0
                    : (hasFlywheel ? cachedFlywheelRPM : cachedFlywheel2RPM);

            // Track flywheel stats only during auto-shoot
            if (feedingActive && loopCount % 5 == 0) {
                double deviation = currentRPM - FLYWHEEL_TARGET_RPM;
                if (deviation > 0) {
                    overshootSum += deviation;
                    overshootCount++;
                } else if (deviation < -10) {
                    undershootSum += deviation;
                    undershootCount++;
                }
                if (wasAtSpeed && !atSpeed) {
                    recoveryStartTime = System.currentTimeMillis();
                } else if (!wasAtSpeed && atSpeed && recoveryStartTime > 0) {
                    recoverySum += System.currentTimeMillis() - recoveryStartTime;
                    recoveryCount++;
                }
                wasAtSpeed = atSpeed;
            }

            if (atSpeed) {
                inToleranceCount = Math.min(inToleranceCount + 1, IN_TOLERANCE_REQUIRED);
            } else {
                inToleranceCount = 0;
            }

            // Run feeder motor only when flywheel is stably at speed
            if (hasFeederMotor) {
                if (inToleranceCount >= IN_TOLERANCE_REQUIRED) {
                    double feederTPS = rpmToTicksPerSec(FEEDER_RPM, FEEDER_TPR);
                    loopsSinceFeederSend++;
                    if (feederTPS != lastSentFeederTPS || loopsSinceFeederSend >= RESEND_EVERY_LOOPS) {
                        feederMotor.setVelocity(feederTPS);
                        lastSentFeederTPS = feederTPS;
                        loopsSinceFeederSend = 0;
                    }
                }
            }

        }

        //----------------------------------
        // 10. TELEMETRY — condensed for Driver Station
        //----------------------------------

        // --- LOOP TIME ---
        telemetry.addData("Loop", "%.1f ms avg (%.0f Hz) | worst %.0f ms",
                loopMsAvg, loopMsAvg > 0 ? 1000.0 / loopMsAvg : 0.0, loopMsMaxShown);

        // --- BATTERY ---
        if (batterySensor != null) {
            // Read every 10th loop (it's a hub read) and smooth out dips when motors load up
            if (loopCount % 10 == 0) {
                double v = batterySensor.getVoltage();
                if (v > 0) batteryVolts = 0.8 * batteryVolts + 0.2 * v;
            }
            double pct = (batteryVolts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100.0;
            pct = Math.max(0.0, Math.min(100.0, pct));
            telemetry.addData("Battery", "%.0f%% (%.2f V)%s",
                    pct, batteryVolts, batteryVolts < BATTERY_LOW_V ? "  LOW - SWAP" : "");
        } else {
            telemetry.addData("Battery", "no voltage sensor");
        }

        // --- POWER USAGE (who is using the battery) ---
        // Turned off: set SHOW_POWER_USAGE = true to bring the POWER section back.
        // (When off, the current readings are skipped too, so the loop runs faster.)
        if (SHOW_POWER_USAGE) {
            updatePowerReadings();
            showPowerTelemetry();
        }

        // --- FLYWHEEL SPEED ---
        if (hasAnyFlywheel) {
            telemetry.addData("FW Target", "%.0f RPM", FLYWHEEL_TARGET_RPM);
            if (hasFlywheel2) {
                boolean leftAtSpeed = Math.abs(cachedFlywheel2RPM - FLYWHEEL_TARGET_RPM) <= FLYWHEEL_TOLERANCE;
                telemetry.addData("FW Left", "%.0f RPM (%+.0f) %s [%s]",
                        cachedFlywheel2RPM, cachedFlywheel2RPM - FLYWHEEL_TARGET_RPM,
                        leftAtSpeed ? "READY" : "...", LAUNCHER_LEFT_DIRECTION);
            } else {
                telemetry.addData("FW Left", "NOT FOUND (launcher_left)");
            }
            if (hasFlywheel) {
                boolean rightAtSpeed = Math.abs(cachedFlywheelRPM - FLYWHEEL_TARGET_RPM) <= FLYWHEEL_TOLERANCE;
                telemetry.addData("FW Right", "%.0f RPM (%+.0f) %s [%s]",
                        cachedFlywheelRPM, cachedFlywheelRPM - FLYWHEEL_TARGET_RPM,
                        rightAtSpeed ? "READY" : "...", LAUNCHER_RIGHT_DIRECTION);
            } else {
                telemetry.addData("FW Right", "NOT FOUND (launcher_right)");
            }
        } else {
            telemetry.addData("FW", "NO LAUNCHERS FOUND (launcher_left / launcher_right)");
        }

        // --- LIMELIGHT / APRILTAG ---
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT FOUND");
        } else {
            // getStatus() is a slow request to the camera — refresh the FPS once per second
            if (nowMs - lastLlStatusMs >= LL_STATUS_PERIOD_MS) {
                try {
                    LLStatus st = limelight.getStatus();
                    cachedLlFps       = st.getFps();
                    cachedLlPipeIndex = st.getPipelineIndex();
                    cachedLlPipeType  = st.getPipelineType();
                } catch (Exception e) {
                    cachedLlFps = 0.0;
                    cachedLlPipeType = "status error";
                }
                lastLlStatusMs = nowMs;
            }
            telemetry.addData("Limelight", "%.0f FPS | %s",
                    cachedLlFps,
                    llResultValid ? "target found" : "no target");

            // --- DIAGNOSTICS: what is the camera actually doing? ---
            boolean aprilTagPipe = cachedLlPipeType != null
                    && cachedLlPipeType.toLowerCase().contains("fiducial");
            telemetry.addData("LL Pipeline", "#%d %s%s",
                    cachedLlPipeIndex, cachedLlPipeType,
                    aprilTagPipe ? " (AprilTag OK)" : "  <-- NOT AprilTag! set pipeline 0 to AprilTag");
            if (cachedLlPipeIndex >= 0 && cachedLlPipeIndex != EXPOSURE_PIPELINES[exposurePipeIdx]
                    && System.currentTimeMillis() - lastPipeSwitchMs > 2000) {
                telemetry.addLine("  ! Camera is on pipeline " + cachedLlPipeIndex
                        + ", code asked for " + EXPOSURE_PIPELINES[exposurePipeIdx]);
            }
            addExposureTelemetry();
            if (!llHaveResult) {
                telemetry.addData("LL Result", "none yet (camera still booting?)");
            } else {
                telemetry.addData("LL Result", "frame age %d ms | tags in view: %d%s",
                        llFrameAgeMs, llTagCount,
                        llFrameAgeMs > 500 ? "  <-- STALE, camera not updating" : "");
            }
            if (webcamTagDetected) {
                telemetry.addData("Blue HIVE", "%s CELL up | %d/4 tags (%s)",
                        CELL_NAMES[upCell], clusterTagCount, clusterTagIds);
                telemetry.addData("Target", "%.0f\" @ %.1f° (center of cluster)",
                        webcamDistance, webcamBearing);
                if (!sideAngleValid) {
                    telemetry.addData("Side angle", "-- (needs 3D on in the Limelight pipeline)");
                } else if (Double.isNaN(sideZeroDeg[upCell])) {
                    telemetry.addData("Side angle", "raw %.0f° - not zeroed for %s CELL: stand straight in front, press gp1 BACK",
                            sideAngleRawDeg, CELL_NAMES[upCell]);
                } else {
                    double side = wrapDeg(sideAngleRawDeg - sideZeroDeg[upCell]);
                    telemetry.addData("Side angle", "%+.0f° from straight-on%s",
                            side, Math.abs(side) <= 5 ? "  (STRAIGHT ON)" : "");
                }
            } else if (llTagCount > 0) {
                telemetry.addData("Blue HIVE", "NOT SEEN (sees other ids: %s)", llTagIds);
            } else {
                telemetry.addData("Blue HIVE", "NOT SEEN - no tags in view");
            }
        }


        if (feedingActive) {
            double delay = rightServoDelay * (armAutoAim ? AUTO_SHOOT_DURATION_MULTIPLIER : 1.0);
            telemetry.addData("Feed", "ON (%.2fs)", delay);
        } else {
            telemetry.addData("Feed", "OFF");
        }

        if (feedingActive && hasAnyFlywheel) {
            double avgOver = overshootCount > 0 ? overshootSum / overshootCount : 0;
            double avgUnder = undershootCount > 0 ? undershootSum / undershootCount : 0;
            long avgRec = recoveryCount > 0 ? recoverySum / recoveryCount : 0;
            telemetry.addData("FW Stats", "+%.0f / %.0f avg | %dms avg rec", avgOver, avgUnder, avgRec);
        }

        telemetry.addData("Intake", gamepad2.x ? "REV" : (gamepad2.b ? "RUN" : "---"));

        telemetry.update();
    }

    // -------------------------------------------------
    // LIMELIGHT READ — fills webcamTagDetected / webcamBearing / webcamDistance etc.
    // Called from loop() AND init_loop() so INIT can find the tags too.
    // -------------------------------------------------
    private void readLimelight() {
        // -----------------------------
        // WEBCAM APRILTAG DETECTION (for auto-orientation AND auto-aim)
        // -----------------------------
        webcamTagDetected = false;
        sideAngleValid = false;
        llResultValid = false;
        llTagCount = 0;
        llTagIds = "";
        webcamTagId = -1;
        clusterTagCount = 0;
        clusterTagIds = "";
        // NOTE: upCell is NOT reset — we remember the last up CELL between loops

        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            llHaveResult = (result != null);
            llFrameAgeMs = (result != null) ? result.getStaleness() : -1;
            llResultPipeIndex = (result != null) ? result.getPipelineIndex() : -1;
            if (result != null && result.isValid()) {
                llResultValid = true;
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                llTagCount = tags.size();
                StringBuilder ids = new StringBuilder();
                for (LLResultTypes.FiducialResult t : tags) {
                    ids.append(t.getFiducialId()).append(' ');
                }
                llTagIds = ids.toString().trim();

                // -------------------------------------------------
                // BLUE HIVE CLUSTER TRACKING
                // Each blue CELL has a 4-tag cluster on its underside.
                // Sum up each cluster separately so we can (1) tell which
                // CELL is facing up and (2) aim at the CENTER of all 4 tags
                // instead of whichever single tag happened to be first.
                // -------------------------------------------------
                double[] sumTx   = new double[2];   // [0] = audience CELL, [1] = far CELL
                double[] sumTy   = new double[2];
                double[] sumDist = new double[2];
                double[] sumSideSin = new double[2];   // side angle, averaged as a direction
                double[] sumSideCos = new double[2];
                int[]    sideCount  = new int[2];
                int[]    count   = new int[2];
                StringBuilder[] clusterIds = { new StringBuilder(), new StringBuilder() };

                for (LLResultTypes.FiducialResult tag : tags) {
                    int c = blueCellForTag(tag.getFiducialId());
                    if (c < 0) continue;              // not a blue CELL tag
                    sumTx[c] += tag.getTargetXDegrees();
                    sumTy[c] += tag.getTargetYDegrees();
                    Pose3D p = tag.getTargetPoseCameraSpace();
                    double px = p.getPosition().x, py = p.getPosition().y, pz = p.getPosition().z;
                    sumDist[c] += Math.sqrt(px * px + py * py + pz * pz) * 39.3701;  // meters -> inches
                    // Where is the camera, seen from the tag? (tag's own x/y plane = flat under the CELL)
                    try {
                        Pose3D cam = tag.getCameraPoseTargetSpace();
                        double cx = cam.getPosition().x, cy = cam.getPosition().y;
                        if (Math.abs(cx) + Math.abs(cy) > 1e-6) {
                            double a = Math.atan2(cx, cy);
                            sumSideSin[c] += Math.sin(a);
                            sumSideCos[c] += Math.cos(a);
                            sideCount[c]++;
                        }
                    } catch (Exception e) {
                        // no 3D pose for this tag — skip it for the side angle
                    }
                    count[c]++;
                    clusterIds[c].append(tag.getFiducialId()).append(' ');
                }

                // Pick the UP-facing CELL.
                // Only one cluster seen -> that's it.
                // Both seen -> the one higher in the image (larger ty) is the raised CELL.
                // HYSTERESIS: stick with the current CELL unless the other is clearly higher,
                // so the target doesn't flicker when both are barely in view.
                int chosen = -1;
                if (count[0] > 0 && count[1] == 0) {
                    chosen = 0;
                } else if (count[1] > 0 && count[0] == 0) {
                    chosen = 1;
                } else if (count[0] > 0 && count[1] > 0) {
                    double ty0 = sumTy[0] / count[0];
                    double ty1 = sumTy[1] / count[1];
                    if (upCell >= 0 && Math.abs(ty0 - ty1) < CELL_SWITCH_MARGIN_DEG) {
                        chosen = upCell;              // too close to call: keep current
                    } else {
                        chosen = (ty0 > ty1) ? 0 : 1;
                    }
                }

                if (chosen >= 0) {
                    if (upCell >= 0 && chosen != upCell) {
                        hiveFlipCount++;              // target CELL changed -> HIVE probably TIPPED
                    }
                    upCell = chosen;
                    webcamTagDetected = true;
                    clusterTagCount = count[chosen];
                    clusterTagIds = clusterIds[chosen].toString().trim();
                    webcamTagId = -1;                 // aiming at the cluster, not one tag
                    // Limelight tx is + to the right; our bearing is + to the left, so flip the sign
                    webcamBearing  = -(sumTx[chosen] / count[chosen]);
                    webcamDistance =   sumDist[chosen] / count[chosen];
                    if (sideCount[chosen] > 0) {
                        sideAngleRawDeg = Math.toDegrees(Math.atan2(sumSideSin[chosen], sumSideCos[chosen]));
                        sideAngleValid = true;
                    }
                }
            }
        }
    }

    // -------------------------------------------------
    // EXPOSURE AUTO-SCAN
    // Each pipeline in EXPOSURE_PIPELINES is a copy of the AprilTag pipeline with a
    // different exposure (set up in the Limelight web page). If the blue HIVE tags
    // aren't found, try the next one; as soon as they're found, LOCK on that pipeline.
    // -------------------------------------------------
    private void updateExposureScan(boolean scanAllowed) {
        if (limelight == null) return;
        long now = System.currentTimeMillis();

        // Found the tags on the current pipeline -> lock it in
        if (webcamTagDetected && llResultPipeIndex == EXPOSURE_PIPELINES[exposurePipeIdx]) {
            exposureLocked = true;
            exposureFullPasses = 0;
            lastBlueTagSeenMs = now;
            // Remember it for next time (only writes when it actually changed)
            if (EXPOSURE_PIPELINES[exposurePipeIdx] != savedExposurePipe) {
                saveExposure(EXPOSURE_PIPELINES[exposurePipeIdx]);
            }
            return;
        }

        if (!scanAllowed) return;
        // Don't scan just because the robot briefly looked away
        if (lastBlueTagSeenMs != 0 && now - lastBlueTagSeenMs < LOST_BEFORE_SCAN_MS) return;
        // Give the camera time to actually switch and produce frames on the new pipeline
        if (now - lastPipeSwitchMs < PIPE_SETTLE_MS) return;

        // Next exposure
        exposurePipeIdx = (exposurePipeIdx + 1) % EXPOSURE_PIPELINES.length;
        if (exposurePipeIdx == 0) exposureFullPasses++;
        limelight.pipelineSwitch(EXPOSURE_PIPELINES[exposurePipeIdx]);
        lastPipeSwitchMs = now;
        exposureLocked = false;
    }

    // Side-angle zero: load / save (same storage as the exposure)
    private void loadSideZero() {
        try {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(LL_PREFS, Context.MODE_PRIVATE);
            for (int c = 0; c < 2; c++) {
                if (prefs.contains(KEY_SIDE_ZERO + c)) {
                    sideZeroDeg[c] = prefs.getFloat(KEY_SIDE_ZERO + c, 0f);
                }
            }
        } catch (Exception e) {
            sideZeroDeg[0] = Double.NaN;
            sideZeroDeg[1] = Double.NaN;
        }
    }

    private void saveSideZero(int cell, double zeroDeg) {
        try {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(LL_PREFS, Context.MODE_PRIVATE);
            prefs.edit().putFloat(KEY_SIDE_ZERO + cell, (float) zeroDeg).apply();
        } catch (Exception e) {
            // not saved — still works until the program stops
        }
    }

    // Keep an angle between -180 and +180
    private double wrapDeg(double d) {
        while (d > 180)  d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    // Load the saved exposure pipeline and start from it
    private void loadSavedExposure() {
        try {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(LL_PREFS, Context.MODE_PRIVATE);
            savedExposurePipe = prefs.getInt(KEY_EXPOSURE_PIPE, -1);
        } catch (Exception e) {
            savedExposurePipe = -1;
        }
        exposurePipeIdx = 0;
        for (int i = 0; i < EXPOSURE_PIPELINES.length; i++) {
            if (EXPOSURE_PIPELINES[i] == savedExposurePipe) { exposurePipeIdx = i; break; }
        }
    }

    // Save the exposure pipeline that found the tags
    private void saveExposure(int pipeline) {
        try {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(LL_PREFS, Context.MODE_PRIVATE);
            prefs.edit().putInt(KEY_EXPOSURE_PIPE, pipeline).apply();   // apply() = saves in background
            savedExposurePipe = pipeline;
        } catch (Exception e) {
            // If saving fails, keep running — it just won't be remembered
        }
    }

    private void addExposureTelemetry() {
        if (limelight == null) return;
        int pipe = EXPOSURE_PIPELINES[exposurePipeIdx];
        if (exposureLocked) {
            telemetry.addData("Exposure", "pipeline %d LOCKED (%d of %d)%s",
                    pipe, exposurePipeIdx + 1, EXPOSURE_PIPELINES.length,
                    pipe == savedExposurePipe ? " - saved" : "");
        } else if (exposureFullPasses > 0) {
            telemetry.addData("Exposure", "tried all %d pipelines %d time(s) - NOT FOUND (now %d)",
                    EXPOSURE_PIPELINES.length, exposureFullPasses, pipe);
        } else if (savedExposurePipe >= 0 && pipe == savedExposurePipe) {
            telemetry.addData("Exposure", "using saved pipeline %d - checking...", pipe);
        } else {
            telemetry.addData("Exposure", "scanning... pipeline %d (%d of %d)",
                    pipe, exposurePipeIdx + 1, EXPOSURE_PIPELINES.length);
        }
    }

    // -------------------------------------------------
    // POWER: read ONE current channel per loop (each read is a slow hub call),
    // then add amps x time to that channel's mAh total.
    // Channel order: 8 motors, then the hub totals.
    // -------------------------------------------------
    private void updatePowerReadings() {
        int numChannels = NUM_MOTOR_CH + 1;
        // Skip channels with no motor so every loop does a useful read
        for (int tries = 0; tries < numChannels; tries++) {
            int ch = powerReadIdx;
            powerReadIdx = (powerReadIdx + 1) % numChannels;
            long now = System.nanoTime();

            if (ch < NUM_MOTOR_CH) {
                if (powerMotors[ch] == null) continue;
                double a = powerMotors[ch].getCurrent(CurrentUnit.AMPS);
                if (motorLastNs[ch] != 0) {
                    double hours = (now - motorLastNs[ch]) / 3.6e12;   // ns -> hours
                    motorMah[ch] += a * hours * 1000.0;
                }
                motorAmps[ch] = a;
                motorLastNs[ch] = now;
                return;
            } else {
                if (hubs == null || hubs.isEmpty()) continue;
                double a = 0.0;
                for (LynxModule hub : hubs) a += hub.getCurrent(CurrentUnit.AMPS);
                if (hubLastNs != 0) {
                    double hours = (now - hubLastNs) / 3.6e12;
                    hubMah += a * hours * 1000.0;
                }
                hubAmps = a;
                hubLastNs = now;
                return;
            }
        }
    }

    private void showPowerTelemetry() {
        double driveA = 0, driveMah = 0, motorsA = 0, motorsMah = 0;
        for (int ch = 0; ch < NUM_MOTOR_CH; ch++) {
            if (powerMotors[ch] == null) continue;
            motorsA   += motorAmps[ch];
            motorsMah += motorMah[ch];
            if (ch <= CH_BR) { driveA += motorAmps[ch]; driveMah += motorMah[ch]; }
        }
        // "Other" = everything that isn't a motor: servos, Limelight, the hubs themselves
        double otherA   = Math.max(0.0, hubAmps - motorsA);
        double otherMah = Math.max(0.0, hubMah  - motorsMah);
        double watts = hubAmps * batteryVolts;

        telemetry.addLine("== POWER (now | used since PLAY) ==");
        telemetry.addData("Total", "%.1f A (%.0f W) | %.0f mAh = %.0f%% of battery",
                hubAmps, watts, hubMah, hubMah / BATTERY_CAPACITY_MAH * 100.0);
        telemetry.addData("Drive", "%.1f A | %.0f mAh  [FL %.1f FR %.1f BL %.1f BR %.1f]",
                driveA, driveMah,
                motorAmps[CH_FL], motorAmps[CH_FR], motorAmps[CH_BL], motorAmps[CH_BR]);
        addPowerLine("FW Left",  CH_FW_L);
        addPowerLine("FW Right", CH_FW_R);
        addPowerLine("Intake",   CH_INTAKE);
        addPowerLine("Feeder",   CH_FEEDER);
        telemetry.addData("Other", "%.1f A | %.0f mAh  (servos, Limelight, hubs)", otherA, otherMah);
    }

    private void addPowerLine(String label, int ch) {
        if (powerMotors[ch] == null) {
            telemetry.addData(label, "not plugged in");
        } else {
            telemetry.addData(label, "%.1f A | %.0f mAh", motorAmps[ch], motorMah[ch]);
        }
    }

    // Helper: get the DcMotorEx version of a motor (for current readings)
    private DcMotorEx asEx(DcMotor m) {
        return (m instanceof DcMotorEx) ? (DcMotorEx) m : null;
    }

    // -------------------------------------------------
    // Helper: which blue CELL a tag belongs to
    // 0 = audience CELL, 1 = far CELL, -1 = not a blue CELL tag
    // -------------------------------------------------
    private int blueCellForTag(int id) {
        if (id >= AUDIENCE_CELL_FIRST_ID && id <= AUDIENCE_CELL_LAST_ID) return 0;
        if (id >= FAR_CELL_FIRST_ID      && id <= FAR_CELL_LAST_ID)      return 1;
        return -1;
    }

    // -------------------------------------------------
    // Helper: safe motor fetch (DcMotor)
    // -------------------------------------------------
    private DcMotor getMotor(String name) {
        try {
            return hardwareMap.get(DcMotor.class, name);
        } catch (Exception e) {
            return null;
        }
    }

    // -------------------------------------------------
    // Helper: safe motor fetch as DcMotorEx
    // -------------------------------------------------
    private DcMotorEx getMotorEx(String name) {
        try {
            return hardwareMap.get(DcMotorEx.class, name);
        } catch (Exception e) {
            return null;
        }
    }

    // -------------------------------------------------
    // Helper: report which motors are missing (only show if missing)
    // -------------------------------------------------
    private void reportHardwareStatus() {
        boolean anyMissing = false;
        StringBuilder missing = new StringBuilder();

        if (!hasFrontLeft) { missing.append("frontLeft "); anyMissing = true; }
        if (!hasFrontRight) { missing.append("frontRight "); anyMissing = true; }
        if (!hasBackLeft) { missing.append("backLeft "); anyMissing = true; }
        if (!hasBackRight) { missing.append("backRight "); anyMissing = true; }
        if (!hasIntake) { missing.append("intake "); anyMissing = true; }
//        if (!hasFeederMotor) { missing.append("feederMotor "); anyMissing = true; }        if (!hasFlywheel) { missing.append("flywheel "); anyMissing = true; }
        if (!hasFlywheel2) { missing.append("flywheel2 "); anyMissing = true; }
        if (!hasArmServo) { missing.append("armServo "); anyMissing = true; }
        if (!hasFeederServoLeft) { missing.append("feederServoLeft "); anyMissing = true; }
//        if (!hasFeederServoRight) { missing.append("feederServoRight "); anyMissing = true; }

        if (anyMissing) {
            telemetry.addLine("== ⚠️ HARDWARE MISSING ==");
            telemetry.addData("Missing", missing.toString());
        }
    }

    // -------------------------------------------------
    // -------------------------------------------------
    // Math helpers for flywheel RPM <-> ticks/sec
    // -------------------------------------------------
    private double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        double ticksPerMinute = rpm * ticksPerRev;
        return ticksPerMinute / 60.0;
    }

    private double ticksPerSecToRPM(double ticksPerSec, double ticksPerRev) {
        double ticksPerMin = ticksPerSec * 60.0;
        return ticksPerMin / ticksPerRev;
    }
    // -------------------------------------------------
// Helper: convert servo position (0–1) to degrees
// -------------------------------------------------
    private double servoPosToDeg(double pos) {
        pos = Math.max(SERVO_MIN, Math.min(SERVO_MAX, pos));
        double t = (pos - SERVO_MIN) / (SERVO_MAX - SERVO_MIN);
        return ARM_MIN_DEG + t * (ARM_MAX_DEG - ARM_MIN_DEG);
    }

    // -------------------------------------------------
// Helper: convert degrees to servo position (0–1)
// -------------------------------------------------
    private double degToServoPos(double degrees) {
        // normalize 0..1 in angle space
        double t = (degrees - ARM_MIN_DEG) / (ARM_MAX_DEG - ARM_MIN_DEG);
        t = Math.max(0.0, Math.min(1.0, t));   // clamp
        // map into [SERVO_MIN, SERVO_MAX]
        return SERVO_MIN + t * (SERVO_MAX - SERVO_MIN);
    }

    // -------------------------------------------------
    // Helper: Calculate arm angle based on distance to target
    // Uses linear interpolation between near and far distances
    // -------------------------------------------------
    private double calculateArmAngle(double distance) {
        // Clamp distance to valid range
        if (distance <= ARM_DIST_NEAR_IN) {
            return ARM_DEG_NEAR;
        }
        if (distance >= ARM_DIST_FAR_IN) {
            return ARM_DEG_FAR;
        }

        // Linear interpolation between near and far
        double t = (distance - ARM_DIST_NEAR_IN) / (ARM_DIST_FAR_IN - ARM_DIST_NEAR_IN);
        return ARM_DEG_NEAR + t * (ARM_DEG_FAR - ARM_DEG_NEAR);
    }

    // -------------------------------------------------
    // INIT_LOOP — runs after INIT until PLAY. Point the robot at the blue HIVE
    // and it will try exposures until it finds the tags.
    // (Robot stays still — only the camera setting changes.)
    // -------------------------------------------------
    @Override
    public void init_loop() {
        readLimelight();
        updateExposureScan(true);
        telemetry.addLine("Point the camera at the blue HIVE to auto-set exposure");
        addExposureTelemetry();
        if (webcamTagDetected) {
            telemetry.addData("Blue HIVE", "FOUND %s CELL | %d/4 tags (%s) | %.0f\"",
                    CELL_NAMES[upCell], clusterTagCount, clusterTagIds, webcamDistance);
        } else {
            telemetry.addData("Blue HIVE", "not found yet (tags in view: %d %s)", llTagCount, llTagIds);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        // Start flywheels ramping up immediately when match starts
        // This is like "medium mode" - flywheel spins up as soon as you press PLAY
        // Default target: 2400 RPM (can be changed via presets or auto-aim)
        if (hasFlywheel) {
            double targetTPS = rpmToTicksPerSec(FLYWHEEL_TARGET_RPM, FLYWHEEL_TPR);
            flywheel.setVelocity(targetTPS);
        }
        if (hasFlywheel2) {
            double targetTPS = rpmToTicksPerSec(FLYWHEEL_TARGET_RPM, FLYWHEEL_TPR);
            flywheel2.setVelocity(targetTPS);
        }
    }

    @Override
    public void stop() {
        // Stop all powered devices explicitly on OpMode end

        // Flywheels — FLOAT mode means they keep spinning without this
        if (hasFlywheel)  flywheel.setVelocity(0);
        if (hasFlywheel2) flywheel2.setVelocity(0);

        // Feeder servos — CRServos hold last power without this
        if (hasFeederServoLeft)  feederServoLeft.setPower(0);
        if (hasFeederServoRight) feederServoRight.setPower(0);

        // Intake
        if (hasIntake) intake.setPower(0);

        // Stop Limelight
        if(limelight != null) {
            limelight.stop();
        }
    }
}
