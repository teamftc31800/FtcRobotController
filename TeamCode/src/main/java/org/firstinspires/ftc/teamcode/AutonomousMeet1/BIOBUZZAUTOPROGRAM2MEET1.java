package org.firstinspires.ftc.teamcode.AutonomousMeet1;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "BIOBUZZAUTOPROGRAM2MEET1 ", group = "BioBuzz")
public class BIOBUZZAUTOPROGRAM2MEET1 extends OpMode {

    // ---------- TUNE THESE ----------
    private static final double FLYWHEEL_RPM      = 2400.0;
    private static final double FLYWHEEL_TOL_RPM  = 100.0;
    private static final double SPINUP_TIMEOUT_S  = 3.0;
    private static final double FEED_TIME_S       = 4.0;
    private static final double INTAKE_TIME_S     = 4.0;    // spec: 3-4 seconds
    private static final double FEEDER_POWER      = 1.0;    // same direction as teleop now
    private static final double FEEDER2_POWER     = -1.0;   // 2nd feeder (only if it exists)
    private static final double INTAKE_POWER      = -1.0;
    private static final double MOVE_INCHES       = 4.0;
    private static final double MOVE_POWER        = 0.3;    // slow = accurate
    private static final double MOVE_TIMEOUT_S    = 3.0;

    // Drive encoder math (goBILDA 5203 312 RPM + 104 mm mecanum wheels — CONFIRM)
    private static final double DRIVE_TICKS_PER_REV = 537.7;
    private static final double WHEEL_DIAMETER_IN   = 4.094;
    private static final double TICKS_PER_INCH = DRIVE_TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);

    // Flywheel constants copied from TeamBotTeleop_Blue
    private static final double FLYWHEEL_TPR = 28.0;
    private static final double FLYWHEEL_P = 20.9, FLYWHEEL_I = 0.0, FLYWHEEL_D = 0.0, FLYWHEEL_F = 13.8;

    // ---------- HARDWARE ----------
    private DcMotorEx flywheel, flywheel2;
    private CRServo feeder, feeder2;            // feeder2 is optional
    private DcMotor intake;
    private DcMotor frontLeft, frontRight, backLeft, backRight;

    // ---------- STEPS ----------
    private enum Step { SPIN_UP, FEED_1, INTAKE, FEED_2, MOVE_FORWARD, DONE }
    private Step step;
    private final ElapsedTime stepTimer = new ElapsedTime();

    @Override
    public void init() {
        // Launchers (directions match TeamBotTeleop_Blue)
        flywheel  = setupFlywheel("launcher_right", DcMotor.Direction.REVERSE);
        flywheel2 = setupFlywheel("launcher_left",  DcMotor.Direction.FORWARD);

        // Feeder(s): "feeder" required, "feeder2" used only if it's in the config
        feeder = hardwareMap.get(CRServo.class, "feeder");
        try {
            feeder2 = hardwareMap.get(CRServo.class, "feeder2");
        } catch (Exception e) {
            feeder2 = null;
        }
        setFeeders(false);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setPower(0);

        // Drive motors (directions match TeamBotTeleop_Blue)
        frontLeft  = setupDrive("left_front_drive",  DcMotor.Direction.REVERSE);
        backLeft   = setupDrive("left_back_drive",   DcMotor.Direction.REVERSE);
        frontRight = setupDrive("right_front_drive", DcMotor.Direction.FORWARD);
        backRight  = setupDrive("right_back_drive",  DcMotor.Direction.FORWARD);

        telemetry.addLine("BioBuzzAuto ready");
        telemetry.addData("Feeders", feeder2 == null ? "1 (feeder)" : "2 (feeder + feeder2)");
        telemetry.update();
    }

    @Override
    public void start() {
        setStep(Step.SPIN_UP);
    }

    @Override
    public void loop() {
        double rpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TPR;

        switch (step) {
            case SPIN_UP: // 1. Start flywheel, wait until at speed
                setFlywheelRPM(FLYWHEEL_RPM);
                if (Math.abs(rpm - FLYWHEEL_RPM) <= FLYWHEEL_TOL_RPM
                        || stepTimer.seconds() > SPINUP_TIMEOUT_S) {
                    setStep(Step.FEED_1);
                }
                break;

            case FEED_1: // 2. Run feeder(s)
                setFeeders(true);
                if (stepTimer.seconds() > FEED_TIME_S) {
                    setFeeders(false);
                    setStep(Step.INTAKE);
                }
                break;

            case INTAKE: // 3. Run intake 3-4 s
                intake.setPower(INTAKE_POWER);
                if (stepTimer.seconds() > INTAKE_TIME_S) {
                    intake.setPower(0);
                    setStep(Step.FEED_2);
                }
                break;

            case FEED_2: // 4. Run feeder(s) again
                setFeeders(true);
                if (stepTimer.seconds() > FEED_TIME_S) {
                    setFeeders(false);
                    setFlywheelRPM(0);
                    startDriveForward(MOVE_INCHES);
                    setStep(Step.MOVE_FORWARD);
                }
                break;

            case MOVE_FORWARD: // 5. Move forward using drive encoders
                if (!driveBusy() || stepTimer.seconds() > MOVE_TIMEOUT_S) {
                    stopDrive();
                    setStep(Step.DONE);
                }
                break;

            case DONE:
                stopAll();
                break;
        }

        telemetry.addData("Step", step);
        telemetry.addData("Step time", "%.1f s", stepTimer.seconds());
        telemetry.addData("Flywheel", "%.0f / %.0f RPM", rpm, FLYWHEEL_RPM);
        telemetry.addData("FL encoder", frontLeft.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopAll();
    }

    // ---------- HELPERS ----------
    private void setStep(Step next) {
        step = next;
        stepTimer.reset();
    }

    private DcMotorEx setupFlywheel(String name, DcMotor.Direction dir) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setDirection(dir);
        m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
        return m;
    }

    private DcMotor setupDrive(String name, DcMotor.Direction dir) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return m;
    }

    private void setFlywheelRPM(double rpm) {
        double tps = rpm * FLYWHEEL_TPR / 60.0;
        flywheel.setVelocity(tps);
        flywheel2.setVelocity(tps);
    }

    private void setFeeders(boolean on) {
        feeder.setPower(on ? FEEDER_POWER : 0);
        if (feeder2 != null) feeder2.setPower(on ? FEEDER2_POWER : 0);
    }

    private void startDriveForward(double inches) {
        int ticks = (int) Math.round(inches * TICKS_PER_INCH);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setTargetPosition(m.getCurrentPosition() + ticks);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(MOVE_POWER);
        }
    }

    private boolean driveBusy() {
        return frontLeft.isBusy() && frontRight.isBusy() && backLeft.isBusy() && backRight.isBusy();
    }

    private void stopDrive() {
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private void stopAll() {
        setFlywheelRPM(0);
        setFeeders(false);
        intake.setPower(0);
        stopDrive();
    }
}