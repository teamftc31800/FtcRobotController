package org.firstinspires.ftc.teamcode.AutonomousMeet1;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.RGBIndicatorLight;

/**
 * goBILDA LED: BLUE by default, YELLOW while the Limelight sees an AprilTag.
 *
 * Usage:
 *   init():  ledDetection.init(hardwareMap, telemetry, "indicator", limelight); // share existing Limelight
 *        or  ledDetection.init(hardwareMap, telemetry, "indicator");            // starts its own Limelight
 *   loop():  ledDetection.update();
 *   stop():  ledDetection.stop();
 */
public class LEDetection {

    // Which tag IDs count. -1 / -1 = ANY AprilTag.
    // For BioBuzz blue cells only, use 38 and 45.
    private int minTagId = -1;
    private int maxTagId = -1;

    private final RGBIndicatorLight light = new RGBIndicatorLight();
    private Limelight3A limelight;
    private boolean ownsLimelight = false;   // true if this class started the Limelight
    private boolean tagSeen = false;
    private Boolean lastTagSeen = null;      // only change the LED when the state changes

    /** Use a Limelight that the OpMode already created and started. */
    public void init(HardwareMap hw, Telemetry telemetry, String lightName, Limelight3A sharedLimelight) {
        light.init(hw, telemetry, lightName);
        limelight = sharedLimelight;
        light.blue();
        lastTagSeen = false;
    }

    /** Create and start the Limelight here (for OpModes that don't already use it). */
    public void init(HardwareMap hw, Telemetry telemetry, String lightName) {
        Limelight3A ll = null;
        try {
            ll = hw.get(Limelight3A.class, "limelight");
            ll.setPollRateHz(100);
            ll.pipelineSwitch(0);   // AprilTag pipeline
            ll.start();
            ownsLimelight = true;
        } catch (Exception e) {
            telemetry.addLine("⚠️ LEDetection: Limelight not found (name: 'limelight')");
        }
        init(hw, telemetry, lightName, ll);
    }

    /** Only react to tags in this ID range, e.g. setTagRange(38, 45) for BioBuzz blue. */
    public void setTagRange(int minId, int maxId) {
        minTagId = minId;
        maxTagId = maxId;
    }

    /** Call once every loop(). */
    public void update() {
        tagSeen = false;

        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    int id = tag.getFiducialId();
                    if (minTagId < 0 || (id >= minTagId && id <= maxTagId)) {
                        tagSeen = true;
                        break;
                    }
                }
            }
        }

        if (lastTagSeen == null || tagSeen != lastTagSeen) {
            if (tagSeen) light.yellow(); else light.blue();
            lastTagSeen = tagSeen;
        }
    }

    /** True while a matching tag is visible (handy for other logic). */
    public boolean isTagSeen() {
        return tagSeen;
    }

    /** Call from the OpMode's stop(). */
    public void stop() {
        light.off();
        if (ownsLimelight && limelight != null) {
            limelight.stop();
        }
    }
}
