package org.firstinspires.ftc.teamcode.mech;   // <-- change to match your TeleOp's package line

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Takes Limelight snapshots automatically, only while the robot is driving.
 *
 * It does NOT need encoders or an IMU. It watches the power your code sends to the
 * drive motors: while any drive motor has power, it adds up "drive time", and takes a
 * snapshot each time enough drive time has built up. When every drive motor is at 0
 * power (robot sitting still), nothing is captured.
 *
 * Usage in a TeleOp:
 *   init():  snaps = new SnapshotCollector(limelight, "LM2", leftFront, rightFront, leftRear, rightRear);
 *   loop():  snaps.update();   // AFTER your drive code has set the motor powers
 */
public class SnapshotCollector {

    // ---- Tuning ----------------------------------------------------------------
    /**
     * Seconds of full-power driving between snapshots. Half power counts half as fast.
     * 0.15 s at full power is roughly 8-10 inches on a typical goBILDA drivetrain.
     * Raise it for fewer pictures, lower it for more.
     */
    public static double DRIVE_S   = 0.15;
    public static double STILL_POWER = 0.05; // powers below this count as "not moving"
    public static double MIN_GAP_S = 0.3;    // never faster than this
    public static int    MAX_SNAPS = 300;    // cap per OpMode run

    /** Set false to stop capturing (for example, in official matches). */
    public boolean enabled = true;

    // ---- State -----------------------------------------------------------------
    private final Limelight3A limelight;
    private final DcMotor[] wheels;
    private final String prefix;
    private final ElapsedTime sinceSnap = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double driveAmount = 0;   // built-up drive time since the last snapshot
    private double lastPower = 0;
    private int count = 0;
    private String lastTry = "not tried yet";

    /**
     * @param limelight the started Limelight3A
     * @param prefix    name prefix for this session, e.g. venue + date ("LM2_1206")
     * @param wheels    the drive motors
     */
    public SnapshotCollector(Limelight3A limelight, String prefix, DcMotor... wheels) {
        this.limelight = limelight;
        this.prefix = prefix;
        this.wheels = wheels;
    }

    /** Call once per loop, after your drive code has set the motor powers. */
    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 0.25) dt = 0.25;   // ignore the long gap before the first loop

        if (!enabled) { lastTry = "disabled"; return; }
        if (count >= MAX_SNAPS) { lastTry = "MAX_SNAPS reached"; return; }

        // How hard is the robot being driven right now? (covers forward, strafe and turn)
        lastPower = 0;
        for (DcMotor w : wheels) lastPower = Math.max(lastPower, Math.abs(w.getPower()));

        if (lastPower < STILL_POWER) return;          // sitting still: no pictures
        driveAmount += dt * lastPower;

        if (driveAmount >= DRIVE_S && sinceSnap.seconds() >= MIN_GAP_S) {
            String name = String.format(Locale.US, "%s_%03d", prefix, count);
            if (limelight.captureSnapshot(name)) {
                count++;
                lastTry = "saved " + name;
                driveAmount = 0;
                sinceSnap.reset();
            } else {
                lastTry = "FAILED " + name + " (Limelight said no)";
            }
        }
    }

    /** Old call style still works; the heading is no longer needed. */
    public void update(double ignoredYaw) {
        update();
    }

    /** Number of snapshots taken this run. */
    public int getCount() { return count; }

    /** Biggest drive-motor power this loop (0 to 1). Should be above 0 while driving. */
    public double getDrivePower() { return lastPower; }

    /** Drive time built up toward the next snapshot (snapshot fires at DRIVE_S). */
    public double getDriveAmount() { return driveAmount; }

    /** What happened on the last capture attempt. */
    public String getLastTry() { return lastTry; }
}