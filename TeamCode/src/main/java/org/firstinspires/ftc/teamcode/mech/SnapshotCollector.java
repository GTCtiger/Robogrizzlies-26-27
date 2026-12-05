package org.firstinspires.ftc.teamcode.mech;   // <-- change to match your TeleOp's package line

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Takes Limelight snapshots automatically, only while the robot is driving.
 *
 * It does NOT need encoders or an IMU. It watches the power your code sends to the
 * drive motors: while any drive motor has power, it adds up "drive time", and takes a
 * snapshot each time enough drive time has built up. When every drive motor is at 0
 * power (robot sitting still), nothing is captured.
 *
 * Limelight3A.captureSnapshot() is a blocking HTTP request (the Limelight saves a JPEG
 * before it answers). Running it on the OpMode thread froze the whole control loop,
 * with the drive motors stuck at their last power, which wrecked chassis aiming. So
 * captures run on a background thread, one at a time, and update() never waits.
 *
 * Usage in a TeleOp:
 *   init():  snaps = new SnapshotCollector(limelight, "LM2", leftFront, rightFront, leftRear, rightRear);
 *   loop():  snaps.update();   // AFTER your drive code has set the motor powers
 *   end:     snaps.stop();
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
    // Written by the capture thread, read by the OpMode thread.
    private volatile int count = 0;
    private volatile String lastTry = "not tried yet";

    private final AtomicBoolean captureInFlight = new AtomicBoolean(false);
    private final ExecutorService captureThread = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "SnapshotCollector");
        t.setDaemon(true);
        return t;
    });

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

        if (driveAmount >= DRIVE_S && sinceSnap.seconds() >= MIN_GAP_S
                && captureInFlight.compareAndSet(false, true)) {
            // Only one capture runs at a time, so count can't change until this one finishes.
            final String name = String.format(Locale.US, "%s_%03d", prefix, count);
            driveAmount = 0;
            sinceSnap.reset();
            lastTry = "saving " + name;
            try {
                captureThread.execute(() -> {
                    try {
                        if (limelight.captureSnapshot(name)) {
                            count++;
                            lastTry = "saved " + name;
                        } else {
                            lastTry = "FAILED " + name + " (Limelight said no)";
                        }
                    } catch (RuntimeException e) {
                        lastTry = "FAILED " + name + " (" + e.getClass().getSimpleName() + ")";
                    } finally {
                        captureInFlight.set(false);
                    }
                });
            } catch (RuntimeException e) {   // executor already stopped
                captureInFlight.set(false);
                lastTry = "stopped";
            }
        }
    }

    /** Call when the OpMode ends. A capture already in progress is left to finish. */
    public void stop() {
        enabled = false;
        captureThread.shutdown();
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