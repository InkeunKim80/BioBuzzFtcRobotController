package org.firstinspires.ftc.teamcode.mechanisms;

/**
 * Releases balls one at a time and waits for the shooter to recover before the next one.
 *
 * It does not touch hardware: update() returns whether the gate should be OPEN right now.
 * Hook that boolean up to your gate servo / feeder.
 *
 * Sequence for each ball:
 *   WAIT_READY  -> wait until the shooter is ready (RPM back inside the band)
 *   OPEN        -> open the gate for OPEN_SEC (long enough for ONE ball to pass)
 *   WAIT_LAUNCH -> gate closed; wait until the RPM dip is seen (ball launched),
 *                  or LAUNCH_TIMEOUT_SEC at most
 *   then back to WAIT_READY for the next ball.
 *
 * Usage (every loop):
 *   boolean open = seq.update(
 *           shooter.isReady(),
 *           shooter.isRecovering1() || shooter.isRecovering2(),
 *           timer.seconds());
 *   gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
 *
 * Start a burst with seq.start(4, timer.seconds()); stop it with seq.stop().
 */
public class FeedSequencer {

    private enum Phase { IDLE, WAIT_READY, OPEN, WAIT_LAUNCH }

    // Tunables
    public static double OPEN_SEC = 0.15;            // gate open time: should pass exactly one ball
    public static double LAUNCH_TIMEOUT_SEC = 0.6;   // max wait for the dip after closing the gate
    public static double MIN_GAP_SEC = 0.10;         // minimum time between gate openings

    private Phase phase = Phase.IDLE;
    private int remaining = 0;
    private double phaseStart = 0;
    private double lastCloseSec = -1e9;

    public void start(int balls, double nowSec) {
        remaining = Math.max(0, balls);
        phase = remaining > 0 ? Phase.WAIT_READY : Phase.IDLE;
        phaseStart = nowSec;
    }

    public void stop() {
        remaining = 0;
        phase = Phase.IDLE;
    }

    public boolean isActive() {
        return phase != Phase.IDLE;
    }

    public int getRemaining() {
        return remaining;
    }

    public String getPhaseName() {
        return phase.name();
    }

    /**
     * @param ready        shooter.isReady()
     * @param dipDetected  a motor is currently below the band after a shot
     * @param nowSec       current time in seconds
     * @return true if the gate should be open
     */
    public boolean update(boolean ready, boolean dipDetected, double nowSec) {
        switch (phase) {
            case IDLE:
                return false;

            case WAIT_READY:
                if (remaining <= 0) {
                    phase = Phase.IDLE;
                    return false;
                }
                if (ready && (nowSec - lastCloseSec) >= MIN_GAP_SEC) {
                    phase = Phase.OPEN;
                    phaseStart = nowSec;
                    return true;
                }
                return false;

            case OPEN:
                if (nowSec - phaseStart >= OPEN_SEC) {
                    phase = Phase.WAIT_LAUNCH;
                    phaseStart = nowSec;
                    lastCloseSec = nowSec;
                    return false;
                }
                return true;

            case WAIT_LAUNCH:
                if (dipDetected || (nowSec - phaseStart) >= LAUNCH_TIMEOUT_SEC) {
                    remaining--;
                    phase = Phase.WAIT_READY;
                }
                return false;

            default:
                return false;
        }
    }
}
