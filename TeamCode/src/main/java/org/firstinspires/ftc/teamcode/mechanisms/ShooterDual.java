package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.units.Units.Degrees;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import org.firstinspires.ftc.teamcode.hardware.MotorConstants;

public class ShooterDual implements Mechanism {
    private final NextMotor shootMotor1 = new NextMotor(
            "shootMotor1",
            Degrees.of(360.0 / MotorConstants.GoBILDA.RPM_6000_COUNTS_PER_REV)
    );
    private final NextMotor shootMotor2 = new NextMotor(
            "shootMotor2",
            Degrees.of(360.0 / MotorConstants.GoBILDA.RPM_6000_COUNTS_PER_REV)
    );
    private ShooterState shooterState = ShooterState.OFF;

    // Target RPM per motor: index 0 = shootMotor1, index 1 = shootMotor2
    private final double[] targetRpm = {1750, 1950};

    // Filtered (low-pass) RPM per motor, updated every periodic() regardless of state
    private final double[] filteredRpm = new double[2];

    // Integral term stored directly in power units (already multiplied by ki and dt)
    private final double[] integralPower = new double[2];

    private final long startNanos = System.nanoTime();
    private long lastNanos = startNanos;

    public enum ShooterState {
        FORWARD,
        REVERSE,
        OFF
    }

    private static final double OFF_POWER = 0.0;
    private static final double RPM_STEP = 100.0;

    // Feedforward per motor: power = kS[i] + kV[i] * targetRpm[i]
    // Measured with MotorTest (open-loop sweep, linear fit).
    // index 0 = shootMotor1, index 1 = shootMotor2
    private final double[] kS = {0.0909, 0.0803};
    private final double[] kV = {0.000152, 0.000156};   // power per RPM

    // Feedback (PI) on RPM error, per motor (from ShooterAutoTune, tauC = 0.15 s)
    // index 0 = shootMotor1, index 1 = shootMotor2
    private final double[] kp = {0.0022, 0.0007};   // power per RPM
    private final double[] ki = {0.0033, 0.0008};   // power per (RPM * second)

    // Integrate only when |error| is within this band (prevents windup during spin-up)
    private static final double I_ZONE_RPM = 300.0;
    // Maximum contribution of the integral term, in power units
    private static final double MAX_I_POWER = 0.15;
    // Low-pass filter coefficient for RPM (0..1, higher = less smoothing)
    private static final double RPM_ALPHA = 0.4;
    // Ignore absurd dt values (loop hiccups)
    private static final double MAX_DT = 0.1;

    // ---------------------------------------------------------------------------------
    // Ready gate + per-shot statistics
    // ---------------------------------------------------------------------------------
    // "Ready" = RPM within +-READY_BAND of the target for at least READY_HOLD_SEC.
    private static final double READY_BAND = 0.03;
    private static final double READY_HOLD_SEC = 0.10;
    // A shot is detected when RPM falls more than DIP_THRESHOLD below the target
    // (after the motor was ready). Recovery ends when RPM is back inside READY_BAND.
    private static final double DIP_THRESHOLD = 0.05;
    private static final int LOG_SIZE = 6;

    private final double[] inBandSince = {-1, -1};
    private final boolean[] ready = new boolean[2];
    private final boolean[] armed = new boolean[2];
    private final boolean[] recovering = new boolean[2];
    private final double[] dipStart = new double[2];
    private final double[] dipMinRpm = new double[2];

    private final int[] shotCount = new int[2];
    private final double[] lastMinRpm = new double[2];
    private final double[] lastRecoverySec = new double[2];
    private final double[] maxRecoverySec = new double[2];
    private final double[][] logMinRpm = new double[2][LOG_SIZE];
    private final double[][] logRecoverySec = new double[2][LOG_SIZE];

    public ShooterDual() {
        shootMotor1.setDirection(NextMotor.Direction.REVERSE);
        shootMotor2.setDirection(NextMotor.Direction.FORWARD);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private void resetIntegral() {
        integralPower[0] = 0;
        integralPower[1] = 0;
    }

    private void clearTracking(int i) {
        inBandSince[i] = -1;
        ready[i] = false;
        armed[i] = false;
        recovering[i] = false;
    }

    public Command setState(ShooterState shooterState) {
        return instant(() -> {
            this.shooterState = shooterState;
            resetIntegral();
            clearTracking(0);
            clearTracking(1);
        });
    }

    public Command forward() {
        return setState(ShooterState.FORWARD);
    }

    public Command reverse() {
        return setState(ShooterState.REVERSE);
    }

    public Command off() {
        return setState(ShooterState.OFF);
    }

    public ShooterState getState() {
        return shooterState;
    }

    // Raw RPM from the encoder (signed)
    public double getRPM1() {
        return shootMotor1.getEncoderVelocity().into(RotationsPerMinute);
    }

    public double getRPM2() {
        return shootMotor2.getEncoderVelocity().into(RotationsPerMinute);
    }

    // Filtered absolute RPM used by the controller
    public double getFilteredRpm1() {
        return filteredRpm[0];
    }

    public double getFilteredRpm2() {
        return filteredRpm[1];
    }

    public double getPower1() {
        return shootMotor1.getThrottle();
    }

    public double getPower2() {
        return shootMotor2.getThrottle();
    }

    // Set both motors to the same target RPM.
    public void setTargetRpm(double rpm) {
        setTargetRpm1(rpm);
        setTargetRpm2(rpm);
    }

    public void setTargetRpm1(double rpm) {
        targetRpm[0] = Math.abs(rpm);
        integralPower[0] = 0;
        clearTracking(0);
    }

    public void setTargetRpm2(double rpm) {
        targetRpm[1] = Math.abs(rpm);
        integralPower[1] = 0;
        clearTracking(1);
    }

    // Target RPM of motor 1 (kept for existing callers such as LED / telemetry).
    public double getTargetRpm() {
        return targetRpm[0];
    }

    public double getTargetRpm1() {
        return targetRpm[0];
    }

    public double getTargetRpm2() {
        return targetRpm[1];
    }

    // Both motors
    public Command increaseTargetRpm() {
        return instant(() -> {
            setTargetRpm1(getTargetRpm1() + RPM_STEP);
            setTargetRpm2(getTargetRpm2() + RPM_STEP);
        });
    }

    public Command decreaseTargetRpm() {
        return instant(() -> {
            setTargetRpm1(Math.max(0.0, getTargetRpm1() - RPM_STEP));
            setTargetRpm2(Math.max(0.0, getTargetRpm2() - RPM_STEP));
        });
    }

    // Motor 1 only
    public Command increaseTargetRpm1() {
        return instant(() -> setTargetRpm1(getTargetRpm1() + RPM_STEP));
    }

    public Command decreaseTargetRpm1() {
        return instant(() -> setTargetRpm1(Math.max(0.0, getTargetRpm1() - RPM_STEP)));
    }

    // Motor 2 only
    public Command increaseTargetRpm2() {
        return instant(() -> setTargetRpm2(getTargetRpm2() + RPM_STEP));
    }

    public Command decreaseTargetRpm2() {
        return instant(() -> setTargetRpm2(Math.max(0.0, getTargetRpm2() - RPM_STEP)));
    }

    // Gains (for live tuning)
    // setKp / setKi set the same value on both motors; getKp / getKi return motor 1's value.
    public void setKp(double value) {
        kp[0] = value;
        kp[1] = value;
        resetIntegral();
    }

    public double getKp() {
        return kp[0];
    }

    public void setKi(double value) {
        ki[0] = value;
        ki[1] = value;
        resetIntegral();
    }

    public double getKi() {
        return ki[0];
    }

    // Per-motor PI gains
    public void setKp1(double value) {
        kp[0] = value;
        integralPower[0] = 0;
    }

    public void setKp2(double value) {
        kp[1] = value;
        integralPower[1] = 0;
    }

    public void setKi1(double value) {
        ki[0] = value;
        integralPower[0] = 0;
    }

    public void setKi2(double value) {
        ki[1] = value;
        integralPower[1] = 0;
    }

    public double getKp1() {
        return kp[0];
    }

    public double getKp2() {
        return kp[1];
    }

    public double getKi1() {
        return ki[0];
    }

    public double getKi2() {
        return ki[1];
    }

    // Per-motor feedforward constants
    public void setKs1(double value) {
        kS[0] = value;
    }

    public void setKs2(double value) {
        kS[1] = value;
    }

    public void setKv1(double value) {
        kV[0] = value;
    }

    public void setKv2(double value) {
        kV[1] = value;
    }

    public double getKs1() {
        return kS[0];
    }

    public double getKs2() {
        return kS[1];
    }

    public double getKv1() {
        return kV[0];
    }

    public double getKv2() {
        return kV[1];
    }

    // Set the same kS / kV on both motors
    public void setKs(double value) {
        kS[0] = value;
        kS[1] = value;
    }

    public void setKv(double value) {
        kV[0] = value;
        kV[1] = value;
    }

    // ---------------------------------------------------------------------------------
    // Ready gate
    // ---------------------------------------------------------------------------------

    /**
     * True when the shooter is running and BOTH motors have been inside
     * +-3% of their target RPM for at least 0.1 s. Use this to gate the feeder.
     */
    public boolean isReady() {
        return shooterState != ShooterState.OFF && ready[0] && ready[1];
    }

    public boolean isReady1() {
        return shooterState != ShooterState.OFF && ready[0];
    }

    public boolean isReady2() {
        return shooterState != ShooterState.OFF && ready[1];
    }

    /** True while a motor is below the band after a shot and has not recovered yet. */
    public boolean isRecovering1() {
        return recovering[0];
    }

    public boolean isRecovering2() {
        return recovering[1];
    }

    // ---------------------------------------------------------------------------------
    // Per-shot statistics (for telemetry)
    // ---------------------------------------------------------------------------------
    public int getShotCount1() {
        return shotCount[0];
    }

    public int getShotCount2() {
        return shotCount[1];
    }

    /** Lowest filtered RPM during the most recent shot. */
    public double getLastMinRpm1() {
        return lastMinRpm[0];
    }

    public double getLastMinRpm2() {
        return lastMinRpm[1];
    }

    /** Time from the dip threshold crossing until back inside +-3% of the target. */
    public double getLastRecoverySec1() {
        return lastRecoverySec[0];
    }

    public double getLastRecoverySec2() {
        return lastRecoverySec[1];
    }

    public double getMaxRecoverySec1() {
        return maxRecoverySec[0];
    }

    public double getMaxRecoverySec2() {
        return maxRecoverySec[1];
    }

    /** Last few shots per motor as text: "minRpm(recoverySec) ...", oldest first. */
    public String shotLog(int motorIndex) {
        int m = motorIndex;
        int n = Math.min(shotCount[m], LOG_SIZE);
        if (n == 0) return "-";
        StringBuilder sb = new StringBuilder();
        for (int k = 0; k < n; k++) {
            int idx = (shotCount[m] - n + k) % LOG_SIZE;
            if (k > 0) sb.append("  ");
            sb.append(String.format("%.0f(%.2fs)", logMinRpm[m][idx], logRecoverySec[m][idx]));
        }
        return sb.toString();
    }

    public void resetShotStats() {
        for (int i = 0; i < 2; i++) {
            shotCount[i] = 0;
            lastMinRpm[i] = 0;
            lastRecoverySec[i] = 0;
            maxRecoverySec[i] = 0;
        }
    }

    // ---------------------------------------------------------------------------------
    // Internals
    // ---------------------------------------------------------------------------------
    private void updateFilteredRpm() {
        filteredRpm[0] += RPM_ALPHA * (Math.abs(getRPM1()) - filteredRpm[0]);
        filteredRpm[1] += RPM_ALPHA * (Math.abs(getRPM2()) - filteredRpm[1]);
    }

    private void updateShotTracking(double nowSec) {
        boolean active = shooterState != ShooterState.OFF;
        for (int i = 0; i < 2; i++) {
            double target = targetRpm[i];
            if (!active || target <= 0.0) {
                clearTracking(i);
                continue;
            }

            double rpm = filteredRpm[i];
            boolean inBand = Math.abs(target - rpm) <= READY_BAND * target;

            // Ready: inside the band for at least READY_HOLD_SEC
            if (inBand) {
                if (inBandSince[i] < 0) inBandSince[i] = nowSec;
                ready[i] = (nowSec - inBandSince[i]) >= READY_HOLD_SEC;
            } else {
                inBandSince[i] = -1;
                ready[i] = false;
            }

            if (recovering[i]) {
                dipMinRpm[i] = Math.min(dipMinRpm[i], rpm);
                if (inBand) {
                    double recovery = nowSec - dipStart[i];
                    int idx = shotCount[i] % LOG_SIZE;
                    logMinRpm[i][idx] = dipMinRpm[i];
                    logRecoverySec[i][idx] = recovery;
                    shotCount[i]++;
                    lastMinRpm[i] = dipMinRpm[i];
                    lastRecoverySec[i] = recovery;
                    maxRecoverySec[i] = Math.max(maxRecoverySec[i], recovery);
                    recovering[i] = false;
                }
            } else if (armed[i]) {
                if (rpm < target * (1.0 - DIP_THRESHOLD)) {
                    recovering[i] = true;
                    dipStart[i] = nowSec;
                    dipMinRpm[i] = rpm;
                }
            } else if (ready[i]) {
                // First time at speed after start-up / target change: ignore spin-up
                armed[i] = true;
            }
        }
    }

    // Returns throttle in [0, 1]; the sign (direction) is applied by the caller.
    private double rpmThrottle(int motorIndex, double dt) {
        double target = targetRpm[motorIndex];
        if (target <= 0.0) {
            integralPower[motorIndex] = 0;
            return 0.0;
        }

        double error = target - filteredRpm[motorIndex];

        if (Math.abs(error) < I_ZONE_RPM) {
            integralPower[motorIndex] = clamp(
                    integralPower[motorIndex] + ki[motorIndex] * error * dt,
                    -MAX_I_POWER, MAX_I_POWER);
        }

        double feedforward = kS[motorIndex] + kV[motorIndex] * target;
        double throttle = feedforward + kp[motorIndex] * error + integralPower[motorIndex];
        return clamp(throttle, 0.0, 1.0);
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = Math.min((now - lastNanos) * 1e-9, MAX_DT);
        lastNanos = now;
        double nowSec = (now - startNanos) * 1e-9;

        updateFilteredRpm();
        updateShotTracking(nowSec);

        switch (shooterState) {
            case FORWARD:
                shootMotor1.setThrottle(rpmThrottle(0, dt));
                shootMotor2.setThrottle(rpmThrottle(1, dt));
                break;
            case REVERSE:
                shootMotor1.setThrottle(-rpmThrottle(0, dt));
                shootMotor2.setThrottle(-rpmThrottle(1, dt));
                break;
            case OFF:
                shootMotor1.setThrottle(OFF_POWER);
                shootMotor2.setThrottle(OFF_POWER);
                break;
        }
    }
}