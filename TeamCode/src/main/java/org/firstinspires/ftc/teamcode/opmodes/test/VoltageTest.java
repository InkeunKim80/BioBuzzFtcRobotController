package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Battery voltage monitor.
 *
 * Purpose: see how the battery voltage behaves at rest and under shooter load.
 * kS/kV depend on battery voltage, so this helps decide whether voltage
 * compensation is needed.
 *
 * Telemetry
 *   now / min / max / avg voltage (since start)
 *   idle voltage (captured at start) and sag vs. idle
 *   shooter motor current (when running)
 *
 * Controls
 *   dpad up / dpad down : shooter power +0.05 / -0.05 (both motors)
 *   A                   : power to 0
 *   B                   : reset min / max / avg
 *   X                   : re-capture idle voltage
 */
@TeleOp(name = "Voltage Test", group = "Test")
public class VoltageTest extends LinearOpMode {

    // Same names and directions as MotorTest / ShooterDual
    private static final String MOTOR1_NAME = "shootMotor1";
    private static final String MOTOR2_NAME = "shootMotor2";
    private static final double POWER_STEP = 0.05;

    @Override
    public void runOpMode() {
        VoltageSensor battery = getBatterySensor();

        DcMotorEx motor1 = hardwareMap.get(DcMotorEx.class, MOTOR1_NAME);
        DcMotorEx motor2 = hardwareMap.get(DcMotorEx.class, MOTOR2_NAME);
        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{motor1, motor2}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("Voltage Test ready");
        telemetry.addData("voltage", "%.2f V", battery.getVoltage());
        telemetry.addLine("dpad up/down: power, A: zero, B: reset stats, X: set idle");
        telemetry.update();

        waitForStart();

        double idle = battery.getVoltage();
        double min = idle, max = idle, sum = 0;
        long count = 0;
        double power = 0.0;
        boolean prevUp = false, prevDown = false;

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !prevUp) power += POWER_STEP;
            if (gamepad1.dpad_down && !prevDown) power -= POWER_STEP;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            if (gamepad1.a) power = 0.0;
            power = Math.max(0.0, Math.min(1.0, power));

            motor1.setPower(power);
            motor2.setPower(power);

            double v = battery.getVoltage();

            if (gamepad1.b) {
                min = v;
                max = v;
                sum = 0;
                count = 0;
            }
            if (gamepad1.x) idle = v;

            min = Math.min(min, v);
            max = Math.max(max, v);
            sum += v;
            count++;

            telemetry.addData("voltage", "%.2f V", v);
            telemetry.addData("min / max", "%.2f / %.2f V", min, max);
            telemetry.addData("avg", "%.2f V", sum / count);
            telemetry.addData("idle", "%.2f V", idle);
            telemetry.addData("sag vs idle", "%.2f V", idle - v);
            telemetry.addData("power", "%.2f", power);
            telemetry.addData("current m1 / m2", "%.2f / %.2f A",
                    motor1.getCurrent(CurrentUnit.AMPS),
                    motor2.getCurrent(CurrentUnit.AMPS));
            telemetry.update();

            sleep(20);
        }

        motor1.setPower(0);
        motor2.setPower(0);
    }

    /** Returns the sensor with the lowest reading, i.e. the main battery. */
    private VoltageSensor getBatterySensor() {
        VoltageSensor best = null;
        double bestV = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 0 && v < bestV) {
                bestV = v;
                best = s;
            }
        }
        if (best == null) best = hardwareMap.voltageSensor.iterator().next();
        return best;
    }
}
