package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.FeedSequencer;
import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Field test for the FeedSequencer: shoots balls one at a time, waiting for the
 * shooter RPM to recover between balls, and shows the per-shot log.
 *
 * Gamepad 1
 *   X              : shooter + intake ON (same as TeleOp shoot: shooter reverse, intake reverse)
 *   Y              : shooter + intake OFF, stop feeding
 *   A              : shoot ONE ball (waits for ready, opens gate OPEN_SEC)
 *   RB             : shoot a burst of BALLS balls
 *   B              : abort feeding, close gate
 *   LB             : reset shot statistics / log
 *   dpad up / down : OPEN_SEC  +0.01 / -0.01 s
 *   dpad right/left: BALLS in a burst +1 / -1
 *
 * Gamepad 2
 *   dpad up / down : target RPM motor 2  +100 / -100
 *   (gamepad 1 dpad is used above, so motor 1 target uses gamepad 2 LB/RB)
 *   RB / LB        : target RPM motor 1  +100 / -100
 */
@NextTeleop(name = "Shooter Feed Test", group = "Tests")
public class ShooterFeedTest extends NextOpMode {
    private static final double OPEN_SEC_STEP = 0.01;
    private static final double OPEN_SEC_MIN = 0.02;
    private static final double OPEN_SEC_MAX = 1.00;

    private final Robot robot;
    private final FeedSequencer sequencer = new FeedSequencer();
    private final ElapsedTime timer = new ElapsedTime();

    private boolean gateReady = false;
    private int burstBalls = 4;

    public ShooterFeedTest(Robot robot) {
        super(robot);
        this.robot = robot;

        Scheduler.reset();
    }

    @Override
    public void disabledPeriodic() {
        if (!gateReady) {
            robot.gate.setServo(hardwareMap.get(Servo.class, "gateServo"));
            gateReady = true;
        }
        telemetry.addLine("Shooter Feed Test ready");
        telemetry.addLine("X: shooter+intake on, A: one ball, RB: burst, B: abort, Y: off");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();

        CommandGamepad gp1 = new CommandGamepad(gamepad1);
        CommandGamepad gp2 = new CommandGamepad(gamepad2);

        gp1.x().onTrue(parallel(robot.shooterDual.reverse(), robot.intake.reverse()));
        gp1.y().onTrue(instant(sequencer::stop));
        gp1.y().onTrue(parallel(robot.shooterDual.off(), robot.intake.off()));

        gp1.a().onTrue(instant(() -> sequencer.start(1, timer.seconds())));
        gp1.rightBumper().onTrue(instant(() -> sequencer.start(burstBalls, timer.seconds())));
        gp1.b().onTrue(instant(sequencer::stop));
        gp1.leftBumper().onTrue(instant(robot.shooterDual::resetShotStats));

        gp1.dpadUp().onTrue(instant(() -> FeedSequencer.OPEN_SEC =
                Math.min(OPEN_SEC_MAX, FeedSequencer.OPEN_SEC + OPEN_SEC_STEP)));
        gp1.dpadDown().onTrue(instant(() -> FeedSequencer.OPEN_SEC =
                Math.max(OPEN_SEC_MIN, FeedSequencer.OPEN_SEC - OPEN_SEC_STEP)));
        gp1.dpadRight().onTrue(instant(() -> burstBalls = Math.min(9, burstBalls + 1)));
        gp1.dpadLeft().onTrue(instant(() -> burstBalls = Math.max(1, burstBalls - 1)));

        gp2.rightBumper().onTrue(robot.shooterDual.increaseTargetRpm1());
        gp2.leftBumper().onTrue(robot.shooterDual.decreaseTargetRpm1());
        gp2.dpadUp().onTrue(robot.shooterDual.increaseTargetRpm2());
        gp2.dpadDown().onTrue(robot.shooterDual.decreaseTargetRpm2());
    }

    @Override
    public void periodic() {
        boolean open = sequencer.update(
                robot.shooterDual.isReady(),
                robot.shooterDual.isRecovering1() || robot.shooterDual.isRecovering2(),
                timer.seconds());
        robot.gate.setOpen(open);

        telemetry.addLine("--- Feeder ---");
        telemetry.addData("Phase", sequencer.getPhaseName());
        telemetry.addData("Balls remaining", sequencer.getRemaining());
        telemetry.addData("Burst size (dpad L/R)", burstBalls);
        telemetry.addData("OPEN_SEC (dpad U/D)", String.format("%.2f", FeedSequencer.OPEN_SEC));
        telemetry.addData("Gate", open ? "OPEN" : "closed");

        telemetry.addLine("--- Shooter ---");
        telemetry.addData("State", robot.shooterDual.getState());
        telemetry.addData("Ready 1 / 2", robot.shooterDual.isReady1() + " / " + robot.shooterDual.isReady2());
        telemetry.addData("RPM 1 (target)", String.format("%.0f (%.0f)",
                robot.shooterDual.getFilteredRpm1(), robot.shooterDual.getTargetRpm1()));
        telemetry.addData("RPM 2 (target)", String.format("%.0f (%.0f)",
                robot.shooterDual.getFilteredRpm2(), robot.shooterDual.getTargetRpm2()));

        telemetry.addLine("--- Shots (minRpm(recovery)) ---");
        telemetry.addData("Shots 1 / 2", robot.shooterDual.getShotCount1() + " / " + robot.shooterDual.getShotCount2());
        telemetry.addData("Log motor 1", robot.shooterDual.shotLog(0));
        telemetry.addData("Log motor 2", robot.shooterDual.shotLog(1));
        telemetry.addData("Max recovery 1 / 2", String.format("%.2fs / %.2fs",
                robot.shooterDual.getMaxRecoverySec1(), robot.shooterDual.getMaxRecoverySec2()));
        telemetry.update();
    }

    @Override
    public void end() {
        sequencer.stop();
        robot.gate.setOpen(false);
    }
}
