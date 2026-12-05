package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.mechanisms.FeedSequencer;
import org.firstinspires.ftc.teamcode.mechanisms.IndicatorLight;
import org.firstinspires.ftc.teamcode.mechanisms.ShooterDual;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.ShootingPoseLogger;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@Disabled
@NextTeleop(name = "TeleOp Shooting Pose", group = "Competition")
public class TeleOpShootingPose extends NextOpMode {
    private final Robot robot;
    private Follower follower;
    private boolean flowerReady = false;
    private boolean gamepad1Locked = false;

    // One-ball-at-a-time feeding: waits for the shooter to recover between balls
    private static final int BURST_COUNT = 4;
    private final FeedSequencer feedSeq = new FeedSequencer();
    private boolean feedWasActive = false;
    private boolean yHeld = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private ShootingPoseLogger poseLogger;
    private int savedPoseCount = 0;
    private Pose lastSavedPose;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Placeholder coordinates: replace with the real shooting positions.
    private final Pose shootingPosition1 = poseFactory.of(48, 96, 90);
    private final Pose shootingPosition2 = poseFactory.of(96, 48, 0);

    public TeleOpShootingPose(Robot robot) {
        super(robot);
        this.robot = robot;

        Scheduler.reset();
    }

    @Override
    public void disabledPeriodic() {
        if (!flowerReady) {
            robot.flower.setServo(hardwareMap.get(Servo.class, "flowerServo"));
            flowerReady = true;
        }
        if (follower == null) {
            follower = Constants.create(hardwareMap);
            if (follower != null) {
                Pose savedPose = PoseStorage.load();
                if (savedPose != null) {
                    follower.setPose(savedPose);
                }
                follower.update();
            }
        }
        telemetry.addData("Follower", follower != null ? "Initialized" : "Not initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        CommandGamepad gp1 = new CommandGamepad(gamepad1);
        CommandGamepad gp2 = new CommandGamepad(gamepad2);

        robot.gate.setServo(hardwareMap.get(Servo.class, "gateServo"));
        robot.indicator.setServo(hardwareMap.get(Servo.class, "rgbLight"));

        // Controller 1: drive, shooting position correction, flower
        robot.drivetrain.startDrive(gamepad1);

        gp1.leftBumper().onTrue(instant(() -> {
            if (!gamepad1Locked) goTo(shootingPosition1);
        }));
        gp1.rightBumper().onTrue(instant(() -> {
            if (!gamepad1Locked) goTo(shootingPosition2);
        }));

        gp1.x().onTrue(instant(() -> {
            if (!gamepad1Locked) schedule(robot.flower.down());
        }));
        gp1.y().onTrue(instant(() -> {
            if (!gamepad1Locked) schedule(robot.flower.up());
        }));

        // Shooter target RPM: gamepad1 dpad = motor 1, gamepad2 dpad = motor 2 (up +100, down -100)
        gp1.dpadUp().onTrue(robot.shooterDual.increaseTargetRpm1());
        gp1.dpadDown().onTrue(robot.shooterDual.decreaseTargetRpm1());
        gp2.dpadUp().onTrue(robot.shooterDual.increaseTargetRpm2());
        gp2.dpadDown().onTrue(robot.shooterDual.decreaseTargetRpm2());

        // Save the current pose to a log file (for finding good shooting poses in practice)
        poseLogger = new ShootingPoseLogger("TeleOpShootingPose");
        gp1.a().onTrue(instant(() -> {
            lastSavedPose = follower.pose();
            poseLogger.log("pose", lastSavedPose);
            savedPoseCount++;
        }));

        // Controller 2: intake + shooter
        gp2.b().onTrue(off());
        gp2.x().onTrue(intakeon());
        // Hold Y: keep feeding balls one at a time (a new burst starts whenever the previous
        // one finishes). Release Y: stop feeding. Shooter and intake keep running.
        gp2.y().onTrue(instant(() -> yHeld = true));
        gp2.y().onFalse(instant(() -> {
            yHeld = false;
            feedSeq.stop();
        }));
        // Abort immediately even while Y is held; release and press Y again to restart
        gp2.a().onTrue(instant(() -> {
            yHeld = false;
            feedSeq.stop();
        }));
        // gp2.a().onTrue(shoot());

    }

    private void goTo(Pose target) {
        Pose current = follower.pose();
        schedule(sequential(
                instant(() -> robot.drivetrain.stopDrive()),
                follow(follower, line(current, target).linear(current, target)),
                robot.indicator.set(IndicatorLight.GREEN),
                instant(() -> gamepad1Locked = true),
                waitMs(3000),
                robot.indicator.set(IndicatorLight.OFF),
                instant(() -> {
                    gamepad1Locked = false;
                    robot.drivetrain.startDrive(gamepad1);
                })
        ));
    }

    private Command off() {
        return parallel(
                robot.shooterDual.off(),
                robot.intake.off(),
                instant(() -> feedSeq.stop()),
                robot.gate.stop()
        );
    }

    private Command shoot() {
        return sequential(
                robot.shooterDual.reverse(),
                waitMs(500),
                robot.intake.reverse()
        );
    }

    private Command intakeon() {
        return sequential(
                robot.shooterDual.reverse(),
                robot.intake.reverse()
        );
    }

    @Override
    public void periodic() {
        // Feed sequencer: opens the gate for one ball at a time once the shooter has recovered.
        // Runs while a burst is active (and one more loop afterwards to close the gate).
        double nowSec = System.nanoTime() * 1e-9;

        // While Y is held: whenever a burst has finished, start the next one.
        if (yHeld && !feedSeq.isActive()
                && robot.shooterDual.getState() != ShooterDual.ShooterState.OFF) {
            feedSeq.start(BURST_COUNT, nowSec);
        }

        boolean feedActive = feedSeq.isActive();
        if (feedActive || feedWasActive) {
            boolean open = feedSeq.update(
                    robot.shooterDual.isReady(),
                    robot.shooterDual.isRecovering1() || robot.shooterDual.isRecovering2(),
                    nowSec);
            robot.gate.setOpen(open);
        }
        feedWasActive = feedActive;

        // Tune the gate-open time live: gamepad2 dpad right +0.02 s, dpad left -0.02 s
        if (gamepad2.dpad_right && !prevDpadRight) {
            FeedSequencer.OPEN_SEC = Math.min(1.0, FeedSequencer.OPEN_SEC + 0.02);
        }
        if (gamepad2.dpad_left && !prevDpadLeft) {
            FeedSequencer.OPEN_SEC = Math.max(0.05, FeedSequencer.OPEN_SEC - 0.02);
        }
        prevDpadRight = gamepad2.dpad_right;
        prevDpadLeft = gamepad2.dpad_left;

        if (follower != null) {
            follower.update();
            telemetry.addData("X", "%.2f", follower.pose().x());
            telemetry.addData("Y", "%.2f", follower.pose().y());
            telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
        }
        telemetry.addData("Saved Poses", savedPoseCount);
        if (lastSavedPose != null) {
            telemetry.addData("Last Saved", "%.2f, %.2f, %.1f",
                    lastSavedPose.x(), lastSavedPose.y(), Math.toDegrees(lastSavedPose.heading()));
        }
        telemetry.addData("Pose Log File", poseLogger != null ? poseLogger.filePath() : "n/a");

        telemetry.addData("Shooter State", robot.shooterDual.getState());
        telemetry.addData("Shooter RPM 1", String.format("%.0f", robot.shooterDual.getRPM1()));
        telemetry.addData("Shooter RPM 2", String.format("%.0f", robot.shooterDual.getRPM2()));
        telemetry.addData("Shooter Target RPM 1", String.format("%.0f", robot.shooterDual.getTargetRpm1()));
        telemetry.addData("Shooter Target RPM 2", String.format("%.0f", robot.shooterDual.getTargetRpm2()));
        telemetry.addData("Shooter Power 1", robot.shooterDual.getPower1());
        telemetry.addData("Shooter Power 2", robot.shooterDual.getPower2());
        telemetry.addData("Intake State", robot.intake.getState());
        telemetry.addData("Intake Power", robot.intake.getPower());
        telemetry.addData("Feed", "%s  left=%d  open=%.2fs",
                feedSeq.getPhaseName(), feedSeq.getRemaining(), FeedSequencer.OPEN_SEC);
        telemetry.addData("Gate Position", String.format("%.2f", robot.gate.getPosition()));
        telemetry.update();
    }

    @Override
    public void end() {
        if (poseLogger != null) {
            poseLogger.close();
        }
    }
}
