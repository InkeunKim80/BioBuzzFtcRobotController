package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.mechanisms.IndicatorLight;
import org.firstinspires.ftc.teamcode.mechanisms.ShooterDual;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "TeleOp VT", group = "Competition")
public class TeleOp_VT extends NextOpMode {
    private final Robot robot;
    private Follower follower;
    private boolean flowerReady = false;
    private boolean yellowHeld = false;
    private double ledColor = IndicatorLight.OFF;

    public TeleOp_VT(Robot robot) {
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
        // robot.intakeServo.setServo(hardwareMap.get(CRServo.class, "intakeServo"));
        robot.indicator.setServo(hardwareMap.get(Servo.class, "rgbLight"));
        ledColor = IndicatorLight.OFF;

        // Controller 1: drive
        robot.drivetrain.startDrive(gamepad1);

        gp1.leftBumper().whileTrue(
                infinite(() -> DriveCommands.setScalar(0.4))
                        .setEnd(end -> DriveCommands.setScalar(1.0))
        );
        
        // Flower: DOWN while X is held, back UP when released
        gp1.x().onTrue(robot.flower.down());
        gp1.x().onFalse(robot.flower.up());

        // Shooter target RPM: gamepad1 dpad = motor 1, gamepad2 dpad = motor 2 (up +100, down -100)
        gp1.dpadUp().onTrue(robot.shooterDual.increaseTargetRpm1());
        gp1.dpadDown().onTrue(robot.shooterDual.decreaseTargetRpm1());
        gp2.dpadUp().onTrue(robot.shooterDual.increaseTargetRpm2());
        gp2.dpadDown().onTrue(robot.shooterDual.decreaseTargetRpm2());

        // Reset the shot log (min RPM / recovery time per shot): gamepad1 right bumper
        gp1.rightBumper().onTrue(instant(() -> robot.shooterDual.resetShotStats()));

        // Controller 2: intake + shooter + slider
        gp2.b().onTrue(off());
        gp2.a().onTrue(shoot());
        gp2.x().onTrue(intakeon());
        gp2.y().onTrue(robot.gate.run());
        gp2.y().onFalse(robot.gate.stop());
        gp2.y().onTrue(instant(() -> { yellowHeld = true; }));
        gp2.y().onFalse(instant(() -> { yellowHeld = false; }));
        gp2.leftBumper().onTrue(reverse());

    }

    private Command off() {
        return parallel(
                robot.shooterDual.off(),
                robot.intake.off(),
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

    private Command reverse() {
        return parallel(
                robot.shooterDual.off(),
                robot.intake.forward()
        );
    }
        

    @Override
    public void periodic() {
        boolean rpmDrop = robot.shooterDual.getState() != ShooterDual.ShooterState.OFF
                && Math.abs(robot.shooterDual.getRPM1()) < robot.shooterDual.getTargetRpm() - 70;
        double color = yellowHeld ? IndicatorLight.YELLOW : (rpmDrop ? IndicatorLight.RED : IndicatorLight.OFF);
        if (color != ledColor) {
            robot.indicator.setColor(color);
            ledColor = color;
        }

        // Compact telemetry: the Driver Station only has room for about a dozen lines.
        if (follower != null) {
            follower.update();
            telemetry.addData("Pose", "X %.1f  Y %.1f  H %.0f",
                    follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
        }

        telemetry.addData("Shooter", "%s  ready=%s",
                robot.shooterDual.getState(), robot.shooterDual.isReady());
        telemetry.addData("M1 rpm/tgt/pwr", "%.0f / %.0f / %.2f",
                robot.shooterDual.getRPM1(), robot.shooterDual.getTargetRpm1(),
                robot.shooterDual.getPower1());
        telemetry.addData("M2 rpm/tgt/pwr", "%.0f / %.0f / %.2f",
                robot.shooterDual.getRPM2(), robot.shooterDual.getTargetRpm2(),
                robot.shooterDual.getPower2());
        // Shot log: "minRpm(recoverySec)" per shot, oldest first (reset with gamepad1 right bumper)
        telemetry.addData("Shots", "%d / %d   worst %.2f / %.2fs",
                robot.shooterDual.getShotCount1(), robot.shooterDual.getShotCount2(),
                robot.shooterDual.getMaxRecoverySec1(), robot.shooterDual.getMaxRecoverySec2());
        telemetry.addData("Log M1", robot.shooterDual.shotLog(0));
        telemetry.addData("Log M2", robot.shooterDual.shotLog(1));
        telemetry.addData("Intake", robot.intake.getState() + "  " + robot.intake.getPower());
        telemetry.addData("Gate", String.format("%.2f", robot.gate.getPosition()));
        telemetry.update();
    }
}