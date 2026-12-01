package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.mechanisms.IndicatorLight;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@NextAutonomous(name = "Auton Blue Hive", group = "Examples")
public class AutonBlueHive extends NextOpMode {

    private static final int POLLEN_COUNT = 4;
    private static final long GATE_OPEN_DELAY_MS = 1000;
    private static final long SHOT_MS = 1500;
    private static final long LED_ON_AFTER_PARK_MS = 3000;

    private final Robot robot;
    private final Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Pedro coordinates are in inches.
    private final Pose startPose = poseFactory.of(84, 133, 270);

    private final Pose shootPose = poseFactory.of(84, 132, 270);

    private final Pose controlPose = poseFactory.of(129, 102, 0);

    private final Pose defaultEndPose = poseFactory.of(126, 20, 90);
    private final Pose alternateEndPose = poseFactory.of(126, 50, 90);
    private Pose endPose = defaultEndPose;

    public AutonBlueHive(Robot robot) {
        super(robot);
        this.robot = robot;

        follower = Constants.create(hardwareMap)
                .withLogger(log -> telemetry.addData("Follower", log.toString()));

        follower.setPose(startPose);
        follower.update();
    }

    private Path firstPath() {
        return line(startPose, shootPose).linear(startPose, shootPose);
    }

    private Path secondPath() {
        return curve(shootPose, controlPose, endPose).linear(shootPose, endPose);
    }

    private Command autoRoutine() {
        return sequential(
                // Shooter on right at the start
                robot.shooterDual.reverse(),
                robot.intake.reverse(),
                follow(follower, firstPath()),
                robot.indicator.set(IndicatorLight.YELLOW),
                // robot.intakeServo.forward(),
                waitMs(GATE_OPEN_DELAY_MS),
                robot.gate.run(),
                waitMs(SHOT_MS * POLLEN_COUNT),
                // robot.intakeServo.off(),
                robot.intake.off(),
                robot.gate.stop(),
                robot.shooterDual.off(),
                robot.indicator.set(IndicatorLight.OFF),
                follow(follower, secondPath()),
                robot.indicator.set(IndicatorLight.GREEN),
                waitMs(LED_ON_AFTER_PARK_MS),
                robot.indicator.set(IndicatorLight.OFF)
        );
    }

    @Override
    public void disabledPeriodic() {
        if (gamepad1.right_bumper) {
            endPose = alternateEndPose;
        } else if (gamepad1.left_bumper) {
            endPose = defaultEndPose;
        }
        telemetry.addData("End Pose", endPose == alternateEndPose ? "Alternate (126, 50, 90)" : "Default (126, 20, 90)");
        telemetry.addData("Select", "LB: default, RB: alternate");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.gate.setServo(hardwareMap.get(Servo.class, "gateServo"));
        // robot.intakeServo.setServo(hardwareMap.get(CRServo.class, "intakeServo"));
        robot.indicator.setServo(hardwareMap.get(Servo.class, "rgbLight"));
        schedule(autoRoutine());
    }

    @Override
    public void periodic() {
        follower.update();

        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
    }

    @Override
    public void end() {
        PoseStorage.save(follower.pose());
    }
}
