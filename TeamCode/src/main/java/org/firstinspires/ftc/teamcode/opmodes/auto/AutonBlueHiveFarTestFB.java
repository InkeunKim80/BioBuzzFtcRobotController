package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.IndicatorLight;
import org.firstinspires.ftc.teamcode.mechanisms.FeedSequencer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.HiveAprilTagDetector;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@NextAutonomous(
        name = "Auton Blue Hive Far Test FB",
        group = "Championship"
)
public class AutonBlueHiveFarTestFB extends NextOpMode {

    // =========================================================
    // Configuration
    // =========================================================

    private static final int POLLEN_COUNT = 4;
    private static final double BURST_TIMEOUT_SEC = 8.0;


    private static final long TIP_WAIT_AFTER_DETECTION_MS = 2000;
    private static final long TIP_DETECTION_TIMEOUT_MS = 5000;

    private static final int LIMELIGHT_PIPELINE = 0;
    private static final int FIRST_TAG_ID = 38;
    private static final int LAST_TAG_ID = 41;

    private static final double FORCE_PARK_TIME_SEC = 27.0;
    private static final long LED_ON_AFTER_PARK_MS = 3000;

    // =========================================================
    // Robot / Follower
    // =========================================================

    private final Robot robot;
    private final Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Limelight3A limelight;
    private HiveAprilTagDetector detector;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime tipWaitTimer = new ElapsedTime();

    private Command activeRoutine;

    private boolean partnerTipDetected = false;
    private boolean tipDetectionTimedOut = false;
    private boolean forceParking = false;
    private final FeedSequencer feedSeq = new FeedSequencer();
    private boolean feedWasActive = false;
    private double burstStartSec = 0;
    private boolean flowerReady = false;
    private boolean parkingStarted = false;
    private String tagResult = "NOT CHECKED";

    // =========================================================
    // Poses
    // =========================================================

    private final Pose startPose =
            //poseFactory.of(84, 9, 90);
            poseFactory.of(86.25, 8.5, 90);

    // 24 inches in front of the start pose.
    private final Pose tipDetectPose =
            //poseFactory.of(84, 33, 90);
            poseFactory.of(86.25, 32.5, 90);

    private final Pose flowerPose =
            poseFactory.of(97, 14, 270);

    private final Pose flowerControlPose =
            poseFactory.of(81, 46, 0);

    private final Pose parkControlPose =
            poseFactory.of(90, 41, 180);

    private final Pose endPose =
            poseFactory.of(129, 24, 90);

    // =========================================================
    // Constructor
    // =========================================================

    public AutonBlueHiveFarTestFB(Robot robot) {
        super(robot);

        this.robot = robot;

        follower = Constants.create(hardwareMap)
                .withLogger(log -> telemetry.addData("Follower", log.toString()));
        follower.setPose(startPose);
        follower.update();
    }

    // =========================================================
    // Paths
    // =========================================================

    private Path startToTipDetectPath() {
        return line(startPose, tipDetectPose)
                .linear(startPose, tipDetectPose);
    }

    private Path tipDetectToStartPath() {
        return line(tipDetectPose, startPose)
                .linear(tipDetectPose, startPose);
    }

    private Path flowerPath() {
        return curve(
                startPose,
                flowerControlPose,
                flowerPose
        ).linear(startPose, flowerPose);
    }

    private Path returnToStartPath() {
        return curve(
                flowerPose,
                flowerControlPose,
                startPose
        ).linear(flowerPose, startPose);
    }

    private Path parkPath() {
        return curve(
                startPose,
                parkControlPose,
                endPose
        ).linear(startPose, endPose);
    }

    private Path parkFromTipDetectPath() {
        return curve(
                tipDetectPose,
                parkControlPose,
                endPose
        ).linear(tipDetectPose, endPose);
    }

    // Emergency parking from the current robot pose.
    private Path emergencyParkPath() {
        Pose currentPose = follower.pose();

        return curve(
                currentPose,
                parkControlPose,
                endPose
        ).linear(currentPose, endPose);
    }

    // =========================================================
    // Shooting
    // =========================================================

    private Command fireBurst() {
        return sequential(
                robot.indicator.set(IndicatorLight.YELLOW),
                instant(() -> {
                    burstStartSec = autoTimer.seconds();
                    feedSeq.start(POLLEN_COUNT, burstStartSec);
                }),
                // The sequencer waits for the shooter to be ready and recovered before each ball.
                waitUntil(() -> !feedSeq.isActive()
                        || autoTimer.seconds() - burstStartSec > BURST_TIMEOUT_SEC),
                instant(() -> feedSeq.stop()),
                robot.indicator.set(IndicatorLight.OFF)
        );
    }

    // =========================================================
    // Partner TIP Detection
    // =========================================================

    private void updatePartnerTipDetection() {

        if (partnerTipDetected || tipDetectionTimedOut) {
            return;
        }

        if (tipWaitTimer.milliseconds()
                >= TIP_DETECTION_TIMEOUT_MS) {

            tipDetectionTimedOut = true;
            return;
        }

        HiveAprilTagDetector.State state = detector.update();

        if (state == HiveAprilTagDetector.State.VISIBLE) {
            partnerTipDetected = true;
            return;
        }

        // Restart detection for another 500ms window.
        if (state == HiveAprilTagDetector.State.NOT_VISIBLE
                || state == HiveAprilTagDetector.State.UNKNOWN) {

            detector.startCheck();
        }
    }

    private Command waitForPartnerTip() {
        return sequential(

                instant(() -> {
                    partnerTipDetected = false;
                    tipDetectionTimedOut = false;

                    tipWaitTimer.reset();
                    detector.startCheck();
                }),

                waitUntil(() -> {
                    updatePartnerTipDetection();

                    return partnerTipDetected
                            || tipDetectionTimedOut;
                })
        );
    }

    // =========================================================
    // Shooting + Collection
    // =========================================================

    private Command shootingAndCollectionRoutine() {
        return sequential(

                // Wait 2 seconds after partner TIP.
                waitMs(TIP_WAIT_AFTER_DETECTION_MS),

                // Return to shooting position.
                follow(follower, tipDetectToStartPath()),

                // First shooting: preload 4 POLLEN.
                fireBurst(),

                // Move to FLOWER and collect.
                robot.flower.down(),
                follow(follower, flowerPath()),
                waitMs(3000),

                // Return to shooting position.
                follow(follower, returnToStartPath()),

                // Second shooting without TIP check (raise FLOWER while shooting).
                parallel(
                        robot.flower.up(),
                        fireBurst()
                ),

                // Normal parking.
                instant(() -> parkingStarted = true),
                follow(follower, parkPath())
        );
    }

    // =========================================================
    // Main Autonomous Routine
    // =========================================================

    private Command autoRoutine() {
        return sequential(
                // Shooter on right at the start
                robot.shooterDual.reverse(),
                robot.intake.reverse(),
                robot.flower.up(),

                // Move to TIP detection pose and wait until partner TIP is detected.
                follow(follower, startToTipDetectPath()),
                waitForPartnerTip(),
                instant(() -> tagResult = partnerTipDetected
                        ? "VISIBLE -> partner TIP, shoot"
                        : "TIMEOUT -> park"),

                // TIP detected: back to start, shoot, collect, shoot, park.
                // Otherwise park straight from the TIP detection pose.
                conditional(
                        () -> partnerTipDetected,
                        shootingAndCollectionRoutine(),
                        sequential(
                                instant(() -> parkingStarted = true),
                                follow(follower, parkFromTipDetectPath())
                        )
                ),

                // Stop mechanisms.
                robot.gate.stop(),
                robot.shooterDual.off(),
                robot.intake.off(),

                // Parking indicator.
                robot.indicator.set(IndicatorLight.GREEN),
                waitMs(LED_ON_AFTER_PARK_MS),
                robot.indicator.set(IndicatorLight.OFF)
        );
    }

    // =========================================================
    // Forced Parking at 27 Seconds
    // =========================================================

    private void forceParkNow() {

        if (forceParking || parkingStarted) {
            return;
        }

        forceParking = true;
        feedSeq.stop();
        parkingStarted = true;

        // Cancel the active autonomous routine.
        if (activeRoutine != null) {
            activeRoutine.cancel();
        }

        // Build a new parking path from current pose.
        Path emergencyPath = emergencyParkPath();

        activeRoutine = sequential(
                robot.flower.up(),

                // Stop all mechanisms.
                robot.gate.stop(),
                robot.shooterDual.off(),
                robot.intake.off(),

                robot.indicator.set(IndicatorLight.YELLOW),

                // Emergency parking.
                follow(follower, emergencyPath),

                robot.indicator.set(IndicatorLight.GREEN)
        );

        schedule(activeRoutine);
    }

    // =========================================================
    // Initialization Telemetry
    // =========================================================

    @Override
    public void disabledPeriodic() {
        if (!flowerReady) {
            robot.flower.setServo(hardwareMap.get(Servo.class, "flowerServo"));
            flowerReady = true;
        }


        telemetry.addLine("=== BLUE HIVE DOWN ===");

        telemetry.addData("Start", "(86.25, 8.5, 90 deg)");
        telemetry.addData("TIP Detect", "(86.25, 32.5, 90 deg)");
        telemetry.addData("Flower", "(97, 14, 270 deg)");
        telemetry.addData("Flower Control", "(81, 46)");
        telemetry.addData("Park Control", "(90, 41)");
        telemetry.addData("Park", "(129, 24, 90 deg)");

        telemetry.addData("AprilTag IDs", "38 - 41");
        telemetry.addData("Forced Parking", "27.0 sec");

        telemetry.update();
    }

    // =========================================================
    // Start
    // =========================================================

    @Override
    public void start() {
        super.start();

        autoTimer.reset();

        partnerTipDetected = false;
        tipDetectionTimedOut = false;
        forceParking = false;
        parkingStarted = false;

        robot.gate.setServo(hardwareMap.get(Servo.class, "gateServo"));
        robot.indicator.setServo(hardwareMap.get(Servo.class, "rgbLight"));

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        detector = new HiveAprilTagDetector(
                limelight,
                FIRST_TAG_ID,
                LAST_TAG_ID
        );

        activeRoutine = autoRoutine();
        schedule(activeRoutine);
    }

    // =========================================================
    // Periodic
    // =========================================================

    @Override
    public void periodic() {
        super.periodic();

        // Feed sequencer: opens the gate for one ball at a time once the shooter has recovered.
        boolean feedActive = feedSeq.isActive();
        if (feedActive || feedWasActive) {
            robot.gate.setOpen(feedSeq.update(
                    robot.shooterDual.isReady(),
                    robot.shooterDual.isRecovering1() || robot.shooterDual.isRecovering2(),
                    autoTimer.seconds()));
        }
        feedWasActive = feedActive;

        follower.update();

        if (autoTimer.seconds() >= FORCE_PARK_TIME_SEC) {
            forceParkNow();
        }

        Pose currentPose = follower.pose();

        telemetry.addLine("=== BLUE HIVE DOWN ===");

        telemetry.addData(
                "Elapsed Time",
                "%.2f sec",
                autoTimer.seconds()
        );

        telemetry.addData(
                "Remaining Time",
                "%.2f sec",
                Math.max(0.0, 30.0 - autoTimer.seconds())
        );

        telemetry.addData(
                "Pose X",
                "%.2f",
                currentPose.x()
        );

        telemetry.addData(
                "Pose Y",
                "%.2f",
                currentPose.y()
        );

        telemetry.addData(
                "Heading",
                "%.1f deg",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData(
                "Partner TIP Detected",
                partnerTipDetected
        );

        telemetry.addData(
                "TIP Detection Timeout",
                tipDetectionTimedOut
        );

        telemetry.addData("Force Parking", forceParking);
        telemetry.addData("Parking Started", parkingStarted);
        telemetry.addData("Tag Result", tagResult);

        if (detector != null) {
            telemetry.addData(
                    "AprilTag State",
                    detector.getState()
            );

            telemetry.addData(
                    "Valid Frames",
                    detector.getValidFrames()
            );

            telemetry.addData(
                    "Detected Frames",
                    detector.getDetectedFrames()
            );
        }

        telemetry.update();
    }

    // =========================================================
    // End
    // =========================================================

    @Override
    public void end() {

        if (limelight != null) {
            limelight.stop();
        }

        PoseStorage.save(follower.pose());

        super.end();
    }
}
