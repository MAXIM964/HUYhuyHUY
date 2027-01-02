
package org.firstinspires.ftc.teamcode.pedro.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Turels.Turret;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Intake;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Flower;

@Autonomous(name = "RedAutoWithCamera")
public class ParkDWithGardenAndCameraRed extends OpMode {

    private Follower follower;
    private MainAutoShoot shooter;
    private Intake intake;
    private Flower flower;
    private Turret turret;
    private HiveDetectorRed hiveDetectorRed;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime gardenTimer = new ElapsedTime();
    private final ElapsedTime hiveTimer = new ElapsedTime();

    private static final double SERVO_START_POSITION = 0.72;

    private static final double SHOOT_DELAY = 1.9;
    private static final double SHOOT_INTAKE_TIME = 2.4;

    private static final double GARDEN_TIMEOUT = 2.0;

    private static final double HIVE_CHECK_TIMEOUT = 1.5;
    private static final int HIVE_REQUIRED_FRAMES = 5;

    private static final double TURN_TOLERANCE = 3.0;

    private enum Stage {
        SHOOT1,
        GARDEN1,
        GARDEN2,
        RETURN_START,
        CHECK_HIVE,
        SHOOT_AT_START,
        TO_SHOOTER_SECOND,
        TURN_TO_SHOOTER,
        SHOOT_SECOND,
        PARK,
        HOLD
    }

    private Stage stage = Stage.SHOOT1;

    private boolean shootingStarted;
    private boolean pathActive;
    private boolean pathWasFollowing;
    private boolean parkFinished;

    private HiveDetectorRed.HiveState hiveState =
            HiveDetectorRed.HiveState.UNKNOWN;

    private HiveDetectorRed.HiveState hiveCandidate =
            HiveDetectorRed.HiveState.UNKNOWN;

    private int hiveConfirmations;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(56, 8, 90);

    private final Pose gardenPose1 = p.of(3, 20, -90);
    private final Pose gardenPose2 = p.of(3, 9, -90);

    private final Pose shooterPose2 = p.of(56, 130, 90);
    private final Pose shooterTurnPose = p.of(56, 130, -90);

    private final Pose parkPose = p.of(13, 92, 90);

    private final Pose gardenControlPose = p.of(31, 48, 45);
    private final Pose shooterControlPose = p.of(72, 71, 45);

    private Path toGarden1() {
        return curve(startPose, gardenControlPose, gardenPose1)
                .linear(startPose, gardenPose1);
    }

    private Path toGarden2() {
        return line(gardenPose1, gardenPose2)
                .linear(gardenPose1, gardenPose2);
    }

    private Path toStart() {
        return curve(gardenPose2, gardenControlPose, startPose)
                .linear(gardenPose2, startPose);
    }

    private Path toShooterSecond() {
        return curve(startPose, shooterControlPose, shooterPose2)
                .linear(startPose, shooterPose2);
    }

    private Path toPark() {
        Pose currentPose = follower.pose();

        return line(currentPose, parkPose)
                .linear(currentPose, parkPose);
    }

    private void updateTurret() {
        if (turret != null) {
            turret.setAngle(0);
            turret.write();
        }
    }

    private void keepFlowerRaised() {
        if (flower != null) {
            flower.drive(true);
        }
    }

    private void startPath(Path path, Stage nextStage) {
        if (parkFinished) return;

        if (pathActive) {
            Scheduler.reset();
            follower.stop();
        }

        pathActive = false;
        pathWasFollowing = false;

        stage = nextStage;
        pathActive = true;

        schedule(sequential(
                follow(follower, path)
        ));
    }

    private void startShooting() {
        shootingStarted = true;
        shootTimer.reset();
    }

    private void finishShooting() {
        shootingStarted = false;

        intake.setPower(0);
        intake.setPower2(0);

        shooter.stop();

        if (stage == Stage.SHOOT1) {
            startPath(toGarden1(), Stage.GARDEN1);

        } else if (stage == Stage.SHOOT_AT_START
                || stage == Stage.SHOOT_SECOND) {

            startPath(toPark(), Stage.PARK);
        }
    }

    private void finishParking() {
        shootingStarted = false;
        parkFinished = true;

        pathActive = false;
        pathWasFollowing = false;

        stage = Stage.HOLD;

        intake.setPower(0);
        intake.setPower2(0);

        shooter.stop();

        keepFlowerRaised();

        follower.hold(parkPose);
    }

    private void startHiveCheck() {
        stage = Stage.CHECK_HIVE;

        hiveState = HiveDetectorRed.HiveState.UNKNOWN;
        hiveCandidate = HiveDetectorRed.HiveState.UNKNOWN;

        hiveConfirmations = 0;
        hiveTimer.reset();
    }

    private void updateHiveCheck() {

        if (stage != Stage.CHECK_HIVE) return;

        HiveDetectorRed.HiveState detected = hiveDetectorRed.update();

        if (detected == HiveDetectorRed.HiveState.UNKNOWN) {

            hiveCandidate = HiveDetectorRed.HiveState.UNKNOWN;
            hiveConfirmations = 0;

        } else if (detected == hiveCandidate) {

            hiveConfirmations++;

        } else {

            hiveCandidate = detected;
            hiveConfirmations = 1;
        }

        if (hiveConfirmations >= HIVE_REQUIRED_FRAMES) {

            hiveState = hiveCandidate;

            if (hiveState == HiveDetectorRed.HiveState.FLIPPED) {

                startPath(
                        toShooterSecond(),
                        Stage.TO_SHOOTER_SECOND
                );

            } else if (hiveState == HiveDetectorRed.HiveState.UPRIGHT) {

                stage = Stage.SHOOT_AT_START;
                startShooting();
            }

            return;
        }

        if (hiveTimer.seconds() >= HIVE_CHECK_TIMEOUT) {

            hiveState = HiveDetectorRed.HiveState.UNKNOWN;

            startPath(
                    toShooterSecond(),
                    Stage.TO_SHOOTER_SECOND
            );
        }
    }

    private void onPathFinished() {

        pathActive = false;
        pathWasFollowing = false;

        if (stage == Stage.GARDEN1) {

            intake.drive(false, true, 0, false, telemetry);

            gardenTimer.reset();

            startPath(toGarden2(), Stage.GARDEN2);

        } else if (stage == Stage.GARDEN2) {

            intake.setPower(0);
            intake.setPower2(0);

            startPath(toStart(), Stage.RETURN_START);

        } else if (stage == Stage.RETURN_START) {

            startHiveCheck();

        } else if (stage == Stage.TO_SHOOTER_SECOND) {

            stage = Stage.TURN_TO_SHOOTER;

            follower.hold(shooterTurnPose);

        } else if (stage == Stage.PARK) {

            finishParking();
        }
    }

    private void updateShooterTurn() {

        if (stage != Stage.TURN_TO_SHOOTER) return;

        double currentHeading = Math.toDegrees(
                follower.pose().heading()
        );

        double targetHeading = -90;

        double error = Math.abs(
                Math.toDegrees(
                        Math.atan2(
                                Math.sin(Math.toRadians(targetHeading - currentHeading)),
                                Math.cos(Math.toRadians(targetHeading - currentHeading))
                        )
                )
        );

        if (error <= TURN_TOLERANCE) {

            stage = Stage.SHOOT_SECOND;
            startShooting();
        }
    }

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        MainAutoShoot.SERVO_POSITION = SERVO_START_POSITION;

        shooter = new MainAutoShoot();
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);

        flower = new Flower(hardwareMap);
        flower.drive(true);

        turret = new Turret(hardwareMap);
        turret.setAngle(0);

        hiveDetectorRed = new HiveDetectorRed(hardwareMap);

        intake.setPower(0);
        intake.setPower2(0);
    }

    @Override
    public void init_loop() {
        keepFlowerRaised();
        updateTurret();
    }

    @Override
    public void start() {

        Scheduler.reset();

        stage = Stage.SHOOT1;

        shootingStarted = false;
        pathActive = false;
        pathWasFollowing = false;
        parkFinished = false;

        hiveState = HiveDetectorRed.HiveState.UNKNOWN;
        hiveCandidate = HiveDetectorRed.HiveState.UNKNOWN;
        hiveConfirmations = 0;

        keepFlowerRaised();

        turret.setAngle(0);

        intake.setPower(0);
        intake.setPower2(0);

        startShooting();
    }

    @Override
    public void loop() {

        follower.update();
        Scheduler.execute();

        keepFlowerRaised();
        updateTurret();

        if (pathActive) {

            if (follower.following()) {

                pathWasFollowing = true;

            } else if (pathWasFollowing) {

                onPathFinished();
            }
        }

        if (stage == Stage.GARDEN2
                && pathActive
                && gardenTimer.seconds() >= GARDEN_TIMEOUT) {

            intake.setPower(0);
            intake.setPower2(0);

            startPath(toStart(), Stage.RETURN_START);
        }

        if (stage == Stage.CHECK_HIVE) {
            updateHiveCheck();
        }

        updateShooterTurn();

        shooter.update(shootingStarted && !parkFinished);

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY
                && shootTimer.seconds() < SHOOT_DELAY + SHOOT_INTAKE_TIME) {

            intake.setPower(-1);
        }

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY + SHOOT_INTAKE_TIME) {

            finishShooting();
        }

        telemetry.addData("Stage", stage);

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Path Active", pathActive);

        telemetry.addData("Turret Angle", turret.getCurrentAngle());
        telemetry.addData("Turret Target", turret.getTargetAngle());
        telemetry.addData("Turret Power", turret.getPower());
        telemetry.addData("Turret Sensors Valid", turret.sensorsValid());

        telemetry.addData("Shooting Started", shootingStarted);

        telemetry.addData("Shooter Target RPM", shooter.getTargetRPM());
        telemetry.addData("Shooter Current RPM", shooter.getCurrentRPM());
        telemetry.addData("Shooter Power", shooter.getPower());

        telemetry.addData("Hive State", hiveState);
        telemetry.addData("Hive Candidate", hiveCandidate);
        telemetry.addData("Hive Confirmations", hiveConfirmations);
        telemetry.addData("Hive Timer", hiveTimer.seconds());

        telemetry.addData("Camera Cluster ID",
                hiveDetectorRed.getLastClusterID());

        telemetry.addData("Camera Tag Count",
                hiveDetectorRed.getLastTagCount());

        telemetry.addData("Camera Roll",
                hiveDetectorRed.getLastRoll());

        telemetry.addData("Turn Error", Math.abs(
                Math.toDegrees(
                        Math.atan2(
                                Math.sin(Math.toRadians(
                                        -90 - Math.toDegrees(follower.pose().heading())
                                )),
                                Math.cos(Math.toRadians(
                                        -90 - Math.toDegrees(follower.pose().heading())
                                ))
                        )
                )
        ));

        telemetry.addData("Flower Position 1", flower.currentPosition1);
        telemetry.addData("Flower Position 2", flower.currentPosition2);

        telemetry.addData("Park Finished", parkFinished);

        telemetry.addData("Shoot Timer", shootTimer.seconds());
        telemetry.addData("Garden Timer", gardenTimer.seconds());

        telemetry.update();
    }

    @Override
    public void stop() {

        if (follower != null) {
            follower.stop();
        }

        if (shooter != null) {
            shooter.stop();
            shooter.setServoPosition(SERVO_START_POSITION);
        }

        if (intake != null) {
            intake.setPower(0);
            intake.setPower2(0);
        }

        if (flower != null) {
            flower.drive(true);
        }

        if (turret != null) {
            turret.stop();
        }

        if (hiveDetectorRed != null) {
            hiveDetectorRed.stop();
        }
    }
}
