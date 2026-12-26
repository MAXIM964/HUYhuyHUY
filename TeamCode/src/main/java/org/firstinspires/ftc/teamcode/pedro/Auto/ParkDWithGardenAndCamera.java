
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
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Flower;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Intake;

@Autonomous(name = "ParkDWithGardenAndCamera")
public class ParkDWithGardenAndCamera extends OpMode {

    private Follower follower;
    private MainAutoShoot shooter;
    private Intake intake;
    private Flower flower;
    private Turret turret;
    private HiveDetector hiveDetector;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime gardenTimer = new ElapsedTime();
    private final ElapsedTime flowerTimer = new ElapsedTime();

    private static final double SERVO_START_POSITION = 0.72;

    private static final double SHOOT_DELAY = 1.9;
    private static final double SHOOT_INTAKE_TIME = 2.4;

    private static final double GARDEN_TIMEOUT = 2.0;
    private static final double FLOWER_INTAKE_TIME = 1.5;

    private boolean shootingStarted;

    private boolean gardenStarted;
    private boolean gardenFinished;
    private boolean gardenWaiting;

    private boolean returningToStart;
    private boolean checkingHive;

    private boolean flowerStarted;
    private boolean flowerLowered;
    private boolean flowerWaiting;
    private boolean flowerReturning;

    private boolean parkStarted;
    private boolean parkFinished;

    private boolean flowerRaised;

    private int shootingPhase = 1;

    private HiveDetector.HiveState hiveState =
            HiveDetector.HiveState.UNKNOWN;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(56, 8, 90);

    private final Pose gardenPose1 = p.of(3, 20, -90);
    private final Pose gardenPose2 = p.of(3, 11, -90);

    private final Pose shooterPose2 = p.of(56, 136, -90);

    private final Pose flowerPose1 = p.of(48, 120, 90);
    private final Pose flowerPose2 = p.of(48, 130, 90);

    private final Pose parkPose = p.of(13, 92, 90);

    private final Pose gardenControlPose = p.of(31, 48, 45);
    private final Pose shooter2ControlPose = p.of(45, 122, 45);
    private final Pose shooter1_flower1 = p.of(55, 116, 45);

    private Path toGarden1() {
        return curve(startPose, gardenControlPose, gardenPose1)
                .linear(startPose, gardenPose1);
    }

    private Path toGarden2() {
        return line(gardenPose1, gardenPose2)
                .linear(gardenPose1, gardenPose2);
    }

    private Path toStart() {
        return line(gardenPose2, startPose)
                .linear(gardenPose2, startPose);
    }

    private Path toFlower1() {
        return curve(startPose, shooter1_flower1, flowerPose1)
                .linear(startPose, flowerPose1);
    }

    private Path toFlower2() {
        return line(flowerPose1, flowerPose2)
                .linear(flowerPose1, flowerPose2);
    }

    private Path toShoot3() {
        return line(flowerPose2, shooterPose2)
                .linear(flowerPose2, shooterPose2);
    }

    private Path toPark() {
        return line(shooterPose2, parkPose)
                .linear(shooterPose2, parkPose);
    }

    private void updateTurret() {
        if (turret != null) {
            turret.setAngle(0);
            turret.write();
        }
    }

    private void startShooting() {
        shootingStarted = true;
        shootTimer.reset();
    }

    private void finishShooting() {

        shootingStarted = false;

        intake.setPower(0);
        shooter.stop();

        if (shootingPhase == 1) {

            shootingPhase = 2;
            gardenStarted = true;

            schedule(sequential(
                    follow(follower, toGarden1())
            ));

        } else if (shootingPhase == 2) {

            shootingPhase = 3;
            flowerStarted = true;

            schedule(sequential(
                    follow(follower, toFlower1())
            ));

        } else if (shootingPhase == 3) {

            parkStarted = true;

            schedule(sequential(
                    follow(follower, toPark())
            ));
        }
    }

    private void startFlowerPath() {
        flowerStarted = true;

        schedule(sequential(
                follow(follower, toFlower1())
        ));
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

        turret = new Turret(hardwareMap);
        turret.setAngle(0);
        turret.write();

        hiveDetector = new HiveDetector(hardwareMap);

        intake.setPower(0);
    }

    @Override
    public void init_loop() {
        updateTurret();
    }

    @Override
    public void start() {

        shootingPhase = 1;

        shootingStarted = false;

        gardenStarted = false;
        gardenFinished = false;
        gardenWaiting = false;

        returningToStart = false;
        checkingHive = false;

        flowerStarted = false;
        flowerLowered = false;
        flowerWaiting = false;
        flowerReturning = false;

        parkStarted = false;
        parkFinished = false;

        flowerRaised = false;

        hiveState = HiveDetector.HiveState.UNKNOWN;

        turret.setAngle(0);
        intake.setPower(0);

        startShooting();
    }

    @Override
    public void loop() {

        follower.update();
        Scheduler.execute();

        updateTurret();

        shooter.update(shootingStarted && !parkStarted);

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY
                && shootTimer.seconds() < SHOOT_DELAY + SHOOT_INTAKE_TIME) {

            intake.setPower(-1);
        }

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY + SHOOT_INTAKE_TIME
                && !parkStarted) {

            finishShooting();
        }

        if (gardenStarted
                && !gardenFinished
                && follower.atParametricEnd()) {

            gardenFinished = true;

            intake.drive(false, true, 0, false, telemetry);

            gardenTimer.reset();
            gardenWaiting = true;

            schedule(sequential(
                    follow(follower, toGarden2())
            ));
        }

        if (gardenWaiting
                && (follower.atParametricEnd()
                || gardenTimer.seconds() >= GARDEN_TIMEOUT)) {

            intake.setPower(0);

            gardenWaiting = false;
            returningToStart = true;

            schedule(sequential(
                    follow(follower, toStart())
            ));
        }

        if (returningToStart
                && follower.atParametricEnd()) {

            returningToStart = false;
            checkingHive = true;
        }

        if (checkingHive) {

            hiveState = hiveDetector.update();

            if (hiveState == HiveDetector.HiveState.FLIPPED) {

                checkingHive = false;
                shootingPhase = 3;

                startFlowerPath();

            } else if (hiveState == HiveDetector.HiveState.UPRIGHT) {

                checkingHive = false;
                shootingPhase = 2;

                startShooting();
            }
        }

        if (flowerStarted
                && !flowerLowered
                && follower.atParametricEnd()) {

            flowerLowered = true;

            flower.drive(false);
            intake.setPower(-1);

            schedule(sequential(
                    follow(follower, toFlower2())
            ));
        }

        if (flowerLowered
                && !flowerWaiting
                && !flowerReturning
                && follower.atParametricEnd()) {

            flowerWaiting = true;
            flowerTimer.reset();
        }

        if (flowerWaiting
                && flowerTimer.seconds() >= FLOWER_INTAKE_TIME) {

            flowerWaiting = false;

            intake.setPower(0);

            flowerReturning = true;

            schedule(sequential(
                    follow(follower, toShoot3())
            ));
        }

        if (flowerReturning
                && !flowerRaised
                && follower.atParametricEnd()) {

            flowerReturning = false;
            flowerRaised = true;

            flower.drive(true);

            if (shootingPhase == 3) {
                startShooting();
            }
        }

        if (parkStarted
                && !parkFinished
                && follower.atParametricEnd()) {

            parkFinished = true;

            intake.setPower(0);
            shooter.stop();
        }

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("Turret Angle", turret.getCurrentAngle());
        telemetry.addData("Turret Target", turret.getTargetAngle());
        telemetry.addData("Turret Power", turret.getPower());
        telemetry.addData("Turret Sensors Valid", turret.sensorsValid());

        telemetry.addData("Shooting Phase", shootingPhase);
        telemetry.addData("Shooting Started", shootingStarted);

        telemetry.addData("Shooter Target RPM", shooter.getTargetRPM());
        telemetry.addData("Shooter Current RPM", shooter.getCurrentRPM());
        telemetry.addData("Shooter Power", shooter.getPower());

        telemetry.addData("Garden Started", gardenStarted);
        telemetry.addData("Garden Finished", gardenFinished);
        telemetry.addData("Garden Waiting", gardenWaiting);

        telemetry.addData("Returning To Start", returningToStart);
        telemetry.addData("Checking Hive", checkingHive);
        telemetry.addData("Hive State", hiveState);

        telemetry.addData("Flower Started", flowerStarted);
        telemetry.addData("Flower Lowered", flowerLowered);
        telemetry.addData("Flower Waiting", flowerWaiting);
        telemetry.addData("Flower Returning", flowerReturning);
        telemetry.addData("Flower Raised", flowerRaised);

        telemetry.addData("Park Started", parkStarted);
        telemetry.addData("Park Finished", parkFinished);

        telemetry.addData("Shoot Timer", shootTimer.seconds());
        telemetry.addData("Garden Timer", gardenTimer.seconds());
        telemetry.addData("Flower Timer", flowerTimer.seconds());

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
        }

        if (turret != null) {
            turret.stop();
        }

        if (hiveDetector != null) {
            hiveDetector.stop();
        }
    }
}
