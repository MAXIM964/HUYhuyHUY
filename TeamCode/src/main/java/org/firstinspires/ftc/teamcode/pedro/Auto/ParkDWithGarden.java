
package org.firstinspires.ftc.teamcode.pedro.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Flower;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Intake;

@Autonomous(name = "ParkDWithGarden")
public class ParkDWithGarden extends OpMode {

    private Follower follower;
    private MainAutoShoot shooter;
    private Intake intake;
    private Flower flower;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime gardenTimer = new ElapsedTime();
    private final ElapsedTime flowerTimer = new ElapsedTime();

    private static final double SERVO_START_POSITION = 0.72;

    private static final double SHOOT_DELAY = 1.9;
    private static final double SHOOT_INTAKE_TIME = 2.4;

    private static final double GARDEN_TIMEOUT = 2.0;
    private static final double FLOWER_INTAKE_TIME = 1.5;

    private enum Stage {
        SHOOT1,
        GARDEN1,
        GARDEN2,
        SHOOT2_PATH,
        SHOOT2,
        FLOWER1,
        FLOWER2,
        WAIT_FLOWER,
        SHOOT3_PATH,
        SHOOT3,
        PARK,
        HOLD
    }

    private Stage stage = Stage.SHOOT1;

    private boolean shootingStarted;
    private boolean parkFinished;
    private boolean pathActive;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(56, 8, 90);

    private final Pose gardenPose1 = p.of(3, 20, -90);
    private final Pose gardenPose2 = p.of(3, 11, -90);

    private final Pose shooterPose2 = p.of(58, 130, -90);

    private final Pose flowerPose1 = p.of(46.5, 120, 90);
    private final Pose flowerPose2 = p.of(46.5, 127, 90);

    private final Pose parkPose = p.of(13, 92, 90);

    private final Pose gardenControlPose = p.of(31, 48, 45);
    private final Pose shooter2ControlPose = p.of(25, 122, 45);
    private final Pose flowerControlPose = p.of(55, 116, 45);

    private Path toGarden1() {
        return curve(startPose, gardenControlPose, gardenPose1)
                .linear(startPose, gardenPose1);
    }

    private Path toGarden2() {
        return line(gardenPose1, gardenPose2)
                .linear(gardenPose1, gardenPose2);
    }

    private Path toShoot2() {
        return curve(gardenPose2, shooter2ControlPose, shooterPose2)
                .linear(gardenPose2, shooterPose2);
    }

    private Path toFlower1() {
        return line(shooterPose2, flowerPose1)
                .linear(shooterPose2, flowerPose1);
    }

    private Path toFlower2() {
        return line(flowerPose1, flowerPose2)
                .linear(flowerPose1, flowerPose2);
    }

    private Path toShoot3() {
        return curve(flowerPose2, flowerControlPose, shooterPose2)
                .linear(flowerPose2, shooterPose2);
    }

    private Path toPark() {
        return line(shooterPose2, parkPose)
                .linear(shooterPose2, parkPose);
    }

    private void startPath(Path path, Stage nextStage) {
        if (parkFinished) return;

        stage = nextStage;
        pathActive = true;
        follower.follow(path);
    }

    private void startShooting() {
        shootingStarted = true;
        shootTimer.reset();
    }

    private void finishShooting() {
        shootingStarted = false;

        intake.setPower(0);
        shooter.stop();

        if (stage == Stage.SHOOT1) {

            startPath(toGarden1(), Stage.GARDEN1);

        } else if (stage == Stage.SHOOT2) {

            startPath(toFlower1(), Stage.FLOWER1);

        } else if (stage == Stage.SHOOT3) {

            startPath(toPark(), Stage.PARK);
        }
    }

    private void finishParking() {
        shootingStarted = false;
        parkFinished = true;
        pathActive = false;
        stage = Stage.HOLD;

        intake.setPower(0);
        shooter.stop();

        follower.hold(parkPose);
    }

    private void onPathFinished() {

        if (stage == Stage.GARDEN1) {

            intake.drive(false, true, 0, false, telemetry);

            gardenTimer.reset();

            startPath(toGarden2(), Stage.GARDEN2);

        } else if (stage == Stage.GARDEN2) {

            intake.setPower(0);

            startPath(toShoot2(), Stage.SHOOT2_PATH);

        } else if (stage == Stage.SHOOT2_PATH) {

            stage = Stage.SHOOT2;
            startShooting();

        } else if (stage == Stage.FLOWER1) {

            flower.drive(false);
            intake.setPower(-1);

            startPath(toFlower2(), Stage.FLOWER2);

        } else if (stage == Stage.FLOWER2) {

            intake.setPower(-1);

            stage = Stage.WAIT_FLOWER;
            flowerTimer.reset();

        } else if (stage == Stage.SHOOT3_PATH) {

            stage = Stage.SHOOT3;
            startShooting();

        } else if (stage == Stage.PARK) {

            finishParking();
        }
    }

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        MainAutoShoot.SERVO_POSITION = SERVO_START_POSITION;

        shooter = new MainAutoShoot();
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);

        flower = new Flower(hardwareMap);
        flower.drive(true);

        intake.setPower(0);
    }

    @Override
    public void start() {

        stage = Stage.SHOOT1;

        shootingStarted = false;
        parkFinished = false;
        pathActive = false;

        flower.drive(true);
        intake.setPower(0);

        startShooting();
    }

    @Override
    public void loop() {

        follower.update();

        if (!parkFinished && pathActive && !follower.following()) {

            pathActive = false;
            onPathFinished();
        }

        if (stage == Stage.GARDEN2
                && pathActive
                && gardenTimer.seconds() >= GARDEN_TIMEOUT) {

            startPath(toShoot2(), Stage.SHOOT2_PATH);
        }

        if (stage == Stage.WAIT_FLOWER
                && flowerTimer.seconds() >= FLOWER_INTAKE_TIME) {

            intake.setPower(0);
            flower.drive(true);

            startPath(toShoot3(), Stage.SHOOT3_PATH);
        }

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
        telemetry.addData("Holding", follower.holding());

        telemetry.addData("Path Active", pathActive);

        telemetry.addData("Shooting Started", shootingStarted);

        telemetry.addData("Shooter Target RPM", shooter.getTargetRPM());
        telemetry.addData("Shooter Current RPM", shooter.getCurrentRPM());
        telemetry.addData("Shooter Power", shooter.getPower());

        telemetry.addData("Garden Timer", gardenTimer.seconds());
        telemetry.addData("Flower Timer", flowerTimer.seconds());

        telemetry.addData("Park Finished", parkFinished);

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

        if (flower != null) {
            flower.drive(true);
        }
    }
}
