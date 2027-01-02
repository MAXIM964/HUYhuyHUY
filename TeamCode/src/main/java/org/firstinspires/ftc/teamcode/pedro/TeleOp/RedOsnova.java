
package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter.Shooter;

import org.firstinspires.ftc.teamcode.pedro.RedTurels.TurretTeleOp;

@TeleOp(name = "RedOsnova")
public class RedOsnova extends OpMode {

    private Shooter shooter;
    private ShooterAutoLUT shooterAutoLUT;
    private ShooterAutoLUT.Solution shooterSolution;

    private Intake intake;
    private Koleska koleska;
    private Flower flower;
    private TurretTeleOp turretTeleOp;

    private boolean sostFlower = false;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void init() {

        shooter = new Shooter();
        shooter.init(hardwareMap);

        shooterAutoLUT = new ShooterAutoLUT();

        intake = new Intake(hardwareMap);
        koleska = new Koleska(hardwareMap);
        flower = new Flower(hardwareMap);

        turretTeleOp = new TurretTeleOp(hardwareMap, koleska);

        telemetry.addLine("Robot initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        // ==============================
        // ODOMETRY
        // ==============================

        koleska.update();

        Pose pose = koleska.getPose();

        // ==============================
        // SHOOTER AUTO LUT
        // ==============================

        boolean shooting = gamepad1.right_trigger > 0.1;

        if (shooting) {

            shooterSolution = shooterAutoLUT.calculate(pose);

            if (shooterSolution != null &&
                    shooterSolution.params != null) {

                shooter.setShotParameters(
                        shooterSolution.params.velocity,
                        shooterSolution.params.servoPosition,
                        shooterSolution.params.kP,
                        shooterSolution.params.kV
                );
            }

        } else {

            shooterSolution = null;
            shooter.setTargetRPM(0);
        }

        // ==============================
        // SHOOTER SERVO
        // ==============================

        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;

        if (dpadUp && !previousDpadUp) {
            shooter.moveServo(Shooter.SERVO_STEP);
        }

        if (dpadDown && !previousDpadDown) {
            shooter.moveServo(-Shooter.SERVO_STEP);
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;

        // ==============================
        // SHOOTER UPDATE
        // ==============================

        shooter.read();
        shooter.update();
        shooter.write();

        // ==============================
        // INTAKE
        // ==============================

        intake.drive(
                gamepad1.right_bumper,
                gamepad1.left_bumper,
                gamepad1.left_trigger,
                gamepad1.dpad_left,
                telemetry
        );

        // ==============================
        // TURRET
        // ==============================

        turretTeleOp.update(gamepad1.y, telemetry);

        // ==============================
        // DRIVETRAIN
        // ==============================

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        if (Math.abs(forward) < 0.05 &&
                Math.abs(strafe) < 0.05 &&
                Math.abs(turn) < 0.05) {

            koleska.Stop();

        } else {

            koleska.drive(forward, strafe, turn);
        }

        // ==============================
        // FLOWER
        // ==============================

        if (gamepad1.xWasPressed()) {
            sostFlower = !sostFlower;
            flower.drive(sostFlower);
        }

        // ==============================
        // TELEMETRY
        // ==============================

        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(pose.heading())
        );

        if (shooterSolution != null) {

            telemetry.addData(
                    "Shooter Target",
                    shooterSolution.targetName
            );

            telemetry.addData(
                    "Distance (m)",
                    shooterSolution.distanceMeters
            );

            telemetry.addData(
                    "Distance (in)",
                    shooterSolution.distanceInches
            );
        }

        telemetry.addData("Flower", sostFlower);

        telemetry.addData(
                "Shooter Target RPM",
                shooter.getTargetRPM()
        );

        telemetry.addData(
                "Shooter Current RPM",
                shooter.getCurrentRPM()
        );

        telemetry.addData(
                "Shooter Power",
                shooter.getPower()
        );

        telemetry.addData(
                "Servo Position",
                shooter.getServoPosition()
        );

        shooter.sendPanelsTelemetry(telemetry);

        telemetry.update();
    }

    @Override
    public void stop() {

        shooter.stop();
        intake.setPower(0);
        koleska.Stop();
        turretTeleOp.stop();
    }
}
