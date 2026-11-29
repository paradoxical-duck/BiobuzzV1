package org.firstinspires.ftc.teamcode.scrimmage3.teleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.PrintData;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.subsystems.TrackingSS;

@TeleOp(group = "A", name = "ducky V2")
public class ParaTeleS3_V2 extends LinearOpMode {
    IntakeSS intakeSS;
    ShooterSS shooterSS;
    TrackingSS trackingSS;
    Follower follower;
    RobotHardware robot = RobotHardware.getInstance();
    public static Pose startPose = new Pose(0, 0, 0);

    RobotHardware.Alliance alliance;

    ElapsedTime rumbleTimer = new ElapsedTime();
    ElapsedTime telemetryTimer = new ElapsedTime();
    ElapsedTime controlTimer = new ElapsedTime();
    public static double controlIntervalMs = 10;
    public static double telemetryIntervalMs = 200;
    public static double joystickDeadband = 0.04;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);

        resetGamepads();
        PrintData.reset();

        alliance = RobotHardware.getAlliance();

        //***subsystems***
        intakeSS = new IntakeSS(robot);
        shooterSS = new ShooterSS(robot);

        follower = Constants.create(hardwareMap);
        startPose = RobotHardware.currentPose != null ? RobotHardware.currentPose : new Pose(0, 0, 0); //todo set pose after auto
        follower.setPose(startPose);

        robot.init(shooterSS, intakeSS);

        while (opModeInInit()) {
            robot.readGamepads(gamepad1, gamepad2);

            alliance = RobotHardware.getAlliance();

            //alliance selection carried over from auto but can still be manually changed
            if (robot.currentGamepad1.left_bumper && !robot.previousGamepad1.left_bumper) {
                alliance = alliance == RobotHardware.Alliance.RED ? RobotHardware.Alliance.BLUE : RobotHardware.Alliance.RED;
            }

            //since red = RobotHardware.isRed() it is carried over from auto by default, however can be manually changed
            RobotHardware.setAlliance(alliance);

            if (robot.currentGamepad1.a && !robot.previousGamepad1.a) {
                startPose = new Pose(0, 0, startPose.heading());
                follower.setPose(startPose);
            }
            else if (robot.currentGamepad1.b && !robot.previousGamepad1.b) {
                startPose = new Pose(141.5, 0, startPose.heading());
                follower.setPose(startPose);
            }
            else if (robot.currentGamepad1.x && !robot.previousGamepad1.x) {
                startPose = new Pose(0, 141.5, startPose.heading());
                follower.setPose(startPose);
            }
            else if (robot.currentGamepad1.y && !robot.previousGamepad1.y) {
                startPose = new Pose(141.5, 141.5, startPose.heading());
                follower.setPose(startPose);
            }

            telemetry.addLine("Initialized");
            telemetry.addLine(RobotHardware.getAlliance() + " alliance active");

            telemetry.addLine("***Starting Pose***");
            telemetry.addLine("A: (0, 0) | B: (141.5, 0)");
            telemetry.addLine("X: (0, 141.5) | Y: (141.5, 141.5)");
            telemetry.addData("Starting X", startPose.x());
            telemetry.addData("Starting Y", startPose.y());
            telemetry.addData("Starting heading", Math.toDegrees(startPose.heading()));

            PrintData.menu(robot.currentGamepad1, robot.previousGamepad1, telemetry);

            telemetry.update();
        }

        trackingSS = new TrackingSS(robot, follower, alliance);

        waitForStart();
        resetGamepads();
        robot.clearBulkCache();

        intakeSS.initBallCount();
        rumbleTimer.reset();
        telemetryTimer.reset();
        controlTimer.reset();
        robot.resetLoopTiming();

        while (opModeIsActive()) {
            if (controlTimer.milliseconds() < controlIntervalMs) {
                idle();
                continue;
            }
            controlTimer.reset();
            robot.clearBulkCache();
            robot.update();
            robot.readGamepads(gamepad1, gamepad2);

            double heading = follower.pose().heading();
            double forward = deadband(-robot.currentGamepad1.left_stick_y);
            double strafe = deadband(-robot.currentGamepad1.left_stick_x);
            double turn = deadband(-robot.currentGamepad1.right_stick_x);
            if (Double.isFinite(heading)) {
                follower.manual(ManualDrive.fieldCentric(forward, strafe, turn, heading));
            }
            else {
                follower.manual(0, 0, 0);
            }
            follower.update();

            if (robot.currentGamepad2.x && !robot.previousGamepad2.x) {
                follower.setPose(new Pose(alliance == RobotHardware.Alliance.RED ? 0 : 141.5, 0, follower.pose().heading()));
                trackingSS.resetSelectedHive();
            }

            if (robot.currentGamepad2.b && !robot.previousGamepad2.b) {
                follower.setPose(new Pose(alliance == RobotHardware.Alliance.RED ? 0 : 141.5, 141.5, follower.pose().heading()));
                trackingSS.resetSelectedHive();
            }

            if (robot.currentGamepad2.back && !robot.previousGamepad2.back) {
                trackingSS.toggleSelectedHive();
            }

            if (robot.currentGamepad2.start && !robot.previousGamepad2.start) {
                trackingSS.togglePollenTracking(shooterSS);
            }

            trackingSS.updatePollenTurretTracking(shooterSS);

            if (robot.currentGamepad1.back && !robot.previousGamepad1.back) {
                shooterSS.resetShooting(intakeSS);
            }
            else {
                intakeSS.updateBallCount(shooterSS.isShooting());

                if ((robot.currentGamepad1.left_trigger > 0.3 && robot.previousGamepad1.left_trigger <= 0.3)
                        || (robot.currentGamepad2.a && !robot.previousGamepad2.a)) {
                    shooterSS.startShooting(intakeSS);
                }

                //todo intake logic
                if (robot.currentGamepad1.right_trigger > 0.3 && robot.previousGamepad1.right_trigger <= 0.3) {
                    intakeSS.toggleIntake(IntakeSS.IntakeMode.ON, shooterSS.getShootingMode());
                }

                if (robot.currentGamepad1.x && !robot.previousGamepad1.x) {
                    intakeSS.toggleIntake(IntakeSS.IntakeMode.REVERSE, shooterSS.getShootingMode());
                }

                shooterSS.updateShooting(intakeSS);
            }

            intakeSS.updateIntake(shooterSS.getShootingMode());

            if (robot.currentGamepad1.dpad_up && !robot.previousGamepad1.dpad_up) {
                intakeSS.toggleFlowerRamp();
            }

            if (intakeSS.getBallCount() == IntakeSS.Count.FOUR && trackingSS.isTurretAligned()) {
                if (!gamepad1.isRumbling() || rumbleTimer.milliseconds() >= 400) {
                    gamepad1.rumble(500);
                    rumbleTimer.reset();
                }
            }
            else if (gamepad1.isRumbling()) {
                gamepad1.stopRumble();
            }

            if (telemetryTimer.milliseconds() >= telemetryIntervalMs) {
                telemetryTimer.reset();
                PrintData.print(robot, follower, intakeSS, shooterSS, null, trackingSS.trackingEnabled(shooterSS), shooterSS.shooterEnabled(), intakeSS.getBallCountValue(), telemetry);

                telemetry.addLine("***Shooting Sequence***");
                telemetry.addData("Shooting Mode", shooterSS.getShootingMode());
                telemetry.addData("Mode Time (ms)", shooterSS.getShootingModeTime());
                telemetry.addData("Peak Loop (ms)", robot.peakLoopTimeMs);
                telemetry.addData("Intake Mode", intakeSS.getIntakeMode());
                telemetry.addData("Intake State", intakeSS.getIntakeState());
                telemetry.addData("Intake 1 Power", robot.intake1.getPower());
                telemetry.addData("Intake 2 Power", robot.intake2.getPower());
                telemetry.addData("Lock State", shooterSS.getLockState());

                telemetry.addLine("***Turret Alignment***");
                telemetry.addData("Turret Aligned", trackingSS.isTurretAligned());
                telemetry.addData("Turret Reachable", TrackingSS.reachablePollen);
                telemetry.addData("Turret Alignment Error", TrackingSS.turretAlignmentError);

                telemetry.update();
            }
        }

        gamepad1.stopRumble();
        intakeSS.stopIntake();
        shooterSS.updateState(ShooterSS.ShooterState.INIT);
        shooterSS.updateState(ShooterSS.LockState.LOCKED);
        trackingSS.resetSelectedHive();
    }

    double deadband(double value) {
        return Math.abs(value) <= joystickDeadband ? 0 : Math.copySign((Math.abs(value) - joystickDeadband) / (1 - joystickDeadband), value);
    }

    public void resetGamepads() {
        robot.currentGamepad1.copy(gamepad1);
        robot.previousGamepad1.copy(gamepad1);
        robot.currentGamepad2.copy(gamepad2);
        robot.previousGamepad2.copy(gamepad2);
    }
}