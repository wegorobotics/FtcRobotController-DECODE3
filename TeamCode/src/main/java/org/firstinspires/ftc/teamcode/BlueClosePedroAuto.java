package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name="BlueClosePedroAuto")
public class BlueClosePedroAuto extends OpMode {

    int shotsToFire = 3;
    boolean secondTime = false;
    boolean thirdTime = false;

    private enum LaunchState {
        IDLE,
        PREPARE,
        LAUNCH,
    }

    private ElapsedTime shotTimer = new ElapsedTime();
    private ElapsedTime feederTimer = new ElapsedTime();

    final double LAUNCHER_TARGET_VELOCITY = 1490;
    final double LAUNCHER_MIN_VELOCITY = 1480;

    final double INTAKE_TARGET_VELOCITY = 40;

    final double FEED_TIME = 0.22;
    final double TIME_BETWEEN_SHOTS = 1;

    private DcMotorEx intake_motor = null;
    private DcMotorEx launch_motor = null;
    private CRServo left_servo = null;
    private CRServo right_servo = null;

    LaunchState launchState;






    private Follower follower;

    private Timer pathTimer, opModeTimer;

    public enum PathState {
        DRIVE_STARTPOS_SHOOTPOS,
        SHOOT_PRELOAD,
        WAIT_FOR_LAUNCH,
        DRIVE_SHOOTPOS_TURNPOS,
        DRIVE_TURNPOS_PICKUPPOS,
        DRIVE_PICKUPPOS_SHOOTPOS,
        DRIVE_SHOOTPOS_TURNPOS2,
        DRIVE_TURNPOS2_PICKUPPOS2,
        DRIVE_PICKUPPOS2_SHOOTPOS,
        DRIVE_LEAVE
    }

    PathState pathState;

    private final Pose startPose = new Pose(19.902439024390244, 122.92682926829268, Math.toRadians(135));
    private final Pose shootPose = new Pose(59.00487804878048, 84.29268292682929, Math.toRadians(218));
    private final Pose turnPose = new Pose(42.96980461811724, 83.89342806394316, Math.toRadians(180));
    private final Pose pickupPose = new Pose(19.438721136767317, 83.89342806394316, Math.toRadians(180));
    private final Pose turnPose2 = new Pose(42.96980461811724, 60.10657193605684, Math.toRadians(180));
    private final Pose pickupPose2 = new Pose(19.182948490230906, 59.85079928952041, Math.toRadians(180));

    private PathChain driveStartPosShootPos;
    private PathChain driveShootPosTurnPos;
    private PathChain driveTurnPosPickupPos;
    private PathChain drivePickupPosShootPos;
    private PathChain driveShootPosTurnPos2;
    private PathChain driveTurnPos2PickupPos2;
    private PathChain drivePickupPos2ShootPos;

    public void buildPaths() {
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();
        driveShootPosTurnPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, turnPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), turnPose.getHeading())
                .build();
        driveTurnPosPickupPos = follower.pathBuilder()
                .addPath(new BezierLine(turnPose, pickupPose))
                .setLinearHeadingInterpolation(turnPose.getHeading(), pickupPose.getHeading())
                .build();
        drivePickupPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(pickupPose, shootPose))
                .setLinearHeadingInterpolation(pickupPose.getHeading(), shootPose.getHeading())
                .build();
        driveShootPosTurnPos2 = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, turnPose2))
                .setLinearHeadingInterpolation(shootPose.getHeading(), turnPose2.getHeading())
                .build();
        driveTurnPos2PickupPos2 = follower.pathBuilder()
                .addPath(new BezierLine(turnPose2, pickupPose2))
                .setLinearHeadingInterpolation(turnPose2.getHeading(), pickupPose2.getHeading())
                .build();
        drivePickupPos2ShootPos = follower.pathBuilder()
                .addPath(new BezierLine(pickupPose2, shootPose))
                .setLinearHeadingInterpolation(pickupPose2.getHeading(), shootPose.getHeading())
                .build();
    }



    public void statePathUpdate() {
        switch(pathState) {
            case DRIVE_STARTPOS_SHOOTPOS:
                follower.followPath(driveStartPosShootPos, 1, true);
                setPathState(PathState.SHOOT_PRELOAD);
                break;
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    launch(true);
                    pathState = PathState.WAIT_FOR_LAUNCH;
                }
                break;
            case WAIT_FOR_LAUNCH:
                if(launch(false)) {
                    shotsToFire -= 1;
                    if(shotsToFire > 0) {
                        pathState = PathState.SHOOT_PRELOAD;
                    } else {
                        launch_motor.setVelocity(0);
                        if (secondTime) {
                            secondTime = false;
                            pathState = PathState.DRIVE_SHOOTPOS_TURNPOS2;
                        } else if (thirdTime) {
                            pathState = PathState.DRIVE_LEAVE;
                        } else {
                            pathState = PathState.DRIVE_SHOOTPOS_TURNPOS;
                        }
                    }
                }
                break;
            case DRIVE_SHOOTPOS_TURNPOS:
                if (!follower.isBusy()) {
                    follower.followPath(driveShootPosTurnPos, 0.9, true);
                    pathState = PathState.DRIVE_TURNPOS_PICKUPPOS;
                    break;
                }
            case DRIVE_TURNPOS_PICKUPPOS:
                if (!follower.isBusy()) {
                    intake_motor.setVelocity(INTAKE_TARGET_VELOCITY);
                    follower.followPath(driveTurnPosPickupPos, 0.3, true);
                    pathState = PathState.DRIVE_PICKUPPOS_SHOOTPOS;
                    break;
                }
            case DRIVE_PICKUPPOS_SHOOTPOS:
                if (!follower.isBusy()) {
                    intake_motor.setVelocity(0);
                    follower.followPath(drivePickupPosShootPos, 0.9, true);
                    shotsToFire = 3;
                    secondTime = true;
                    pathState = PathState.SHOOT_PRELOAD;
                    break;
                }
            case DRIVE_SHOOTPOS_TURNPOS2:
                if (!follower.isBusy()) {
                    follower.followPath(driveShootPosTurnPos2, 0.9, true);
                    pathState = PathState.DRIVE_TURNPOS2_PICKUPPOS2;
                    break;
                }
            case DRIVE_TURNPOS2_PICKUPPOS2:
                if (!follower.isBusy()) {
                    intake_motor.setVelocity(INTAKE_TARGET_VELOCITY);
                    follower.followPath(driveTurnPos2PickupPos2, 0.3, true);
                    pathState = PathState.DRIVE_PICKUPPOS2_SHOOTPOS;
                    break;
                }
            case DRIVE_PICKUPPOS2_SHOOTPOS:
                if (!follower.isBusy()) {
                    intake_motor.setVelocity(0);
                    follower.followPath(drivePickupPos2ShootPos, 0.8, true);
                    shotsToFire = 3;
                    thirdTime = true;
                    pathState = PathState.SHOOT_PRELOAD;
                    break;
                }
            case DRIVE_LEAVE:
                if (!follower.isBusy()) {
                    follower.followPath(driveShootPosTurnPos2, 1, true);
                    break;
                }
            default:
                telemetry.addLine("No Command");
                break;
        }
    }




    boolean launch(boolean shotRequested){
        switch (launchState) {
            case IDLE:
                if (shotRequested) {
                    launchState = LaunchState.PREPARE;
                    shotTimer.reset();
                }
                break;
            case PREPARE:
                launch_motor.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (launch_motor.getVelocity() > LAUNCHER_MIN_VELOCITY){
                    launchState = LaunchState.LAUNCH;
                    left_servo.setPower(1);
                    right_servo.setPower(1);
                    feederTimer.reset();
                }
                break;
            case LAUNCH:
                if (feederTimer.seconds() > FEED_TIME) {
                    left_servo.setPower(0);
                    right_servo.setPower(0);

                    if(shotTimer.seconds() > TIME_BETWEEN_SHOTS){
                        launchState = LaunchState.IDLE;
                        return true;
                    }
                }
        }
        return false;
    }








    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_STARTPOS_SHOOTPOS;
        pathTimer = new Timer();
        opModeTimer = new Timer();
        opModeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);

        buildPaths();
        follower.setPose(startPose);





        launchState = LaunchState.IDLE;

        intake_motor = hardwareMap.get(DcMotorEx.class, "intake_motor");
        launch_motor = hardwareMap.get(DcMotorEx.class, "launch_motor");
        left_servo = hardwareMap.get(CRServo.class, "left_servo");
        right_servo = hardwareMap.get(CRServo.class, "right_servo");

        launch_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launch_motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(300,0,0,10));

        right_servo.setDirection(DcMotorSimple.Direction.REVERSE);
        launch_motor.setDirection(DcMotorEx.Direction.REVERSE);
        intake_motor.setDirection(DcMotorEx.Direction.REVERSE);

        launch_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        right_servo.setPower(0);
        left_servo.setPower(0);
    }

    public void start() {
        opModeTimer.resetTimer();
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("path time", pathTimer.getElapsedTimeSeconds());
    }

}
