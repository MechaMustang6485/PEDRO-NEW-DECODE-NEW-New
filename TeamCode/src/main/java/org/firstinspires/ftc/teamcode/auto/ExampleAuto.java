package org.firstinspires.ftc.teamcode.auto;



import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.TeleopRev;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Example Auto", group = "Examples")
public class ExampleAuto extends OpMode {

    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;

    public static double HighVelocityShot = 1500;
    public static double LowVelocityShot = 1275;
    public double curTargetVelocity = HighVelocityShot;
    public static double F = 15;//17.5
    public static double P = 200;
    public static int TARGET_ID = 24;
    public static double Lp = 0.02;
    public static double Ld = 0.002;
    public static double MaxPower = 0.5;
    public static double MinPower = 0.05;
    public static double Tolerance = 0.5;

    // Safety Limits
    public static boolean Limits = true;
    public static int MinPo = -7300;
    public static int Maxpo = 6300;

    public static double power = 0.6;


    //do not touch, for turret
    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private String status = "Initializing";
    public static double ARM_UP = 0.3, ARM_DOWN = 0.0;
    private ElapsedTime RevolverTimer = new ElapsedTime();
    private boolean RevovlerMoving = false;
    private int pathState;


    private DcMotorEx shooterT;
    private DcMotorEx shooterB;
    private Servo arm;
    TeleopRev Revolver;
    private DcMotor Intake;
    private Limelight3A limelight;
    private IMU imu;
    private CRServo turretServo;
    private ElapsedTime pidTimers = new ElapsedTime();
    private Path scorePreload;
    private PathChain Path1, Path2, Path3, Path4, Path5,Path6,Path7;

    public void buildPaths() {
        Path1 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(56.000, 8.000),
                                new Pose(58.728, 40.250),
                                new Pose(9.502, 36.237)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        Path2 = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(9.502, 36.237),
                                new Pose(41.994, 8.012)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        Path3 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(41.994, 8.012),
                                new Pose(11.499, 30.893),
                                new Pose(12.583, 12.511)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        Path4 = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(12.583, 12.511),
                                new Pose(7.948, 12.300)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        Path5 = follower.pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(7.948, 12.300),
                                new Pose(20.105, 9.308),
                                new Pose(7.421, 5.263)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
        Path6 = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(7.421, 5.263),
                                new Pose(4.158, 1.789)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();

        Path7 = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                new Pose(4.158, 1.789),
                                new Pose(44.789, 7.105)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
        }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                shooterT.setVelocity(curTargetVelocity);
                shooterB.setVelocity(curTargetVelocity);
                if(actionTimer.getElapsedTimeSeconds() > 2) {
                    if (!RevovlerMoving) {
                        RevolverTimer.reset();
                        RevovlerMoving = true;
                    }
                    double elapsed = RevolverTimer.seconds();
                    if (elapsed < 0.5) {
                        Revolver.setTargetPosition(48);
                        if (elapsed > 0.3 && elapsed < 0.45) arm.setPosition(ARM_UP);
                        else arm.setPosition(ARM_DOWN);
                    } else if (elapsed < 1.0) {
                        Revolver.setTargetPosition(144);
                        if (elapsed > 0.8 && elapsed < 0.95) arm.setPosition(ARM_UP);
                        else arm.setPosition(ARM_DOWN);
                    } else if (elapsed < 1.5) {
                        Revolver.setTargetPosition(240);
                        if (elapsed > 1.3 && elapsed < 1.45) arm.setPosition(ARM_UP);
                        else arm.setPosition(ARM_DOWN);
                    } else {
                        RevovlerMoving = false;
                        arm.setPosition(ARM_DOWN);
                        Revolver.goToSlot(0);
                        setPathState(1);
                    }

                }
                break;

            case 1:

             if (!follower.isBusy()) {
                    Intake.setPower(-1);
                    follower.followPath(Path1,power, true);
                    setPathState(2);
                }
                break;
            case 2:
                if (Revolver.getBallCount() == 3 && !follower.isBusy()) {
                    follower.followPath(Path2, true);

                    if(follower.getPose().getX() > 41.994 && actionTimer.getElapsedTimeSeconds() > 1) {
                        if (!RevovlerMoving) {
                            RevolverTimer.reset();
                            RevovlerMoving = true;
                        }
                        double elapsed = RevolverTimer.seconds();
                        if (elapsed < 0.5) {
                            Revolver.setTargetPosition(240);
                            if (elapsed > 0.3 && elapsed < 0.45) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else if (elapsed < 1.0) {
                            Revolver.setTargetPosition(144);
                            if (elapsed > 0.8 && elapsed < 0.99) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else if (elapsed < 1.5) {
                            Revolver.setTargetPosition(48);
                            if (elapsed > 1.3 && elapsed < 1.45) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else {
                            RevovlerMoving = false;
                            arm.setPosition(ARM_DOWN);
                            Revolver.goToSlot(0);
                            setPathState(3);
                        }

                    }
                }


                break;

            case 3:
              if (!follower.isBusy()) {
                follower.followPath(Path3, true);
                }
                if (!follower.isBusy()){
                    follower.followPath(Path4, true);
                }
                if (!follower.isBusy()){
                    follower.followPath(Path5, true);

                }
                if (!follower.isBusy()){
                    follower.followPath(Path6, true);

                }
                if (!follower.isBusy()){
                    follower.followPath(Path7, true);
                    if(follower.getPose().getX() > 42.895 && actionTimer.getElapsedTimeSeconds() > 1) {
                        if (!RevovlerMoving) {
                            RevolverTimer.reset();
                            RevovlerMoving = true;
                        }
                        double elapsed = RevolverTimer.seconds();
                        if (elapsed < 0.5) {
                            Revolver.setTargetPosition(240);
                            if (elapsed > 0.3 && elapsed < 0.45) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else if (elapsed < 1.0) {
                            Revolver.setTargetPosition(144);
                            if (elapsed > 0.8 && elapsed < 0.95) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else if (elapsed < 1.5) {
                            Revolver.setTargetPosition(48);
                            if (elapsed > 1.3 && elapsed < 1.45) arm.setPosition(ARM_UP);
                            else arm.setPosition(ARM_DOWN);
                        } else {
                            RevovlerMoving = false;
                            arm.setPosition(ARM_DOWN);
                            Revolver.goToSlot(0);
                            setPathState(-1);
                        }
                    }
                }
                break;


        }
    }

    /**
     * These change the states of the paths and actions. It will also reset the timers of the individual switches
     **/
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    /**
     * This is the main loop of the OpMode, it will run repeatedly after clicking "Play".
     **/
    @Override
    public void loop() {

        // These loop the movements of the robot, these must be called continuously in order to work
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        shooterT.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooterB.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        Revolver.update();

        follower.update();
        autonomousPathUpdate();


        runTurretLogic();


        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("elasped",pathTimer.getElapsedTimeSeconds());
        telemetry.addData("Ball count",Revolver.getBallCount());
        telemetry.update();
    }

    /**
     * This method is called once at the init of the OpMode.
     **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        actionTimer = new Timer();
        opmodeTimer.resetTimer();




        follower = Constants.createFollower(hardwareMap);
        Revolver = new TeleopRev(hardwareMap);

        turretServo = hardwareMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(4);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);
        imu.initialize(new IMU.Parameters(orientation));

        Intake = hardwareMap.get(DcMotor.class, "intake");
        // Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotor.Direction.REVERSE);

        shooterT = hardwareMap.get(DcMotorEx.class,"shooterT");
        shooterT.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterT.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        shooterT.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("init complete");

        shooterB = hardwareMap.get(DcMotorEx.class,"shooterB");
        shooterB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterB.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0,0,F);
        shooterB.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        telemetry.addLine("init complete");

        arm = hardwareMap.get(Servo.class, "arm");
        arm.setPosition(0);

        buildPaths();
        follower.setStartingPose(new Pose(56, 8, Math.toRadians(180)));

    }

    private void runTurretLogic() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        limelight.updateRobotOrientation(orientation.getYaw());
        LLResult llResult = limelight.getLatestResult();


        if (llResult != null) {
            double TX = llResult.getTx();
            double power = calculatePID(TX);

            // Safety Limits
            int currentPos = Intake.getCurrentPosition();//the encoder make thing more accuret
            if (Limits) {
                if (currentPos >= Maxpo && power > 0){
                    power = 0;
                }

                else if (currentPos <= MinPo && power < 0){
                    power = 0;
                };
            }

            turretServo.setPower(power);
            status = "Sees" + TARGET_ID;
        } else {
            turretServo.setPower(0);
            status = "Searching";
        }
    }

    private double calculatePID(double error) {
        double deltaTime = pidTimers.seconds();
        if (deltaTime == 0) deltaTime = 0.02;
        pidTimers.reset();

        if (Math.abs(error) < Tolerance) {
            lastError = 0;
            return 0;
        }

        double P = Lp * error;
        double D = Ld * (error - lastError) / deltaTime;
        lastError = error;

        double output = P + D;

        // these are pid constrant
        if (Math.abs(output) < MinPower) {
            output = Math.signum(output) * MinPower;
        }
        return Math.max(-MaxPower, Math.min(MaxPower, output));
    }


    /**
     * This method is called continuously after Init while waiting for "play".
     **/
    @Override
    public void init_loop() {
    }

    /**
     * This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system
     **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        limelight.start();
        pidTimer.reset();
        actionTimer.resetTimer();
        Revolver.setBallCount(3);
        setPathState(0);
    }

    /**
     * We do not use this because everything should automatically disable
     **/
    @Override
    public void stop() {
        limelight.stop();
    }
}