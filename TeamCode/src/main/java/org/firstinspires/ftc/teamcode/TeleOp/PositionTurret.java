package org.firstinspires.ftc.teamcode.TeleOp;






import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.R;


@Config//important
@TeleOp
public class PositionTurret extends OpMode {
    private PIDFController controller;//important

    public static double p = 0.00026, i = 0.0000000001, d= 0.000000001;
    public static double f = 0.0000001 ;

    private final double ticks_in_degree = 700/ 180.0;//changes depending on the motor

    public static int targetPosition = 0;
    private CRServo turretServo;

    private DcMotor Intake;

    private Limelight3A limelight;
    private IMU imu;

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



    //do not touch, for turret
    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private String status = "Initializing";


    @Override
    public void init(){
        controller = new PIDController(p, i, d);


        turretServo = hardwareMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);



        Intake = hardwareMap.get(DcMotorEx.class, "intake");
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotor.Direction.REVERSE);


        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);


        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);
        imu.initialize(new IMU.Parameters(orientation));

    }

    @Override
    public void start() {
        limelight.start();



    }


    @Override
    public void loop(){
        runTurretLogic();
        controller.setPIDF(0,0,0,0);
        int revpose = Intake.getCurrentPosition();
        double pid = controller.calculate(revpose, targetPosition);//math
        double ff = Math.cos(Math.toRadians(targetPosition / ticks_in_degree)) * f;//math

        controller.setTolerance(0.5);//makes more accurete
        controller.atSetPoint();//this always paired with setTolerance
        double Power = pid + ff;//math that sets the power
        telemetry.addData("pose1",revpose);

        if (controller.atSetPoint()){
            turretServo.setPower(0);
        }

        if (gamepad1.b){
            turretServo.setPower(Power);
            controller.setPIDF(p, i, d, f);
            targetPosition = 8000;
        }
        updateTelemetry();


    }

    @Override
    public void stop() {
        limelight.stop();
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
                if (currentPos >= Maxpo && power > 0) {
                    power = 0;
                } else if (currentPos <= MinPo && power < 0) {
                    power = 0;
                }
                ;
            }

            turretServo.setPower(power);
            status = "Sees" + TARGET_ID;
        } else {
            turretServo.setPower(0);
            status = "Searching";
        }

        if (gamepad1.a) {
            Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
    private double calculatePID(double error) {
        double deltaTime = pidTimer.seconds();
        if (deltaTime == 0) deltaTime = 0.02;
        pidTimer.reset();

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

    private void updateTelemetry() {
        telemetry.addData("Turret Pos", Intake.getCurrentPosition());
        telemetry.addData("Turret Power", turretServo.getPower());
        telemetry.addData("Target",targetPosition);
        telemetry.update();
    }
}


