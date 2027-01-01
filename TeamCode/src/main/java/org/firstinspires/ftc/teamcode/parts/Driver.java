package org.firstinspires.ftc.teamcode.parts;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utility.Vector2;
import org.firstinspires.ftc.teamcode.mechanisms.PositionTracker;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

public class Driver {


    public DcMotor frontLeftMotor;
    public DcMotor backLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor backRightMotor;

    public DcMotor intake;

    public DcMotor leftOuttake;
    public DcMotor rightOuttake;
    public DcMotorEx turretOuttake;
    public DcMotor turretEncoder;
    //public Servo outtakeIncline;
    //public CRServo turret;
    public CRServo turret;

    public GoBildaPinpointDriver pinpoint;
    public Servo hood;

    // Calibrate this full-power speed for the turret mechanism.
    private static final double TURRET_DEGREES_PER_SECOND = 30.0;
    private final ElapsedTime turretMoveTimer = new ElapsedTime();
    private double turretMoveDurationSeconds;


    public Servo servoGate;

    public Servo flowerArm;

    public double Kp, Ki, Kd;


    public final double outtakePower = 0.8;
    public final double ticksPerMeter = 1529.0;
    public final double distanceBetweenWheels = 0.495;

    public PositionTracker positionTracker;

    double initYawDegrees;
    double initYawRadians;

    //83.5


    final double turretTicksPerRev = 22088;

    /* NOTES:
    * 500 ticks per wheel rotation
    * Distance between FL & BR wheels: 0.495m
    * Wheel Diameter: 0.104 m
    * Wheel Circumference: 0.327 m
    * 1 tick = 0.000654 m
    * 1 meter = 1529 ticks
     */

    public double GetYawRadians ()
    {
        double radians = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        //radians = ((radians) % twoPi + twoPi) % twoPi;

        return radians;
    }
    Telemetry telemetry;
    IMU imu;
    public Driver(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ));

        imu.initialize(parameters);
        imu.resetYaw();

        initYawDegrees = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        initYawRadians = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        //Control buttons
        frontLeftMotor =  hardwareMap.dcMotor.get("frontLeft");
        backLeftMotor =  hardwareMap.dcMotor.get("backLeft");
        frontRightMotor =  hardwareMap.dcMotor.get("frontRight");
        backRightMotor =  hardwareMap.dcMotor.get("backRight");
        leftOuttake = hardwareMap.get(DcMotor.class, "leftOuttake");
        rightOuttake = hardwareMap.get(DcMotor.class, "rightOuttake");
        turretOuttake = hardwareMap.get(DcMotorEx.class, "turretOuttake");
        // The separate encoder port must be configured with this name in the Robot Controller.
        turretEncoder = hardwareMap.dcMotor.get("frontLeft");

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-4, 7.5, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        relocalizePinpoint();

        //outtakeIncline = hardwareMap.get(Servo.class,"incline");
        //turret = hardwareMap.get(CRServo.class, "turret");
        turret = hardwareMap.get(CRServo.class, "turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        //stopTurret();0
        hood = hardwareMap.get(Servo.class, "hood");
        intake = hardwareMap.dcMotor.get("intake");
        positionTracker = new PositionTracker(this, new Vector2(0, 0));
        servoGate = hardwareMap.get(Servo.class, "servoGate");
        flowerArm = hardwareMap.get(Servo.class, "flowerArm");
        flowerArm.setDirection(Servo.Direction.FORWARD);

        Kp = 1.5;
        Ki = 0;
        Kd = 0;

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftOuttake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightOuttake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretOuttake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretOuttake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        //backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //leftOuttake.setVelocityPIDFCoefficients(20,0,0,11.7);
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        //leftOuttake.setDirection(DcMotorSimple.Direction.REVERSE);
        //rightOuttake.setDirection(DcMotorSimple.Direction.FORWARD);


            }

    public void relocalizePinpoint() {
        pinpoint.resetPosAndIMU();
    }

    public double getTurretOffsetAngleError(double xInches, double yInches) {
        double angle = AngleUnit.normalizeRadians(-turretEncoder.getCurrentPosition() / turretTicksPerRev * Math.PI * 2);
        double targetAngle = Math.atan2(yInches - pinpoint.getPosY(DistanceUnit.INCH), xInches - pinpoint.getPosX(DistanceUnit.INCH))- imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double error = AngleUnit.normalizeRadians(targetAngle - angle);
        return error;
    }

    public void easePower(DcMotor motor, double power, double deltaTime)
    {
        if(motor.getPower() < power) motor.setPower(motor.getPower() + 5 * deltaTime);
        else if (motor.getPower() > power) motor.setPower(motor.getPower() -5 * deltaTime);

        if(Math.abs(motor.getPower() - power) < 0.05) motor.setPower(power);
    }
    public double getFrontLeftDistance()
    {
        return -frontLeftMotor.getCurrentPosition();
    }

    public double getBackRightDistance()
    {
        return -backRightMotor.getCurrentPosition();
    }

    public double[] robotToFieldCentric(double vxRobot, double vyRobot, double cur_angle_degrees)
    {
        double cos = Math.cos(cur_angle_degrees);
        double sin = Math.sin(cur_angle_degrees);

        double vxField = vxRobot * cos + vyRobot * sin;
        double vyField = -vxRobot * sin + vyRobot * cos;

        return new double[] { vxField, vyField };
    }

    public void resetPower()
    {
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);
    }

    /*public void updateTurret() {
        if (turretMoveDurationSeconds > 0 && turretMoveTimer.seconds() >= turretMoveDurationSeconds)
            stopTurret();
    }*/
}