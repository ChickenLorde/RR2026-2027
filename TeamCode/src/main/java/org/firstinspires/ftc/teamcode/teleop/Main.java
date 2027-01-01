package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utility.Time;

import org.firstinspires.ftc.teamcode.mechanisms.ColorSensor;
import org.firstinspires.ftc.teamcode.parts.Driver;
import org.firstinspires.ftc.teamcode.subsystems.PidControl;

import java.util.Locale;

@TeleOp(name = "Main TeleOp (RED)",group = "Competition Modes")
public class Main extends LinearOpMode {
    //Busy-wait for the requested duration; currently unused.
    public void waitSeconds(double seconds) {
        long startTime = System.currentTimeMillis();
        while(true)
            if (System.currentTimeMillis() - startTime >= seconds * 1000)
                return;
    }
    double power = 1; //Drive power multiplier; D-pad adjustment below is disabled
    int prevOuttakeTicks = 0; //Previous outtake encoder reading for the velocity calculation
    Time time = new Time(); //Timer helper: provides getTimer(), resetTime() and getDeltaTime()

    public Driver drive; //Hardware container: motors, servos and position tracker


    //Assumed servo travel in degrees corresponding to a position change from 0.0 to 1.0
    static final double SERVO_RANGE_DEGREES = 180;
    //Target angles in degrees - tune these
    static final double nectarAngle = 300; //Backplate target when B is pressed (clamped to the servo range)
    static final double pollenAngle = -300; //Backplate target when Y is pressed (clamped to the servo range)
    static final double INCLINE_DEGREES = 15; //Incline change per D-pad up/down press
    static final double FLOWER_DOWN_DEGREES = 13; //Flower target when lowered
    static final double TURRET_DEGREES = 30; //Estimated turret rotation per D-pad press
    static final double FLOWER_UP_DEGREES = 220  ; //Flower target when raised
    static final double OUTTAKE_RUN_SECONDS = 5.0; //Duration of each timed outtake run
    boolean prevDpadUp = false; //D-pad up state last loop, used to detect a new press
    boolean prevDpadDown = false; //D-pad down state last loop, used to detect a new press
    boolean prevX = false; //Previous X state, used to detect a new press
    boolean flowersDown = false; //Current flower target; starts raised

    double transferTargetPower = 0.30;
    double turretTargetVelocity = 1500;
    boolean wasLeftDPadPressed = false;
    boolean wasRightDPadPressed = false;

    //55.9, power: 1700, angle: 135
    //45, power: 1590, angle: 0
    double outtakeVelocity = 0;

    //Backplate angles are relative to the servo's center: 0 = middle, +/- = either side (clamped to +/- half the range)
    static double centeredAngleToPosition(double degrees) {
        return Math.max(0, Math.min(1, 0.5 + degrees / SERVO_RANGE_DEGREES));
    }

    //Converts an angle in degrees to a servo position (0.0 - 1.0), clamped to the valid range
    static double angleToPosition(double degrees) {
        return Math.max(0, Math.min(1, degrees / SERVO_RANGE_DEGREES));
    }

    public double backplateServoPosition; //Current backplate target angle, in degrees
    public double inclineServoPosition; //Current incline target angle, in degrees

    private double lastBackplateIncrement;
    private final double backplateIncrementDeadzone = 12;

    //far angle 135
    //far power 1670

    public enum AimMode {
        MANUAL, HIVE
    }

    public enum IntakeMode {
        NECTAR, POLLEN
    }

    public enum Alliance {
        RED, BLUE
    }

    private AimMode[] aimModeValues = AimMode.values();

    protected Alliance alliance = Alliance.RED;

    public AimMode aimMode = AimMode.MANUAL;
    public double turretTargetXPos = 0;
    public double turretTargetYPos = 0;
    public IntakeMode intakeMode = IntakeMode.POLLEN;

    PidControl hiveAimPid = new PidControl(0.06, 0, 0.0);


    //public AprilTagWebcam webCam = new AprilTagWebcam();
    public ColorSensor colorSensor = new ColorSensor();

    private double colorSensorUpdateTimer;
    private boolean displayDebug = true;

    private double absolutePowerPercent = 1;
    public double turretPositionDebug = 0;

    final double RED_HIVE_X = 3.5;
    final double RED_HIVE_CLOSE_Y = 42.69;
    final double RED_HIVE_FAR_Y = 83.5;

    //22000 ticks = 1 rev of turret

    public void runOpMode() throws InterruptedException {

        //Driver holds the motors, servos and position tracker; map the flower servos separately
        drive = new Driver(hardwareMap, telemetry);
        PidControl pid = new PidControl(1,0,0);
        double lastTargetY = 0;

        initializeMechanisms();

        //Start both servos at 0 degrees
        backplateServoPosition = 0;
        inclineServoPosition = 135;


        aimMode = AimMode.MANUAL;

        boolean prevA = false;

        while(!isStarted() && !isStopRequested()) {
            /*telemetry.addData("Alliance",alliance.toString());
            boolean aPressed = gamepad1.a;
            if(aPressed && !prevA) {
                if(alliance == Alliance.BLUE) alliance = Alliance.RED;
                else alliance = Alliance.BLUE;
            }
            prevA = aPressed;
            telemetry.update();*/
        }

        drive.turret.setPower(0);
        flowersDown = false;
        prevA = false;

        //Left bumpoer: intake, left trigger: transfer + flywheel, right bumper: transfer


        try {
        while(opModeIsActive())
        {
            //drive.turret.setPower(gamepad1.dpad_up ? 0.15 : 0);
            time.update();
            //drive.updateTurret();
            colorSensorUpdateTimer += time.getDeltaTime();
            //Each bumper contributes positive power to the intake.
            drive.intake.setPower((gamepad1.left_bumper ? 1 : 0) - (gamepad1.right_trigger > 0.2 ? 1 : 0));
            double transferPower = (gamepad1.left_trigger > 0.2 || gamepad1.right_bumper ? 0.25 : 0) - gamepad1.right_trigger > 0.2 ? 0.25 : 0;
            double turretPower = gamepad1.left_trigger > 0.2 ? turretTargetVelocity : 0;
            //if(gamepad1.right_stick_button) transferPower = -transferTargetPower;
            drive.leftOuttake.setPower(-transferPower);
            drive.rightOuttake.setPower(transferPower);
            //drive.turretOuttake.setVelocity(turretPower);
            if(gamepad1.leftStickButtonWasPressed()) {
                displayDebug = !displayDebug;
            }

            boolean dpadL = gamepad1.dpad_left;
            boolean dpadR = gamepad1.dpad_right;

            /*if(dpadL && !wasLeftDPadPressed) {
                wasLeftDPadPressed = true;
                absolutePowerPercent = Math.min(3500, absolutePowerPercent - 0.1);
            }
            if(dpadR && !wasRightDPadPressed) {
                wasRightDPadPressed = true;
                absolutePowerPercent = Math.max(0, absolutePowerPercent + 0.1);
            }*/
            wasLeftDPadPressed = dpadL;
            wasRightDPadPressed = dpadR;

            //A starts or restarts the timed outtake run; holding A does not restart the timer.
            boolean aPressed = gamepad1.a;
            if (aPressed && !prevA) {

                aimMode = aimModeValues[(aimMode.ordinal() + 1) % aimModeValues.length];
                drive.servoGate.setPosition(aimMode == AimMode.HIVE ? 0.2 : 0.8);
                if(aimMode == AimMode.HIVE)
                    hiveAimPid.reset();
            }
            prevA = aPressed;
            //Backplate servo
            //Y / B set the target angle (degrees); it is converted to 0-1 and sent to the servo
            if(gamepad1.y) intakeMode = IntakeMode.POLLEN;
            if(gamepad1.b) intakeMode = IntakeMode.NECTAR;

            switch(intakeMode) {
                case POLLEN: backplateServoPosition = pollenAngle; break;
                case NECTAR: backplateServoPosition = nectarAngle; break;
            }

            //Incline servo
            //D-pad up/down: each new press (not hold, via prev flags) adds/subtracts INCLINE_STEP_DEGREES,
            //then the angle is clamped to 0 - SERVO_RANGE_DEGREES
            if(gamepad1.dpad_up && !prevDpadUp) inclineServoPosition += INCLINE_DEGREES;
            if(gamepad1.dpad_down && !prevDpadDown) inclineServoPosition -= INCLINE_DEGREES;
            inclineServoPosition = Math.max(0, Math.min(SERVO_RANGE_DEGREES, inclineServoPosition));
            prevDpadUp = gamepad1.dpad_up;
            prevDpadDown = gamepad1.dpad_down;

            //Far: 0.1

            //drive.hood.setPosition(centeredAngleToPosition(backplateServoPosition));
            //Each new X press toggles both flowers between their up and down targets.
            if (gamepad1.x && !prevX) flowersDown = !flowersDown;
            prevX = gamepad1.x;
            double flowerPosition = angleToPosition(
                    flowersDown ? FLOWER_DOWN_DEGREES : FLOWER_UP_DEGREES);
            drive.flowerArm.setPosition(flowerPosition);

            //region driving
                //Mecanum drive: left stick = forward/back + strafe, right stick = rotation.
                //Wheel powers are scaled down if any would exceed 1, then multiplied by power and eased
                double x_speed = gamepad1.left_stick_x; //Strafe input
                double y_speed = -gamepad1.left_stick_y; //Forward/back input
                double rot = -gamepad1.right_stick_x; //Rotation input

            drive.pinpoint.update();
                if(aimMode == AimMode.HIVE) {
                    /*if(gamepad1.dpadLeftWasPressed())
                        turretTargetYPos += 6;
                    if(gamepad1.dpadRightWasPressed())
                        turretTargetYPos -= 6;
                    if(gamepad1.dpadUpWasPressed())
                        turretTargetXPos += 6;
                    if(gamepad1.dpadDownWasPressed())
                        turretTargetXPos -= 6;*/
                    //turretPositionDebug = turretPositionDebug % 1.0;
                        /*drive.turret.setPower(3);
                    if(gamepad1.dpad_right)
                        drive.turret.setPower(-3);*/

                    double distanceClose = Math.sqrt(Math.pow(RED_HIVE_X - drive.pinpoint.getPosX(DistanceUnit.INCH), 2) + Math.pow(RED_HIVE_CLOSE_Y - drive.pinpoint.getPosY(DistanceUnit.INCH), 2));
                    double distanceFar = Math.sqrt(Math.pow(RED_HIVE_X - drive.pinpoint.getPosX(DistanceUnit.INCH), 2) + Math.pow(RED_HIVE_FAR_Y - drive.pinpoint.getPosY(DistanceUnit.INCH), 2));

                    double targetY = distanceClose < distanceFar ? RED_HIVE_CLOSE_Y : RED_HIVE_FAR_Y;
                    if(lastTargetY != targetY) {
                        lastTargetY = targetY;
                        pid.reset();
                    }
                    drive.turret.setPower(Range.clip(hiveAimMode(pid, RED_HIVE_X, targetY), -0.4, 0.4));
                    //drive.turretAngular.setPosition((drive.turretAngular.getPosition() + headingError) % 360);
                }
            //drive.turretAngular.setPosition(0.5);
                if(gamepad1.dpadLeftWasPressed()) drive.hood.setPosition(drive.hood.getPosition() + 0.1);
            if(gamepad1.dpadRightWasPressed()) drive.hood.setPosition(drive.hood.getPosition() - 0.1);

            double curAngle = drive.GetYawRadians();
                //drive.positionTracker.getDirection();
                double[] fieldXY = drive.robotToFieldCentric(x_speed, y_speed, curAngle);

                double field_xspeed = fieldXY[0];
                double field_yspeed = fieldXY[1];

                // Change the variables here so we don't have to change them below
                x_speed = field_xspeed;
                y_speed = field_yspeed;

                double motorPower = 1.0; //Fixed max power scale
                double denominator = Math.max(Math.abs(y_speed) + Math.abs(x_speed) + Math.abs(rot), 1); //Scales powers so none exceed 1
                //Per-wheel power before the power multiplier
                double frontLeftPower = (y_speed + x_speed + rot) / denominator * motorPower;
                double backLeftPower = (y_speed - x_speed + rot) / denominator * motorPower;
                double frontRightPower = (y_speed - x_speed - rot) / denominator * motorPower;
                double backRightPower = (y_speed + x_speed - rot) / denominator * motorPower;

                drive.frontLeftMotor.setPower(frontLeftPower * power);
                drive.frontRightMotor.setPower(frontRightPower * power);
                drive.backLeftMotor.setPower(backLeftPower * power);
                drive.backRightMotor.setPower(backRightPower * power);

                //Update heading and x/y position, then show them on telemetry
                drive.positionTracker.updateDirection();
                drive.positionTracker.updatePosition();



                //Estimate outtake encoder speed from the change in ticks since the last loop.
                int outtakeTicks = drive.leftOuttake.getCurrentPosition();
                transferPower = (outtakeTicks - prevOuttakeTicks) / time.getDeltaTime();
                prevOuttakeTicks = outtakeTicks;
            //endregion

            //drive.turret.setPower(0.3);

            if(displayDebug) {
                telemetry.addData("Alliance",alliance.toString());
                telemetry.addLine(String.format(Locale.ROOT,"X (in): %.2f, Y (in): %.2f, Heading (deg): %.2f",drive.pinpoint.getPosX(DistanceUnit.INCH), drive.pinpoint.getPosY(DistanceUnit.INCH), drive.pinpoint.getHeading(AngleUnit.DEGREES)));
                //Driver Station telemetry
                telemetry.addData("Wheel Motor Power", power);
                telemetry.addData("Outtake Power", transferTargetPower);
                telemetry.addData("Absolute Outtake Power Percent", absolutePowerPercent);
                /*telemetry.addData("Outtake Power: ", drive.outtake.getPower());
                //telemetry.addData("Outtake ticks: ", outtakeTicks);
                //telemetry.addData("Prev outtake ticks: ", prevOuttakeTicks);
                //telemetry.addData("deltaTime ", time.getDeltaTime());
                //telemetry.addData("Outtake velocity", outtakeVelocity);
                //telemetry.addData("Incline",drive.outtakeIncline.getPosition());
                //telemetry.addData("Backplate",drive.outtakeBackplate.getPosition()); */
                //This is the commanded angle relative to center, not measured servo feedback.
                telemetry.addData("Backplate commanded angle (degrees)",inclineServoPosition);
                telemetry.addData("Flowers", flowersDown ? "Down" : "Up");
                telemetry.addData("Aim Mode", aimMode);
                telemetry.addData("Heading error (deg)", Math.toDegrees(drive.getTurretOffsetAngleError(0, 0)));
                telemetry.addData("Turret Position", drive.turretEncoder.getCurrentPosition());
                telemetry.addData("Turret Direction", AngleUnit.normalizeDegrees(drive.turretEncoder.getCurrentPosition() / 21900.0 * 360));
                //telemetry.addData("rot", headingError);
                telemetry.addData("Hood pos", drive.hood.getPosition());
                telemetry.addData("Servo gate Pos", drive.servoGate.getPosition());
                telemetry.addData("Turret outtake mode", drive.turretOuttake.getMode().toString());
                if(aimMode == AimMode.HIVE) {
                    telemetry.addLine(String.format(Locale.ROOT, "Turret Target X (in): %.2f, Y (in): %.2f",turretTargetXPos, turretTargetYPos));
                }
                //telemetry.addData("Turret Position", drive.turretAngular.getPosition());
                //telemetry.addData("Last Bearing", webCam.getBearing());
                //telemetry.addData("Cam FPS", webCam.getFps());
                /*if (drive.intake.getPower() > 0.1 || colorSensorUpdateTimer > 0.33)
                    updateColorSensor();*/
                updateWebcam();
            } else {
                telemetry.addData("Aim Mode", aimMode);
                telemetry.addLine();
                telemetry.addLine("Left Joystick: (Drive)");
                telemetry.addLine("Right Joystick: (Turn)");
                telemetry.addLine("A: (Toggle Aim Mode)");
                telemetry.addLine("Y: (Intake Mode: Pollen)");
                telemetry.addLine("B: (Intake Mode: Nectar)");
                telemetry.addLine("X: (Toggle Flower Ramp)");
                telemetry.addLine("Left Bumper: (Intake & Outtake)");

                telemetry.addLine("Left Trigger: (Intake)");
                telemetry.addLine("Right Trigger: (Outtake)");
                telemetry.addLine("Right Bumper: (Intake Reverse)");
                telemetry.addLine("D-Pad Vertical: (Backplate Incline)");
                telemetry.addLine("D-Pad Horizontal: (Turret)");
                telemetry.addLine("Right Joystick Press: (Reverse Outtake)");
            }
            telemetry.update();
        }
        } finally {
            //Stop the outtake if the OpMode ends or exits with an exception.
            drive.leftOuttake.setPower(0);
            drive.rightOuttake.setPower(0);
            //drive.stopTurret();
        }
    }

    private void initializeMechanisms() {
        //webCam.init(hardwareMap, telemetry);
        //colorSensor.init(hardwareMap, telemetry);
    }

    private void updateWebcam() {
        //webCam.update();
        //webCam.displayAllDetectionTelemetry(alliance);
    }

    private double hiveAimMode(PidControl pid, double x, double y) {
        /*hiveAimPid.setTarget(0);
        double rotate = hiveAimPid.calculate(drive.getOffsetAngleError(turretTargetXPos, turretTargetYPos));
        //double rotate = hiveAimPid.calculate(webCam.getBearing());


        double maxPower = (intakeMode == IntakeMode.NECTAR ? 1800 : 1720);
        double minPower = (intakeMode == IntakeMode.NECTAR ? 1790 : 1670);
        double powerSlope = (maxPower - minPower)/(55-47.0);
        double backplateSlope = (30)/(55-46.0);
        outtakeTargetVelocity = minPower + powerSlope * (webCam.getRange() - 47);

        double currentIncline = backplateSlope * (webCam.getRange() - 47);
        if(Math.abs(currentIncline - lastBackplateIncrement) > backplateIncrementDeadzone) {
            inclineServoPosition = (int)currentIncline;
            lastBackplateIncrement = (int)currentIncline;
        }

        //drive.turretAngular.setPosition(webCam.getBearing() / 90.0 + 0.5);

        if(Math.abs(webCam.getBearing()) < 0.4) return 0;

        return rotate * 0.44;
        //return rotate;*/
        double turn = 0;
        double error = drive.getTurretOffsetAngleError(x,y);
        pid.setTarget(0);
        return pid.calculate(error);
    }

    @TeleOp(name="Main TeleOp (BLUE)")
    public static class MainTeleOpBlue extends Main {
        @Override
        public void runOpMode() throws InterruptedException {
            alliance = Alliance.BLUE;
            super.runOpMode();
        }
    }
}
