package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;


@Autonomous(name = "BioBuzz Auto", group = "Autonomous")
public class BioBuzz_Auto extends LinearOpMode {


    public static final double SHOOTER_MAX_VELOCITY = 2500;
    // -------------------------
    // Shooter Feedforward PID (PIDF) Coefficients
    // -------------------------
    public static double SHOOTER_P = 10.0;
    public static double SHOOTER_I = 3.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 12.0;

    public static double SECONDARYSHOOTER_P = 10.0;
    public static double SECONDARYSHOOTER_I = 3.0;
    public static double SECONDARYSHOOTER_D = 5.0;
    public static double SECONDARYSHOOTER_F = 12.0; // Feedforward term


    // -------------------------
    // PID Coefficients for Positioning
    // -------------------------
    public static double KP_POSITION = 0.0015; // Power adjustment per mm error
    public static double KI_POSITION = 0.00001;
    public static double KD_POSITION = 0.0001;
    public static double KP_HEADING = 0.02;   // Power adjustment per degree heading error
    public static double KI_HEADING = 0.0001;
    public static double KD_HEADING = 0.001;
    private DcMotor FrontLeft;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;
    private DcMotorEx Intake;
    private DcMotorEx Shooter;
    private DcMotorEx SecondaryShooter;
    private DcMotor Flower;
    private Servo Kicker;
    private CRServo Agitator;
    private GoBildaPinpointDriver gyro;
    private Limelight3A limelight;


    @Override
    public void runOpMode() throws InterruptedException {


        // -------------------------
        // Hardware Mapping
        // -------------------------
        gyro = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "gyro"
        );


        FrontLeft = hardwareMap.get(
                DcMotor.class,
                "FrontLeft"
        );


        FrontRight = hardwareMap.get(
                DcMotor.class,
                "FrontRight"
        );

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight");


        BackLeft = hardwareMap.get(
                DcMotor.class,
                "BackLeft"
        );


        BackRight = hardwareMap.get(
                DcMotor.class,
                "BackRight"
        );


        Intake = hardwareMap.get(
                DcMotorEx.class,
                "Intake"
        );
        Flower = hardwareMap.get(
                DcMotor.class,
                "Flower"
        );


        Shooter = hardwareMap.get(
                DcMotorEx.class,
                "Shooter"
        );

        SecondaryShooter = hardwareMap.get(
                DcMotorEx.class,
                "Shooter2"
        );


        Kicker = hardwareMap.get(
                Servo.class,
                "Kicker"
        );
        Agitator = hardwareMap.get(CRServo.class, "Agitator");

        // -------------------------
        // Motor Configuration
        // -------------------------
        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);


        FrontRight.setDirection(DcMotor.Direction.FORWARD);
        BackRight.setDirection(DcMotor.Direction.FORWARD);


        FrontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BackRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotor.Direction.REVERSE);

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Enable Velocity PID
        PIDFCoefficients shooterPIDF = new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        Shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);
        SecondaryShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        SecondaryShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Enable Velocity PID
        PIDFCoefficients secondaryshooterPIDF = new PIDFCoefficients(SECONDARYSHOOTER_P, SECONDARYSHOOTER_I, SECONDARYSHOOTER_D, SECONDARYSHOOTER_F);
        SecondaryShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, secondaryshooterPIDF);



        // -------------------------
        // Pinpoint Configuration
        // -------------------------
        gyro.setOffsets(
                5.375,
                0.0,
                DistanceUnit.MM
        );


        gyro.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );


        gyro.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );


        gyro.resetPosAndIMU();


        Pose2D startingPosition = new Pose2D(
                DistanceUnit.MM,
                0,
                0,
                AngleUnit.DEGREES,
                0
        );
        gyro.setPosition(startingPosition);


        telemetry.addData("Status", "Initialized and Ready");
        telemetry.update();


        // Wait for driver to press PLAY
        waitForStart();
        Kicker.setPosition(.24);

        if (opModeIsActive()) {


            // ----------------------------------------------------
            // 1. Timed Drive Example
            // drive(flspeed, blspeed, frspeed, brspeed, timeSeconds)
            // ----------------------------------------------------
            telemetry.addData("Step", "Timed Drive Forward");
            telemetry.update();


            shoot(692, 965);
            //Drive forward at 0.4 power for 1.0 second
            drive(0.4, 0.4, 0.4, 0.4, .5);//Forward from wall
            sleep(500);
            drive(0, 0, .8, .8, .8);//Left
            sleep(500);
            drive(.5, .5, .5, .5, .3);//go forward
            sleep(500);
            drive(.5, .5, 0, 0, 1.5);//turn right
            sleep(1500);
            drive(.5, .5, .5, .5, 1.2);//forward
            sleep(500);
            drive(.4, -.4, -.4, .4, .5);//park*/


//driveToPositionPID(double targetX_mm, double targetY_mm, double targetHeadingDeg, int shooterSpeed, double kickerPos, double intakeSpeed, int flowerPos, double timeoutSeconds)
  /*  shoot(702, 965);
    driveToPositionPID(0, 25, 0, .5);
    driveToPositionPID(0, 0, 0, .5);
    driveToPositionPID(0, 0, 0, .5);*/

        }
    }



    /**
     * Timed driving helper method using individual motor speeds and duration.
     *
     * @param flspeed     Front Left motor power (-1.0 to 1.0)
     * @param blspeed     Back Left motor power (-1.0 to 1.0)
     * @param frspeed     Front Right motor power (-1.0 to 1.0)
     * @param brspeed     Back Right motor power (-1.0 to 1.0)
     * @param timeSeconds Duration to run motors in seconds
     */


    public void drive(double flspeed, double blspeed, double frspeed, double brspeed, double timeSeconds) {
        FrontLeft.setPower(flspeed);
        BackLeft.setPower(blspeed);
        FrontRight.setPower(frspeed);
        BackRight.setPower(brspeed);


        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeSeconds) {
            gyro.update();
            idle();
        }


        // Stop all motors when duration expires
        FrontLeft.setPower(0);
        BackLeft.setPower(0);
        FrontRight.setPower(0);
        BackRight.setPower(0);
    }


    /**
     * Closed-loop PID positioning controller using GoBilda Pinpoint Odometry.
     * Continuously converts field error into robot-centric motor outputs.
     *
     * @param targetX_mm       Target X field position in millimeters
     * @param targetY_mm       Target Y field position in millimeters
     * @param targetHeadingDeg Target Heading angle in degrees
     * @param timeoutSeconds   Maximum timeout duration in seconds
     */
    public void driveToPositionPID(double targetX_mm, double targetY_mm, double targetHeadingDeg, double timeoutSeconds) {
        ElapsedTime timer = new ElapsedTime();


        double prevErrX = 0, integralX = 0;
        double prevErrY = 0, integralY = 0;
        double prevErrHeading = 0, integralHeading = 0;


        while (opModeIsActive() && timer.seconds() < timeoutSeconds) {
            gyro.update();
            Pose2D pos = gyro.getPosition();


            double currentX = pos.getX(DistanceUnit.MM);
            double currentY = pos.getY(DistanceUnit.MM);
            double currentHeading = pos.getHeading(AngleUnit.DEGREES);


            // Global Field Position Errors
            double errX = targetX_mm - currentX;
            double errY = targetY_mm - currentY;
            double errHeading = AngleUnit.normalizeDegrees(targetHeadingDeg - currentHeading);


            // Check if within tolerance (15 mm position error & 1.5 degree heading error)
            if (Math.hypot(errX, errY) < 15.0 && Math.abs(errHeading) < 1.5) {
                break;
            }


            // Transform global field position errors to robot-centric coordinate frame
            double headingRad = pos.getHeading(AngleUnit.RADIANS);
            double robotForward = errX * Math.cos(headingRad) + errY * Math.sin(headingRad);
            double robotStrafe = -errX * Math.sin(headingRad) + errY * Math.cos(headingRad);


            // Accumulate Integral & Compute Derivative
            integralX += robotForward;
            integralY += robotStrafe;
            integralHeading += errHeading;


            double derivX = robotForward - prevErrX;
            double derivY = robotStrafe - prevErrY;
            double derivHeading = errHeading - prevErrHeading;


            prevErrX = robotForward;
            prevErrY = robotStrafe;
            prevErrHeading = errHeading;


            // PID Control Output Calculations
            double pForward = robotForward * KP_POSITION + integralX * KI_POSITION + derivX * KD_POSITION;
            double pStrafe = robotStrafe * KP_POSITION + integralY * KI_POSITION + derivY * KD_POSITION;
            double pTurn = errHeading * KP_HEADING + integralHeading * KI_HEADING + derivHeading * KD_HEADING;


            // Compute Mecanum Wheel Motor Outputs
            double flPower = pForward + pStrafe + pTurn;
            double frPower = pForward - pStrafe - pTurn;
            double blPower = pForward - pStrafe + pTurn;
            double brPower = pForward + pStrafe - pTurn;


            // Normalize motor powers to avoid clipping above 1.0
            double max = Math.max(1.0, Math.max(Math.abs(flPower), Math.max(Math.abs(frPower),
                    Math.max(Math.abs(blPower), Math.abs(brPower)))));


            FrontLeft.setPower(flPower / max);
            FrontRight.setPower(frPower / max);
            BackLeft.setPower(blPower / max);
            BackRight.setPower(brPower / max);


            // Telemetry Feedback
            telemetry.addData("Target Pos", "X: %.1f, Y: %.1f, Heading: %.1f°", targetX_mm, targetY_mm, targetHeadingDeg);
            telemetry.addData("Current Pos", "X: %.1f, Y: %.1f, Heading: %.1f°", currentX, currentY, currentHeading);
            telemetry.addData("Pos Error", "%.1f mm", Math.hypot(errX, errY));
            telemetry.addData("Heading Error", "%.2f°", errHeading);
            telemetry.update();
        }


        // Stop all motors at target position
        FrontLeft.setPower(0);
        FrontRight.setPower(0);
        BackLeft.setPower(0);
        BackRight.setPower(0);
    }


    public void shoot(int ShooterSpeed, int SecondaryShooterSpeed) {
        Intake.setVelocity(-1500);
        Shooter.setVelocity(ShooterSpeed);
        SecondaryShooter.setVelocity(SecondaryShooterSpeed);
        sleep(4000);
        Agitator.setPower(1);
        Kicker.setPosition(.4);
        sleep(5000);
        Shooter.setVelocity(0);
        SecondaryShooter.setVelocity(0);
        Intake.setVelocity(0);
        Kicker.setPosition(.24);
    }

    public void intake() {
        Flower.setTargetPosition(-110);
        Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        Flower.setPower(1);
        Intake.setVelocity(1500);
        sleep(1000);
        Intake.setVelocity(0);
    }
}