package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "BiobuzzTeleop", group = "tutorial")
public class Biobuzz_Teleop extends LinearOpMode {

    // -------------------------
    // Shooter Feedforward PID (PIDF) Coefficients
    // -------------------------
    public static double SHOOTER_P = 10.0;
    private DcMotor FrontLeft;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;
    public static double SHOOTER_I = 3.0;
    public static double SHOOTER_D = 5.0;
    public static double SHOOTER_F = 12.0; // Feedforward term
    public static double SECONDARYSHOOTER_P = 10.0;
    public static double SECONDARYSHOOTER_I = 3.0;
    public static double SECONDARYSHOOTER_D = 5.0;
    public static double SECONDARYSHOOTER_F = 12.0; // Feedforward term
    private GoBildaPinpointDriver gyro;
    private DcMotorEx Intake;
    private DcMotorEx Shooter;
    private ShooterPIDFController shooterPIDFController;
    private ShooterPIDFController secondaryshooterPIDFController;



    private Servo Kicker;
    private DcMotor Flower;
    private DcMotorEx SecondaryShooter;
    private Servo Hood;


    @Override
    public void runOpMode() throws InterruptedException {
        // -------------------------
        // Hardware
        // -------------------------

        gyro = hardwareMap.get(GoBildaPinpointDriver.class, "gyro");

        FrontLeft = hardwareMap.get(DcMotor.class, "FrontLeft");
        FrontRight = hardwareMap.get(DcMotor.class, "FrontRight");
        BackLeft = hardwareMap.get(DcMotor.class, "BackLeft");
        BackRight = hardwareMap.get(DcMotor.class, "BackRight");

        Intake = hardwareMap.get(DcMotorEx.class, "Intake");

        Shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        SecondaryShooter = hardwareMap.get(DcMotorEx.class, "Shooter2");

        Kicker = hardwareMap.get(Servo.class, "Kicker");
        Flower = hardwareMap.get(DcMotor.class, "Flower");
        Hood = hardwareMap.get(Servo.class, "Hood");

        // -------------------------
        // Motor directions
        // -------------------------
        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);

        FrontRight.setDirection(DcMotor.Direction.FORWARD);
        BackRight.setDirection(DcMotor.Direction.FORWARD);

        // -------------------------
        // Encoder / velocity setup
        // -------------------------
        Flower.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotor.Direction.REVERSE);

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        SecondaryShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        SecondaryShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        SecondaryShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // Configure Feedforward PID (PIDF) for shooter velocity control
        PIDFCoefficients shooterPIDF = new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        Shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);
        shooterPIDFController = new ShooterPIDFController(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        PIDFCoefficients secondaryshooterPIDF = new PIDFCoefficients(SECONDARYSHOOTER_P, SECONDARYSHOOTER_I, SECONDARYSHOOTER_D, SECONDARYSHOOTER_F);
        SecondaryShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, secondaryshooterPIDF);
        secondaryshooterPIDFController = new ShooterPIDFController(SECONDARYSHOOTER_P, SECONDARYSHOOTER_I, SECONDARYSHOOTER_D, SECONDARYSHOOTER_F);


        // -------------------------
        // Pinpoint configuration
        // -------------------------
        gyro.setOffsets(52.212, 66.675, DistanceUnit.MM);
        gyro.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        gyro.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);


        gyro.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.MM, -923.925, 1681.47, AngleUnit.DEGREES, 0);
        gyro.setPosition(startingPosition);


        Kicker.setPosition(.15);


        telemetry.addLine("Initialized");
        telemetry.addData("X Offset",
                gyro.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y Offset",
                gyro.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version",
                gyro.getDeviceVersion());
        telemetry.update();


        waitForStart();
        double hoodPos = .8;
        Hood.setPosition(hoodPos);
        Kicker.setPosition(.15);
        boolean previousA = false;
        int closeSpeed = 1400; //Straight Up Hood
        int midSpeed = 0; //Straight Up Hood
        int FarSpeed = 1760;
        double secondaryShooterSpeed = 0;
        // -------------------------
        // Main TeleOp loop
        // -------------------------


        while (opModeIsActive()) {


            gyro.update();


            // A: Reset heading to zero.
            // This does NOT stop the other controls.


            if (gamepad1.a && !previousA) {


                Pose2D current = gyro.getPosition();


                gyro.setPosition(new Pose2D(
                        DistanceUnit.MM,
                        current.getX(DistanceUnit.MM),
                        current.getY(DistanceUnit.MM),
                        AngleUnit.DEGREES,
                        0
                ));
            }
            previousA = gamepad1.a;

            if (gamepad1.right_bumper) {
                Intake.setPower(-1);
            } else if (gamepad1.left_bumper) {
                Intake.setPower(1);
            } else {
                Intake.setPower(0);
            }

            if (gamepad2.dpad_left) {
                secondaryShooterSpeed -= 10;
                SecondaryShooter.setVelocity(secondaryShooterSpeed);
            }
            if (gamepad2.dpad_right) {
                secondaryShooterSpeed += 10;
                SecondaryShooter.setVelocity(secondaryShooterSpeed);
            }
            if (gamepad2.dpad_up) {
                midSpeed += 10;
                Shooter.setVelocity(midSpeed);
            }
            if (gamepad2.dpad_down) {
                midSpeed -= 10;
                Shooter.setVelocity(midSpeed);
            }
            if (gamepad2.y) {
                Intake.setVelocity(1500);
                Shooter.setVelocity(692); //1800
                //Shooter.setVelocityPIDFCoefficients(0, 0, 0, 0);
                SecondaryShooter.setVelocity(965);
                Hood.setPosition(.87);

            }

            if (gamepad2.a) {

                Hood.setPosition(.8);
                SecondaryShooter.setVelocity(closeSpeed);
                Shooter.setVelocity(closeSpeed); //1400

            }
            if (gamepad2.b) {
                SecondaryShooter.setVelocity(625);


                Shooter.setVelocity(800);

            }
            if (gamepad2.x) {
                Shooter.setVelocity(0);
                SecondaryShooter.setVelocity(0);
            }


            if (gamepad1.right_trigger > .4) {

                Kicker.setPosition(0.33);
                sleep(3000);
                Kicker.setPosition(0.15);
            }
            // -------------------------
            // Kicker: Bumpers
            // -------------------------


            // -------------------------
            if (gamepad2.right_bumper) {
                Kicker.setPosition(0.33);

            }


            if (gamepad2.left_bumper) {
                Kicker.setPosition(.15);
            }


// Kicker servo: Gamepad 1
// -------------------------


// -------------------------
// Flower motor: Gamepad 2
// B = forward, X = reverse
// -------------------------


            if (gamepad1.dpad_up) {
                Flower.setTargetPosition(-90);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);
                sleep(250);
                Flower.setTargetPosition(-100);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);
            }
            if (gamepad1.dpad_down) {
                Flower.setTargetPosition(0);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.5);
            }
            if (gamepad1.dpad_left) {
                Flower.setTargetPosition(-70);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.5);


            }
            if (gamepad1.dpad_right) {
                Flower.setTargetPosition(-90);


                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);
                sleep(250);
                Flower.setTargetPosition(-100);


                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);

            }


            // -------------------------
            // Drive
            // -------------------------


            drive();

            // -------------------------
            // Telemetry
            // -------------------------


            Pose2D pos = gyro.getPosition();


            telemetry.addData("Flower Pos", Flower.getCurrentPosition());

            telemetry.addData("Robot X",
                    "%.1f mm", pos.getX(DistanceUnit.MM));


            telemetry.addData("Robot Y",
                    "%.1f mm", pos.getY(DistanceUnit.MM));


            telemetry.addData("Robot Yaw",
                    "%.2f degrees",
                    pos.getHeading(AngleUnit.DEGREES));


            telemetry.addData("Intake Trigger",
                    "%.2f", gamepad1.left_trigger);


            telemetry.addData("Shooter Trigger",
                    "%.2f", gamepad1.right_trigger);

            telemetry.addData("SecondShooterSpeed",
                    "%.1f ticks/sec", SecondaryShooter.getVelocity());
            telemetry.addData("secondaryShooterRPM",


                    telemetry.addData("Shooter Velocity", Shooter.getVelocity()));

            telemetry.addData("Shooter Rpm", midSpeed);

            telemetry.addData("Kicker",
                    "%.2f", Kicker.getPosition());


            telemetry.addData("HoodPos", Hood.getPosition());


            telemetry.update();
        }

        // Stop motors when OpMode ends
        FrontLeft.setPower(0);
        FrontRight.setPower(0);
        BackLeft.setPower(0);
        BackRight.setPower(0);

        Intake.setPower(0);
        Shooter.setVelocity(0);
    }

    // -------------------------
    // Field-centric drive
    // -------------------------


    public void drive() {


        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;


// Get robot heading
        Pose2D pos = gyro.getPosition();


        double heading = pos.getHeading(AngleUnit.RADIANS);


// Field-centric conversion
        double cosAngle = Math.cos(-heading);
        double sinAngle = Math.sin(-heading);


        double fieldForward =
                forward * cosAngle - strafe * sinAngle;


        double fieldStrafe =
                forward * sinAngle + strafe * cosAngle;

// Mecanum calculations
        double frontLeft =
                fieldForward + fieldStrafe + rotate;


        double frontRight =
                fieldForward - fieldStrafe - rotate;


        double backLeft =
                fieldForward - fieldStrafe + rotate;


        double backRight =
                fieldForward + fieldStrafe - rotate;

// Normalize
        double maxPower = Math.max(
                1.0,
                Math.max(
                        Math.abs(frontLeft),
                        Math.max(
                                Math.abs(frontRight),
                                Math.max(
                                        Math.abs(backLeft),
                                        Math.abs(backRight)
                                )
                        )
                )
        );


        frontLeft /= maxPower;
        frontRight /= maxPower;
        backLeft /= maxPower;
        backRight /= maxPower;


// Motors
        FrontLeft.setPower(frontLeft);
        FrontRight.setPower(frontRight);
        BackLeft.setPower(backLeft);
        BackRight.setPower(backRight);
    }
}

