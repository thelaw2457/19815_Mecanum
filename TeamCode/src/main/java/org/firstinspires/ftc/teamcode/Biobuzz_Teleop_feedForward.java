
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "BiobuzzTeleopFeedForward", group = "tutorial")
public class Biobuzz_Teleop_feedForward extends LinearOpMode {
    //Change to commit code
    // -------------------------
    // Shooter Feedforward PID (PIDF) Coefficients
    // -------------------------
    public static double SHOOTER_P = 0.001;
    public static double SHOOTER_I = 0.0001;
    public static double SHOOTER_D = 0.00005;
    public static double SHOOTER_F = 0.00048; // Feedforward term
    public static double SECONDARYSHOOTER_P = 0.001;
    public static double SECONDARYSHOOTER_I = 0.0001;
    public static double SECONDARYSHOOTER_D = 0.00005;
    public static double SECONDARYSHOOTER_F = 0.00048; // Feedforward term
    private DcMotor FrontLeft;
    private CRServo Agitator;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;
    private GoBildaPinpointDriver gyro;
    private DcMotorEx Intake;
    private DcMotorEx Shooter;
    private ShooterPIDFController shooterPIDFController;
    private ShooterPIDFController secondaryshooterPIDFController;


    private Servo Kicker;
    private DcMotor Flower;
    private Servo flowerServo;
    private CRServo flowerWheelServo;
    private DcMotorEx SecondaryShooter;



    @Override
    public void runOpMode() throws InterruptedException {
        // -------------------------
        // Hardware
        // -------------------------

        gyro = hardwareMap.get(GoBildaPinpointDriver.class, "gyro");
        Agitator = hardwareMap.get(CRServo.class, "Agitator");
        FrontLeft = hardwareMap.get(DcMotor.class, "FrontLeft");
        FrontRight = hardwareMap.get(DcMotor.class, "FrontRight");
        BackLeft = hardwareMap.get(DcMotor.class, "BackLeft");
        BackRight = hardwareMap.get(DcMotor.class, "BackRight");

        Intake = hardwareMap.get(DcMotorEx.class, "Intake");

        Shooter = hardwareMap.get(DcMotorEx.class, "Shooter");
        SecondaryShooter = hardwareMap.get(DcMotorEx.class, "Shooter2");

        Kicker = hardwareMap.get(Servo.class, "Kicker");
        Flower = hardwareMap.get(DcMotor.class, "Flower");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        flowerWheelServo = hardwareMap.get(CRServo.class, "flowerWheelServo");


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

        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        SecondaryShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        SecondaryShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        SecondaryShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize Feedforward PID (PIDF) controllers for shooters
        shooterPIDFController = new ShooterPIDFController(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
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


        Kicker.setPosition(.21);
        flowerServo.setPosition(.2);

        telemetry.addLine("Initialized");
        telemetry.addData("X Offset",
                gyro.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y Offset",
                gyro.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version",
                gyro.getDeviceVersion());
        telemetry.update();


        waitForStart();

        Kicker.setPosition(.21);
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


            // -------------------------
            // Shooter PIDF Control (Shooter & SecondaryShooter)
            // -------------------------
            double targetShooter1Velocity = 0;
            double targetShooter2Velocity = 0;

            if (gamepad2.y) {
                Intake.setVelocity(1500);
                targetShooter1Velocity = 675;  // 1800
                targetShooter2Velocity = 965;
            }
            if (gamepad2.a) {
                targetShooter1Velocity = closeSpeed; // 1400
                targetShooter2Velocity = closeSpeed; // 1400
            }
            if (gamepad2.b) {
                targetShooter1Velocity = 800;
                targetShooter2Velocity = 625;
            }
            if (gamepad2.x) {

                targetShooter1Velocity = 0;
                targetShooter2Velocity = 0;

            }

            // Update PIDF parameters dynamically
            shooterPIDFController.setPIDF(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
            secondaryshooterPIDFController.setPIDF(SECONDARYSHOOTER_P, SECONDARYSHOOTER_I, SECONDARYSHOOTER_D, SECONDARYSHOOTER_F);

            // Compute software PIDF motor powers
            double currentVel1 = Shooter.getVelocity();
            double currentVel2 = SecondaryShooter.getVelocity();

            double power1 = shooterPIDFController.calculate(currentVel1, targetShooter1Velocity);
            double power2 = secondaryshooterPIDFController.calculate(currentVel2, targetShooter2Velocity);

            Shooter.setPower(power1);
            SecondaryShooter.setPower(power2);


            if (gamepad1.right_trigger > .4) {
                Agitator.setPower(1);
                Kicker.setPosition(0.33);
            }
            // -------------------------
            // Kicker: Bumpers
            // -------------------------
            if (gamepad1.left_trigger > .4) {
                Agitator.setPower(0);
                Kicker.setPosition(0.21);
            }

            // -------------------------
            if (gamepad2.right_bumper) {
                Kicker.setPosition(0.33);

            }


            if (gamepad2.left_bumper) {
                Kicker.setPosition(.21);
            }


// Kicker servo: Gamepad 1
// -------------------------


// -------------------------
// Flower motor: Gamepad 2
// B = forward, X = reverse
// -------------------------


            if (gamepad1.dpad_up) {
                flowerServo.setPosition(.9);
                flowerWheelServo.setPower(1);
                //Intake.setPower(1);
                /*Flower.setTargetPosition(-90);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);
                sleep(250);
                Flower.setTargetPosition(-100);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);*/
            }
            if (gamepad1.dpad_down) {
                flowerServo.setPosition(.2);
                flowerWheelServo.setPower(0);
                //Intake.setPower(0);
                /*Flower.setTargetPosition(0);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.5);*/
            }
            if (gamepad1.dpad_left) {
                Flower.setTargetPosition(-90);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);
                sleep(250);
                Flower.setTargetPosition(-100);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.4);


            }
            if (gamepad1.dpad_right) {
                Flower.setTargetPosition(0);
                Flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Flower.setPower(.5);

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

            telemetry.addData("Shooter 1 Target",
                    "%.1f ticks/sec", targetShooter1Velocity);
            telemetry.addData("Shooter 1 Speed",
                    "%.1f ticks/sec", currentVel1);
            telemetry.addData("Shooter 1 Power",
                    "%.2f", power1);

            telemetry.addData("Shooter 2 Target",
                    "%.1f ticks/sec", targetShooter2Velocity);
            telemetry.addData("Shooter 2 Speed",
                    "%.1f ticks/sec", currentVel2);
            telemetry.addData("Shooter 2 Power",
                    "%.2f", power2);

            telemetry.addData("Kicker",
                    "%.2f", Kicker.getPosition());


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

