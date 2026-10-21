

package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;


@TeleOp(name = "BiobuzzTeleop", group = "tutorial")
public class Biobuzz_Teleop extends LinearOpMode {


    private DcMotor FrontLeft;
    private DcMotor FrontRight;
    private DcMotor BackLeft;
    private DcMotor BackRight;


    private DcMotor Intake;


    private DcMotor Shooter;


    private Servo Kicker;


    private GoBildaPinpointDriver gyro;


    @Override
    public void runOpMode() throws InterruptedException {


        // -------------------------
        // Hardware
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


        BackLeft = hardwareMap.get(
                DcMotor.class,
                "BackLeft"
        );


        BackRight = hardwareMap.get(
                DcMotor.class,
                "BackRight"
        );


        Intake = hardwareMap.get(
                DcMotor.class,
                "Intake");


        Shooter = hardwareMap.get(
                DcMotor.class,
                "Shooter");


        Kicker = hardwareMap.get(
                Servo.class,
                "Kicker");




        // -------------------------
        // Motor directions
        // -------------------------


        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);


        FrontRight.setDirection(DcMotor.Direction.FORWARD);
        BackRight.setDirection(DcMotor.Direction.FORWARD);


        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);


        double KickerStart = 0;
        double KickerKick = .5;




        // -------------------------
        // Pinpoint configuration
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


        // Reset the Pinpoint
        gyro.resetPosAndIMU();


        // Starting position
        Pose2D startingPosition = new Pose2D(
                DistanceUnit.MM,
                -923.925,
                1681.47,
                AngleUnit.RADIANS,
                0
        );


        gyro.setPosition(startingPosition);


        // -------------------------
        // Telemetry
        // -------------------------


        telemetry.addData("Status", "Initialized");
        telemetry.addData(
                "X Offset",
                gyro.getXOffset(DistanceUnit.MM)
        );
        telemetry.addData(
                "Y Offset",
                gyro.getYOffset(DistanceUnit.MM)
        );
        telemetry.addData(
                "Device Version",
                gyro.getDeviceVersion()
        );
        telemetry.addData(
                "Device Scalar",
                gyro.getYawScalar()
        );
        telemetry.update();


        // Wait for driver to press PLAY
        waitForStart();


        // -------------------------
        // Main TeleOp loop
        // -------------------------
        boolean previousA = false;


        while (opModeIsActive()) {


            gyro.update();


            if (gamepad1.a && !previousA) {


                Pose2D current = gyro.getPosition();


                gyro.setPosition(new Pose2D(
                        DistanceUnit.MM,
                        current.getX(DistanceUnit.MM),
                        current.getY(DistanceUnit.MM),
                        AngleUnit.DEGREES,
                        0
                ));
                while (gamepad1.left_trigger > .1) {
                    ((DcMotorEx) Intake).setVelocity(gamepad1.left_trigger);


                }
                ((DcMotorEx) Intake).setVelocity(0);


                while (gamepad1.right_trigger > .1) {
                    ((DcMotorEx) Shooter).setVelocity(gamepad1.right_trigger);


                }
                ((DcMotorEx) Shooter).setVelocity(0);


                while (gamepad1.right_bumper) {
                    Kicker.setPosition(KickerKick);


                }
                if (gamepad1.left_bumper) {
                    Kicker.setPosition(KickerKick);


                }


            }


            previousA = gamepad1.a;


            Pose2D pos = gyro.getPosition();


            telemetry.addData(
                    "Robot X",
                    pos.getX(DistanceUnit.MM)
            );


            telemetry.addData(
                    "Robot Y",
                    pos.getY(DistanceUnit.MM)
            );


            telemetry.addData(
                    "Robot Yaw",
                    pos.getHeading(AngleUnit.DEGREES)
            );


            telemetry.update();


            drive();
        }


    }


    public void drive() {


        // -------------------------
        // Read controller
        // ---a----------------------


        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;


        // -------------------------
        // Get robot heading
        // -------------------------


        Pose2D pos = gyro.getPosition();


        double heading = -pos.getHeading(AngleUnit.RADIANS);


        // -------------------------
        // Field-centric conversion
        // -------------------------


        double cosAngle = Math.cos(heading);
        double sinAngle = Math.sin(heading);


        double globalForward =
                forward * cosAngle + strafe * sinAngle;


        double globalStrafe =
                -forward * sinAngle + strafe * cosAngle;


        // -------------------------
        // Mecanum wheel calculations
        // -------------------------


        double frontLeft =
                globalForward + globalStrafe + rotate;


        double frontRight =
                globalForward - globalStrafe - rotate;


        double backLeft =
                globalForward - globalStrafe + rotate;


        double backRight =
                globalForward + globalStrafe - rotate;


        // -------------------------
        // Normalize wheel powers
        // -------------------------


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


        // -------------------------
        // Set motor powers
        // -------------------------


        FrontLeft.setPower(frontLeft);
        FrontRight.setPower(frontRight);
        BackLeft.setPower(backLeft);
        BackRight.setPower(backRight);


        // -------------------------
        // Telemetry
        // -------------------------


        telemetry.addData(
                "Robot X",
                "%.1f mm",
                pos.getX(DistanceUnit.MM)
        );


        telemetry.addData(
                "Robot Y",
                "%.1f mm",
                pos.getY(DistanceUnit.MM)
        );


        telemetry.addData(
                "Heading",
                "%.2f degrees",
                pos.getHeading(AngleUnit.DEGREES)
        );


        telemetry.addData(
                "Forward",
                "%.2f",
                globalForward
        );


        telemetry.addData(
                "Strafe",
                "%.2f",
                globalStrafe
        );


        telemetry.addData(
                "Rotate",
                "%.2f",
                rotate
        );


        telemetry.update();
    }
}

