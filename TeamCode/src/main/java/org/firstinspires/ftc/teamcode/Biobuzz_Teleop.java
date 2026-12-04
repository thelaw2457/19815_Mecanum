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



    private Servo Kicker;


    @Override
    public void runOpMode() throws InterruptedException {
        // -------------------------
        // Hardware
        // -------------------------






        // -------------------------
        // Motor directions
        // -------------------------
        FrontLeft.setDirection(DcMotor.Direction.REVERSE);
        BackLeft.setDirection(DcMotor.Direction.REVERSE);

        FrontRight.setDirection(DcMotor.Direction.FORWARD);
        BackRight.setDirection(DcMotor.Direction.FORWARD);


        Shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);




        // -------------------------
        // Pinpoint configuration
        // -------------------------


        gyro.resetPosAndIMU();
        gyro.setPosition(startingPosition);




        telemetry.update();


        waitForStart();

        // -------------------------
        // Main TeleOp loop
        // -------------------------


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
            }
            previousA = gamepad1.a;


            Pose2D pos = gyro.getPosition();








            telemetry.update();
        }


    }

    // -------------------------


        double forward = -gamepad1.left_stick_y;
        double rotate = gamepad1.right_stick_x;


// Get robot heading
        Pose2D pos = gyro.getPosition();




// Field-centric conversion





        double frontLeft =


        double frontRight =


        double backLeft =


        double backRight =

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


        FrontLeft.setPower(frontLeft);
        FrontRight.setPower(frontRight);
        BackLeft.setPower(backLeft);
        BackRight.setPower(backRight);
    }
}

