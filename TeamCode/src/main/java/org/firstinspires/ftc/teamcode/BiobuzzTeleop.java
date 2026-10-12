package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;


@TeleOp(name = "BiobuzzTeleop", group = "tutorial")
public class BiobuzzTeleop extends LinearOpMode{
     private DcMotor motorFrontLeft;
     private DcMotor motorFrontRight;
     private DcMotor motorBackLeft;
     private DcMotor motorBackRight;


    @Override
    public void runOpMode() throws InterruptedException {
        motorFrontLeft = hardwareMap.get(DcMotor.class, "motorFrontLeft");
        motorFrontRight = hardwareMap.get(DcMotor.class, "motorFrontRight");
        motorBackLeft = hardwareMap.get(DcMotor.class, "motorBackLeft");
        motorBackRight = hardwareMap.get(DcMotor.class, "motorBackRight");
        telemetry.addData("status","initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y*0.8;
            double x = gamepad1.left_stick_x*1.1*0.8;
            double rx = gamepad1.right_stick_x*0.8;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) +Math.abs(rx), 1);
            double frontLeftPower = (y+x+rx) / denominator;
            double backLeftPower = (y-x+rx) / denominator;
            double frontRightPower = (y-x-rx) / denominator;
            double backRightPower = (y+x-rx) / denominator;

            if(gamepad1.dpad_left) {
                motorFrontLeft.setPower(-0.6);
                motorBackLeft.setPower(0.6);
                motorFrontRight.setPower(0.6);
                motorBackRight.setPower(-0.6);
            }
            else if (gamepad1.dpad_right) {
                motorFrontLeft.setPower(0.6);
                motorBackLeft.setPower(-0.6);
                motorFrontRight.setPower(-0.6);
                motorBackRight.setPower(0.6);
            }
            else if (gamepad1.dpad_up) {
                motorFrontLeft.setPower(0.6);
                motorBackLeft.setPower(0.6);
                motorFrontRight.setPower(0.6);
                motorBackRight.setPower(0.6);
            }
            else {
                motorFrontLeft.setPower(frontLeftPower);
                motorBackLeft.setPower(backLeftPower);
                motorFrontRight.setPower(frontRightPower);
                motorBackRight.setPower(backRightPower);
            }
        }

    }
}
