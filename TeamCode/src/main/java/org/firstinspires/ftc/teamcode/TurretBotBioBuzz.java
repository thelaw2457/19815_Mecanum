package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "TurretBotBioBuzz", group = "Linear Opmode")
public class TurretBotBioBuzz extends OpMode {
    private DcMotorEx turret;

    public void init() {
        turret = hardwareMap.get(DcMotorEx.class, "turret");

    }

    @Override
    public void loop() {
        if (gamepad1.y) {
            turret.setVelocity(-1800);
        } else if (gamepad1.a) {
            turret.setVelocity(1800);
        } else {
            turret.setPower(0);
        }
    }


}


