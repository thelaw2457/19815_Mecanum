package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class Ks_Tuner extends OpMode {
    public double kS = 0;
    Flywheel flywheel = new Flywheel();
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementId = 4; //0.001

    @Override
    public void init() {
        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed() && incrementId < 4) {
            incrementId++;
        }
        if (gamepad1.dpadLeftWasPressed() && incrementId > 0) {
            incrementId--;

        }
        double currentStep = increments[incrementId];
        if (gamepad1.dpadDownWasPressed()) {
            kS -= currentStep;
        }
        if (gamepad1.dpadUpWasPressed()) {
            kS += currentStep;
        }
        flywheel.setPower(kS);
        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("ks", "%.6f", kS);
        telemetry.addData("Rpm", flywheel.getRpm());
        telemetry.addData("Ticks Per Sec", flywheel.getTicksPerSecond());
    }
}

