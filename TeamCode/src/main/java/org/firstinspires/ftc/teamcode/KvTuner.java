package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class KvTuner extends OpMode {
    public double kv = 0.01;
    public double ks = 0;
    public double goalRpm = 1500;
    Flywheel flywheel = new Flywheel();
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementId = 4; //0.001

    @Override
    public void init() {
        flywheel.init(hardwareMap);
    }

    @Override
    public void loop() {

        if (gamepad1.y) {
            goalRpm = 1800;
        }
        if (gamepad1.b) {
            goalRpm = 1500;
        }
        if (gamepad1.a) {
            goalRpm = 1300;
        }
        if (gamepad1.x) {
            goalRpm = 0;
        }
        if (gamepad1.dpadRightWasPressed() && incrementId < 4) {
            incrementId++;
        }
        if (gamepad1.dpadLeftWasPressed() && incrementId > 0) {
            incrementId--;

        }
        double currentStep = increments[incrementId];
        if (gamepad1.dpadDownWasPressed()) {
            kv -= currentStep;
        }
        if (gamepad1.dpadUpWasPressed()) {
            kv += currentStep;
        }
        double power = (kv * goalRpm) + ks;
        flywheel.setPower(power);

        telemetry.addData("Step", "%.6f", currentStep);
        telemetry.addData("kv", "%.6f", kv);
        telemetry.addData("Rpm", flywheel.getRpm());
        telemetry.addData("Ticks Per Sec", flywheel.getTicksPerSecond());
    }
}
