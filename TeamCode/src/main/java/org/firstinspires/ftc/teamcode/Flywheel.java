package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private DcMotorEx Shooter;

    private final double Cpm = 28;
    private double Ks;
    private double Kv;
    private final double Kp = 0;
    private final double GarRatio = 1;

    void init(HardwareMap Hwmap) {
        Shooter = Hwmap.get(DcMotorEx.class, "Shooter");
        Shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }

    public void setPower(double power) {
        Shooter.setPower(power);

    }

    public double getTicksPerSecond() {
        return Shooter.getVelocity();
    }

    public double getRpm() {

        return ((getTicksPerSecond() / Cpm * 60) / GarRatio);
    }
}
