package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Feedforward PID (PIDF) controller designed for velocity control of a shooter flywheel motor.
 * <p>
 * Output = Feedforward + Proportional + Integral + Derivative
 * where Feedforward = (targetVelocity * kF) + (signum(targetVelocity) * kS)
 */
public class ShooterPIDFController {

    private final ElapsedTime timer = new ElapsedTime();
    public double kP;
    public double kI;
    public double kD;
    public double kF;
    public double kS; // Static friction feedforward
    private double targetVelocity = 0;
    private double lastError = 0;
    private double integralSum = 0;
    private final double maxIntegralSum = 1.0; // Anti-windup limit

    public ShooterPIDFController(double kP, double kI, double kD, double kF) {
        this(kP, kI, kD, kF, 0.0);
    }

    public ShooterPIDFController(double kP, double kI, double kD, double kF, double kS) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.kS = kS;
        timer.reset();
    }

    public void setPIDF(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public void setPIDF(double kP, double kI, double kD, double kF, double kS) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.kS = kS;
    }

    public void reset() {
        lastError = 0;
        integralSum = 0;
        timer.reset();
    }

    /**
     * Calculates the power output (-1.0 to 1.0) given current velocity and target velocity.
     *
     * @param currentVelocity Measured motor velocity in ticks/sec
     * @param target          Target motor velocity in ticks/sec
     * @return Motor power command
     */
    public double calculate(double currentVelocity, double target) {
        this.targetVelocity = target;

        if (target == 0) {
            reset();
            return 0;
        }

        double dt = timer.seconds();
        timer.reset();

        // Guard against initial large dt
        if (dt > 0.2) {
            dt = 0.02;
        }

        double error = target - currentVelocity;

        // Integral accumulation with anti-windup
        integralSum += error * dt;
        if (kI != 0) {
            integralSum = Math.max(-maxIntegralSum / kI, Math.min(maxIntegralSum / kI, integralSum));
        }

        // Derivative
        double derivative = (dt > 0) ? (error - lastError) / dt : 0;
        lastError = error;

        // Feedforward calculation
        double feedforward = (target * kF) + (Math.signum(target) * kS);

        // Feedback calculation
        double proportional = error * kP;
        double integral = integralSum * kI;
        double deriv = derivative * kD;

        double output = feedforward + proportional + integral + deriv;

        // Clamp between -1.0 and 1.0
        return Math.max(-1.0, Math.min(1.0, output));
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getLastError() {
        return lastError;
    }
}
