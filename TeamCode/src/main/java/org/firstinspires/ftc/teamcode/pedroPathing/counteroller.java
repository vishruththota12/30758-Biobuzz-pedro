package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
@Configurable


public class counteroller {

    private DcMotorEx counteroller1;

    VoltageSensor voltageSensor;


    private double targetVelocity = 0.0;
    private double currentVelocity = 0.0;

    // --- Flywheel PIDF coefficients ---
    public static double kP = 0;

    public static double kS =  0; // Static feedforward
    public static double kV = 0.03; // Velocity feedforward

    public static boolean enablePIDF = true;

    public counteroller(HardwareMap hardwareMap) {
        counteroller1 = hardwareMap.get(DcMotorEx.class, "counteroller");

        // shooter.setDirection(DcMotorEx.Direction.REVERSE);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    public void setTargetVelocity(double target) {
        targetVelocity = target;
    }

    public double getCurrentVelocity() {
        return currentVelocity;
    }

    public void setDirectPower(double power) {
        double voltage = voltageSensor.getVoltage();
        if (voltage == 0) voltage = 12.0;

        power = power * 12/voltage;
        counteroller1.setPower(power);
    }

    public void update() {
        // Measure velocity
        currentVelocity = Math.abs(counteroller1.getVelocity());
        double outputPower;

        if (targetVelocity <= 0) {
            outputPower = 0;
        } else {
            outputPower = kV*targetVelocity + kS;
            if (enablePIDF){
                outputPower += kP * (targetVelocity - currentVelocity);
            }
        }

        setDirectPower(outputPower);
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }
}

