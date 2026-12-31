package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.controllers.PIDFF;

public class Flywheel {
    private final DcMotorEx primaryFlyMotor;
//    private final DcMotorEx secondaryFlyMotor;

    private final ElapsedTime timer;
    private double kP = 0.003
            ; double kV = 0.00017; double kI = 0; double kS = 0.049; double kD = 0.000001;
    private final PIDFF pidff = new PIDFF(kP,0,0,kS,kV,0,0);
    private Double targetRPM = null;
    private double lastTime;
    private boolean alwaysShoot = true;
    private VoltageSensor voltageSensor;
    private double cachedVoltage = 12.0;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private static final double TOLERANCE = 50;
    private static final double TICKS_PER_REV = 28.0;

    public Flywheel(HardwareMap hwMap){
        this.primaryFlyMotor = hwMap.get(DcMotorEx.class, "flywheel");
        this.primaryFlyMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.primaryFlyMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        this.primaryFlyMotor.setDirection(DcMotorSimple.Direction.FORWARD);

//        this.secondaryFlyMotor = hwMap.get(DcMotorEx.class, "flywheel2");
//        this.secondaryFlyMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
//        this.secondaryFlyMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
//        this.secondaryFlyMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        this.timer = new ElapsedTime();
        this.timer.reset();

        voltageSensor = hwMap.get(VoltageSensor.class, "Control Hub");
        this.lastTime = this.timer.seconds();
    }

    public void setTargetRPM(Double targetRPM) {
        this.targetRPM = targetRPM;
    }
    public Double getTargetRPM() {
        if (targetRPM != null) return targetRPM;
        else return 0.0;
    }

    public boolean getAlwaysShoot() {
        return alwaysShoot;
    }
    public double getPower(){
        return primaryFlyMotor.getPower();
    }

    public void setPIDFF(double kp, double ki, double kd, double ks, double kv, double ka, double integralMax) {
        pidff.setCoefficients(kp, ki, kd, ks, kv, ka, integralMax);
    }

    public void setPower(double power){
        primaryFlyMotor.setPower(power);
//        secondaryFlyMotor.setPower(primaryFlyMotor.getPower());
    }
    public void setAlwaysShoot(boolean alwaysShoot) {
        this.alwaysShoot = alwaysShoot;
    }
    public double getRPM() {
        double ticksPerSecond = primaryFlyMotor.getVelocity();
        return ticksPerSecond*60.0/TICKS_PER_REV;
    }
    public boolean isAtTarget(){
        if (targetRPM == null) return false;
        return Math.abs(getRPM() - targetRPM) < TOLERANCE;
    }

    public double getVoltage() {
        if (voltageTimer.milliseconds() > 500) {   // refresh twice a second
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return cachedVoltage;
    }

    public void updateFly(){
        double currentTime = timer.seconds();
        double dt = currentTime - lastTime;
        lastTime = timer.seconds();

        if ((this.targetRPM != null) && alwaysShoot) {
            double totalPower = pidff.calcPIDFF(getRPM(), targetRPM, dt, targetRPM, 0);
            totalPower *= 12.0 / getVoltage();
            totalPower = Math.min(Math.max(totalPower, 0), 1);
            setPower(totalPower);

        } else {
            setPower(0);
        }
    }
}
