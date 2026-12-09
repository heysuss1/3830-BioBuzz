package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.controllers.PidfController;
import org.firstinspires.ftc.teamcode.math.AimCalculator;

public class TurretServo {
    private HardwareMap hwMap;
    private Telemetry telemetry;
    private CRServo primaryServo;
    private CRServo secondaryServo;
    private PidfController turretController;
    private static double encoderOffset = 0.0; //in radians;
    DcMotorEx encoder;
    private Double turretTarget = null;
    public boolean lockTurret = false;
    public Double lockedTurretTarget = 0.0;
    private int turretLayer;
    private static final class TurretParams {
//        private static final double KP = 0.001, KI = 0.0, KD = 0.05, KF = 0.0, I_ZONE = 0.0;
        private static final double KP = 0.5, KI = 0.0, KD = 0, KF = 0.0, I_ZONE = 0.0;
        private static final double GEAR_RATIO = 32.0/120.0, TICKS_PER_REVOLUTION = 8192;
        private static final double TOLERANCE = 0.0261799; //(1.5 degrees in radians)
        //private static final double
        private static final double MAX_TURRET_ROTATION = Math.PI / 4.0; //in each direction, in radians

    }

    public void setPIDFCoefficients(double kP, double kI, double kD){
        turretController.setPidCoefficients(kP, kI, kD);
    }
    public TurretServo(HardwareMap hwMap, Telemetry telemetry) {
        this.hwMap = hwMap;
        this.telemetry = telemetry;

        primaryServo = hwMap.get(CRServo.class, "primaryTurretServo");
        secondaryServo = hwMap.get(CRServo.class, "secondaryTurretServo");

        encoder = hwMap.get(DcMotorEx.class, "turretEncoder");
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        encoderOffset = encoder.getCurrentPosition();

        primaryServo.setDirection(DcMotorSimple.Direction.FORWARD);
        secondaryServo.setDirection(DcMotorSimple.Direction.REVERSE);

        turretController = new PidfController(TurretParams.KP, TurretParams.KI, TurretParams.KD, TurretParams.KF, TurretParams.I_ZONE);

        turretLayer = 0;
    }


    public Double getTurretTarget() {
        return this.turretTarget;
    }


    public CRServo getPrimaryServo(){
        return primaryServo;
    }
    public double calcTurretTarget(Double targetYaw, double currentYaw) { //the *setter* method for the turret
        double turretTargetRaw = targetYaw - currentYaw;
        double turretTargetTransformed = layeredTurretTransform(turretTargetRaw, turretLayer);

        telemetry.addData("Turret Target Raw:", turretTargetRaw);
        telemetry.addData("Turret Target Transformed:", turretTargetTransformed);
        if (lockTurret){
            this.turretTarget = Range.clip(lockedTurretTarget, -TurretParams.MAX_TURRET_ROTATION, TurretParams.MAX_TURRET_ROTATION);
        } else if (-TurretParams.MAX_TURRET_ROTATION < turretTargetTransformed &&
                turretTargetTransformed < TurretParams.MAX_TURRET_ROTATION) {
            turretTarget = turretTargetTransformed;
        } else {
            turretTarget = null;
        }
        return turretTargetTransformed;
    }

    public void update() {
        if (turretTarget != null) {
            primaryServo.setPower(turretController.calculate(turretTarget, getTurretRadians()));
            secondaryServo.setPower(primaryServo.getPower());
        } else{
            primaryServo.setPower(0);
            secondaryServo.setPower(0);
        }
    }

    public boolean isAtTarget(){
        return Math.abs(getTurretTarget()-getTurretRadians()) < TurretParams.TOLERANCE;
    }

    public double getTurretRadians() {
        double ticks = encoder.getCurrentPosition()-encoderOffset;
        double motorRotations = ticks/TurretParams.TICKS_PER_REVOLUTION;
        double turretRotations = motorRotations * TurretParams.GEAR_RATIO;
        return 2 * Math.PI * turretRotations;
    }

    private double layeredTurretTransform(double x, int turretLayer) {
        double a = TurretParams.MAX_TURRET_ROTATION;
        x -= turretLayer * 2 * Math.PI;
        if (x < -a)
            this.turretLayer--;
        if (x > a)
            this.turretLayer++;
        return x;
    }


}
