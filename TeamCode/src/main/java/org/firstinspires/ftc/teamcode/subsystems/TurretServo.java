package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.controllers.PIDFF;
import org.firstinspires.ftc.teamcode.controllers.PidfController;
import org.firstinspires.ftc.teamcode.math.AimCalculator;

public class TurretServo {
    private HardwareMap hwMap;
    private Telemetry telemetry;
    private CRServo primaryServo;
    private CRServo secondaryServo;
    private PIDFF turretController;
    private double lastTime;
    ElapsedTime timer;
    private static double encoderOffset = 0.0; //in radians;
    DcMotorEx encoder;
    private Double turretTarget = null;
    public boolean lockTurret = false;
    public Double lockedTurretTarget = 0.0;
    private int turretLayer;
    public static final class TurretParams {
//        private static final double KP = 0.001, KI = 0.0, KD = 0.05, KF = 0.0, I_ZONE = 0.0;
        private static final double KP = 1, KI = 0.0, KD = 0, KF = 0.0, I_ZONE = 0.0, KS = 0.0715;
        public static double GEAR_RATIO = .26/*32.0/120.0*/, TICKS_PER_REVOLUTION = 8192;
        private static final double TOLERANCE = 0.0261799; //(1.5 degrees in radians)
        //private static final double
        private static final double MAX_TURRET_ROTATION = Math.PI; //in each direction, in radians

    }

    public void setPIDFCoefficients(double kP, double kI, double kD){
        turretController.setCoefficients(kP, kI, kD, 0.0, 0.0, 0.0, 0.0);
    }

    public void setEncoderOffset(double turretPosition){
        double currentTicks = encoder.getCurrentPosition();
        encoderOffset = currentTicks+((turretPosition/(2*Math.PI)/TurretParams.GEAR_RATIO)*TurretParams.TICKS_PER_REVOLUTION);
    }

    public double getPower(){
        return primaryServo.getPower();
    }
    public TurretServo(HardwareMap hwMap, Telemetry telemetry) {
        this.hwMap = hwMap;
        this.telemetry = telemetry;

        primaryServo = hwMap.get(CRServo.class, "primaryTurretServo");
        primaryServo.setDirection(DcMotorSimple.Direction.FORWARD);
        secondaryServo = hwMap.get(CRServo.class, "secondaryTurretServo");
        secondaryServo.setDirection(DcMotorSimple.Direction.FORWARD);

        encoder = hwMap.get(DcMotorEx.class, "turretEncoder");
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        timer = new ElapsedTime();

        if (!Robot.autoHasRan){
            encoderOffset = encoder.getCurrentPosition();
        }


        primaryServo.setDirection(DcMotorSimple.Direction.FORWARD);
        secondaryServo.setDirection(DcMotorSimple.Direction.REVERSE);

        turretController = new PIDFF(TurretParams.KP, TurretParams.KI, TurretParams.KD, 0.0, 0.0, 0.0, 0.0);

        turretLayer = 0;
    }

    public void reZeroTurret(){
        encoderOffset = encoder.getCurrentPosition();
        turretLayer = 0;
        lockedTurretTarget = 0.0;
    }

    public void setPower(double power) {
        primaryServo.setPower(power);
        secondaryServo.setPower(-primaryServo.getPower());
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
        double currentTime = timer.seconds();
        double dt = currentTime - lastTime;
        lastTime = currentTime;
        if (turretTarget != null) {
            double current = getTurretRadians();

            double pidOutput = turretController.calcPID(current,turretTarget, dt);
            double error = turretTarget - current;
            double power = pidOutput;
            if(Math.abs(error) > TurretParams.TOLERANCE){
                power += Math.signum(error) * TurretParams.KS;
            } else {
                power = 0;
            }
            if (current > TurretParams.MAX_TURRET_ROTATION && power > 0) power = 0;
            if (current < -TurretParams.MAX_TURRET_ROTATION && power < 0) power = 0;

            power = Range.clip(power, -1.0, 1.0);
            setPower(power*1);
        }
        else{
            primaryServo.setPower(0);
            secondaryServo.setPower(0);
        }
    }

    public boolean isAtTarget(){
        if (turretTarget == null) return false;
        return Math.abs(getTurretTarget()-getTurretRadians()) < TurretParams.TOLERANCE;
    }

    public double getTurretRadians() {
        double ticks = encoder.getCurrentPosition()-encoderOffset;
        double motorRotations = ticks/TurretParams.TICKS_PER_REVOLUTION;
        double turretRotations = motorRotations * TurretParams.GEAR_RATIO;
        return (2 * Math.PI * turretRotations)*-1;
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
