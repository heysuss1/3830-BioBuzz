package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.controllers.PIDFF;
import org.firstinspires.ftc.teamcode.subsystems.TurretServo;
import org.opencv.core.Mat;

@Config
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends LinearOpMode {
    // gains — copy into TurretServo.TurretParams when done
    public static double kP = 0, kI = 0, kD = 0, kS = 0;
    public static double integralMax = 0;

    // must match TurretServo.TurretParams
    public static double MAX_DEG = 45;          // soft limit each way
    public static double TOLERANCE_DEG = 1.5;
    Robot robot;

    public static double gearRatio = 0;

    // test settings
    public static boolean manualMode = true;
    public static double manualPower = 0.1;     // also how you find kS: raise until it barely moves
    public static double targetA_Deg = 0;
    public static double targetB_Deg = 30;
    public static double maxPower = 0.6;        // power cap while tuning

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Turret must point forward NOW — TurretServo zeroes in its constructor
        robot = new Robot(hardwareMap, telemetry);
        PIDFF controller = new PIDFF(kP, kI, kD, 0, 0, 0, integralMax);
        ElapsedTime timer = new ElapsedTime();
        double lastTime = 0;
        boolean useB = false;

        telemetry.addLine("Turret pointing forward? It zeroed on init.");
        telemetry.update();
        waitForStart();
        timer.reset();

        while (opModeIsActive()) {

            TurretServo.TurretParams.GEAR_RATIO = gearRatio;
            double now = timer.seconds();
            double dt = now - lastTime;
            lastTime = now;
            
            if (gamepad1.aWasPressed()) useB = !useB;

            double currentDeg = (robot.turret.getTurretRadians());   // read once
            double targetDeg = Range.clip(useB ? targetB_Deg : targetA_Deg, -MAX_DEG, MAX_DEG);
            double errorDeg = targetDeg - currentDeg;

            double power;
            if (manualMode) {
                if (gamepad1.dpad_right) power = manualPower;
                else if (gamepad1.dpad_left) power = -manualPower;
                else power = 0;
                controller.reset();
            } else {
                controller.setCoefficients(kP, kI, kD, 0, 0, 0, integralMax);
                // same order as TurretServo.update(): measured, target
                power = controller.calcPID(Math.toDegrees(currentDeg), Math.toDegrees(targetDeg), dt);
                if (Math.abs(errorDeg) > TOLERANCE_DEG) {
                    power += Math.signum(errorDeg) * kS;
                } else {
                    power = 0;
                }
            }

            // soft limits: never push further past the limit (protects wires)
            if (currentDeg > MAX_DEG && power > 0) power = 0;
            if (currentDeg < -MAX_DEG && power < 0) power = 0;
            power = Range.clip(power, -maxPower, maxPower);
            robot.turret.setPower(power*-1);

            telemetry.addData("mode", manualMode ? "MANUAL (dpad L/R)" : "PID (A = swap target)");
            telemetry.addData("targetDeg", targetDeg);
            telemetry.addData("turret position", robot.turret.getTurretRadians() * (180.0/Math.PI));
            telemetry.addData("turretDeg", currentDeg);
            telemetry.addData("errorDeg", errorDeg);
            telemetry.addData("power", power);
            telemetry.update();
        }
        robot.turret.setPower(0);
    }
}