package org.firstinspires.ftc.teamcode.opmodes.testers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;


@TeleOp(name = "Gate Servo")
@Config
public class GateServoGetter extends LinearOpMode {

    public static double gateServoPosition = 0.0;
    Robot robot;
    public static double step = 0.05;
    public void runOpMode(){

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        robot = new Robot(hardwareMap, telemetry);
        waitForStart();
        while (opModeIsActive()){
            if (gamepad1.dpadUpWasPressed()){
                gateServoPosition += step;
            }
            if (gamepad1.dpadDownWasPressed()){
                gateServoPosition -= step;
            }

            robot.transfer.flowerMech.setPosition(gateServoPosition);
            telemetry.addData("Gate Servo Position", gateServoPosition);
            telemetry.update();
            waitForStart();
        }
    }
}
