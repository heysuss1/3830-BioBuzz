package org.firstinspires.ftc.teamcode.opmodes.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.testers.TransferTest;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;



@Config
@TeleOp (name = "Scrimmage TeleOp")
public class ScrimBotTele extends LinearOpMode {

    public static double power = 0;

    boolean isUp = true;

    Robot robot;
    public void runOpMode(){
        robot = new Robot(hardwareMap, telemetry);
        robot.transfer.setCloseBlockGatePosition();
        waitForStart();

        while (opModeIsActive()){

            robot.follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );
            robot.flywheel.setPower(power);
            if (gamepad1.rightBumperWasPressed()){
                robot.transfer.setIntakeMode();
            } else if (gamepad1.circleWasPressed()){
                robot.transfer.setEmptyMode();
            } else if (gamepad1.xWasPressed()){
                robot.transfer.setHoldMode();
            } else if (gamepad1.rightTriggerWasPressed()){
                robot.transfer.setUptakeMode(true);
            }

            if (gamepad1.dpadUpWasPressed()){
                isUp = true;
                robot.transfer.setFlowerMechUpPosition();
            }
            if (gamepad1.dpadDownWasPressed()){
                isUp = false;
                robot.transfer.setFlowerMechDownPosition();
            }

            if(isUp){
                robot.transfer.setFlowerMechUpPosition();
            } else {
                robot.transfer.setFlowerMechDownPosition();
            }
            robot.follower.update();
            telemetry.addData("X", robot.follower.pose().x());
            telemetry.addData("Y", robot.follower.pose().y());
            telemetry.addData("heading", robot.follower.pose().heading() * (180/Math.PI));
            telemetry.addData("Is it up?", isUp);

            robot.transfer.transferUpdate();
            telemetry.update();
//            transfer.transferUpdate();

        }
    }

}
