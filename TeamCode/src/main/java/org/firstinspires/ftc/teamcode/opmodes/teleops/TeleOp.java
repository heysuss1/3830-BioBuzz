package org.firstinspires.ftc.teamcode.opmodes.teleops;


import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.Fire;
import org.firstinspires.ftc.teamcode.math.AimCalculator;
import org.firstinspires.ftc.teamcode.math.ShotCalculator;
import org.firstinspires.ftc.teamcode.math.Vector;

import java.lang.reflect.Field;
import java.util.Timer; //idk if this is the right one

/*
public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set("pinpoint");
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(-4.108851275106115);
    c.yPodOffset.set(-3.2070775670329414);
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
});
 */

@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Main Tele")
public class TeleOp extends LinearOpMode {
    private Robot robot;
    ElapsedTime loopTimer = new ElapsedTime();
    //Placeholder before runner is created:
    Fire fire;

    boolean transferActive = false;
    boolean autoShoot = true;


    boolean telemetryMode = true;
    double regressionRPMOffset = 0;
    double turretOffset = 0;
    Double targetRPM = 3430.0;
    public static double kP, kI, kD, kF;
    public static double hive_x = 57.6;
    public static double hive_y = 51.8;
    boolean flowerMechUp = false;
    public static double bottomTurretTargetX = 58;
    public static double bottomTurretTargetY = 55;
    Pose resetPose = new Pose(6, 57.1, Math.toRadians(0));
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        fire = new Fire(robot);

        kP = 1.5;

        Robot.Team team = Robot.Team.RED;

        robot.implementManualBulkReads();
        if (Robot.autoHasRan){
            robot.startFromTeleop();
            Robot.autoHasRan = false;
        } else {
            robot.follower.setPose(new Pose(52.8, 8.2, Math.toRadians(90))); //blue starting pose
        }
//        robot.follower.setPose(new Pose(53, 8.2, Math.toRadians(90)));
        waitForStart();
        while (opModeIsActive()) {
            FieldConstants.BOTTOM_RED_HIVE_POS = new Pose(hive_x, hive_y);
            robot.turret.setPIDFCoefficients(kP, kI, kD);
            double loopMiliseconds = loopTimer.milliseconds();
            loopTimer.reset();
            robot.aimCalc.updateTargetPosition(bottomTurretTargetX, bottomTurretTargetY);
            robot.turret.calcTurretTarget(
                    robot.aimCalc.calcRawTargetYaw(robot.follower.pose()),
                    robot.follower.pose().heading()
            );

            robot.setRobotCentricDriving(gamepad1); //robot centric for now, can be field



            if (gamepad2.squareWasPressed()){
                autoShoot = !autoShoot;
            }
            if (gamepad1.backWasPressed()){
                robot.follower.setPose(resetPose);
            }
            if (gamepad1.dpadUpWasPressed()){
                robot.transfer.setFlowerMechUpPosition();
            }
            if (gamepad1.dpadDownWasPressed()){
                robot.transfer.setFlowerMechDownPosition();
            }
            if (gamepad2.dpadRightWasPressed()){
                robot.turret.lockedTurretTarget += Math.toRadians(5);
            }

            if(gamepad1.leftBumperWasPressed()){
                flowerMechUp = !flowerMechUp;
            }
            if (gamepad2.dpadLeftWasPressed()){
                robot.turret.lockedTurretTarget -= Math.toRadians(5);
            }
            if (gamepad2.leftBumperWasPressed()){
                robot.turret.lockTurret = !robot.turret.lockTurret;
            }
            if (gamepad2.rightTriggerWasPressed()){
                robot.turret.reZeroTurret();
            }
            if (gamepad1.right_bumper){
                robot.transfer.setIntakeMode();
                transferActive = true;
            }
            if (gamepad1.rightBumperWasReleased()){
                transferActive = false;
            }
            if (gamepad1.circleWasPressed()){
                transferActive = true;
                robot.transfer.setEmptyMode();
            } if (gamepad1.xWasPressed()){
                transferActive = false;
            }
            if (!transferActive){
                    robot.transfer.setHoldMode();
            }

            if(gamepad1.leftTriggerWasPressed()){
                robot.transfer.flowerMechUp = !robot.transfer.flowerMechUp;
            }
            if (gamepad1.rightTriggerWasPressed()){
                fire.start();
            }



            if (gamepad2.backWasPressed()){

            }
            if (gamepad2.dpadDownWasPressed()){
                if (autoShoot){
                    regressionRPMOffset -= 50;
                } else {
                    targetRPM -= 100;
                }
            }
            if (gamepad2.dpadUpWasPressed()){
                if (autoShoot){
                    regressionRPMOffset += 50;
                } else {
                    targetRPM += 100;
                }
            }

            //WHen back button is pressed, swap the team ur on
            if (gamepad2.backWasPressed()){
                team = (team == Robot.Team.BLUE) ? Robot.Team.RED : Robot.Team.BLUE;
            }

            //When dpad up is pressed, turns always have shooter on/off
            if (gamepad2.triangleWasPressed()){
                robot.flywheel.setAlwaysShoot(!robot.flywheel.getAlwaysShoot());
            }

            if (flowerMechUp){
                robot.transfer.setFlowerMechDownPosition();
            } else {
                robot.transfer.setFlowerMechUpPosition();
            }
            //When dpad down is pressed, reset the target pos of the right goal
            //to where the robot is currently sitting
//            if (gamepad1.dpadDownWasPressed()) {
//                robot.aimCalc.updateTargetPosition(
//                        robot.follower.pose().x(),
//                        robot.follower.pose().y()
//                );
//            }
            //ShotCalc update adjusts the RPM necessary to get into the goal
            robot.shotCalc.update(robot.follower.pose(), robot.getTeam(),
                    Vector.pedroVelocityToVector(robot.follower.velocity()));
            if (autoShoot){
                robot.flywheel.setTargetRPM(robot.shotCalc.getRPM()+regressionRPMOffset);
                robot.hood.setPitchTarget(robot.shotCalc.getPitch());
            } else {
                robot.flywheel.setTargetRPM(targetRPM);
                // 506 was here  lmaooooo
                robot.hood.setPitchTarget(0.0);
            }
//            robot.flywheel.setTargetRPM(robot.shotCalc.getRPM());
//            robot.flywheel.setTargetRPM(0.0);

            fire.update();
            robot.update();
            robot.setTeam(team);

            if (telemetryMode){
                telemetry.addData("Time", "%.2f", loopMiliseconds);
                telemetry.addData("x", robot.follower.pose().x());
                telemetry.addData("y", robot.follower.pose().y());
                telemetry.addData("heading", Math.toDegrees(robot.follower.pose().heading()));
                telemetry.addData("is turret locked", robot.turret.lockTurret);
                telemetry.addData("auto shoot", autoShoot);
                telemetry.addData("turret pos", robot.turret.getTurretRadians() * (180/Math.PI));
                telemetry.addData("passover turret position", Robot.turretPosition);
                telemetry.addData("pitch", robot.shotCalc.getPitch());
                telemetry.addData("Power that the turret is getting", robot.turret.getPower());
                telemetry.addData("Fire State", fire.getFireState());
            }

            telemetry.addData("distance to goal", robot.shotCalc.getDistance());
            if (autoShoot){
                telemetry.addData("target rpm", robot.shotCalc.getRPM());
            } else {
                telemetry.addData("target rpm", targetRPM);
            }

            telemetry.addData("regression offset", regressionRPMOffset);
            telemetry.addData("current rpm of the robot", robot.flywheel.getRPM());
            if (robot.turret.getTurretTarget() != null){
                telemetry.addData("turret target", robot.turret.getTurretTarget() * (180.0/Math.PI));
            }

            telemetry.update();
            robot.clearCache();
        }
    }
}
