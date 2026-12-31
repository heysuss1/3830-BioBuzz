package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.Fire;


@Autonomous (name = "Two Tip Autonomous")
public class TwoTipAuto extends LinearOpMode {

    enum PathState{
        START,
        SHOOTING,
        INTAKE,
        PARKING,
        DONE
    }

    Robot robot;
    int shotCount = 0;
    int intakeCount = 0;

    PathState state = PathState.START;
    Fire fire;
    Timer timer;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(52.8, 8.2, 90);
    private final Pose loadingZonePoint = poseFactory.of(9.52, 7.68, 180);
    private final Pose startOfFlower1 = poseFactory.of(16.06, 46.23, 180);
    private final Pose hive2HivePoint = poseFactory.of(53.4904, 126.2922, -115.0569);
    private final Pose startOfFlower2 = poseFactory.of(46.74, 122.43, 90);
    private final Pose point6 = poseFactory.of(46.5508, 129.6989, -88.446);
    private final Pose flower1ControlPoint = poseFactory.of(55.66, 36.77, 90);
    private final Pose parkingPose = poseFactory.of(12.04, 120.8421, 14.3937);



        public Path toLoadingZone() {
            return Paths.line(start, loadingZonePoint).linear(start, loadingZonePoint,0.4);
        }

        public Path backToShoot() {
            return Paths.line(loadingZonePoint, start).linear(loadingZonePoint, start, 0.6);
        }

        public Path toFlower1(){
            return Paths.curve(start, flower1ControlPoint, startOfFlower1).linear(start, startOfFlower1, 0.6);
        }
        public Path toFlower2(){
            return Paths.line(hive2HivePoint, startOfFlower2).linear(hive2HivePoint, startOfFlower2, 0.4);
        }
        public Path toShootFromFlower2(){
            return Paths.line(startOfFlower2, hive2HivePoint).linear(startOfFlower2, hive2HivePoint, 0.4);
        }
        public Path toHive2Shoot(){
            return Paths.line(startOfFlower1, hive2HivePoint).linear(startOfFlower1, hive2HivePoint, 0.6);
        }
        public Path toPark(){
            return Paths.line(hive2HivePoint, parkingPose).linear(hive2HivePoint, parkingPose);
        }
        public void setState(PathState state){
            this.state = state;
            timer.reset();
        }
        public void pathUpdate(){
        switch (state){
            case START:
                robot.flywheel.setTargetRPM(Robot.AUTO_RPM);
                robot.transfer.setFlowerMechUpPosition();
                //If the robot is done moving, (so it was either never moving or is that the end of its path),
                //then start shooting.
                if (!robot.follower.isBusy() && shotCount != 1){
                    fire.start();
                    setState(PathState.SHOOTING);
                } else{
                    robot.follower.follow(toFlower1());
                    //TODO: fix it
//                    setState();
                }
                break;
            case SHOOTING:

                //If its done shooting, and it was the first shot, go intake. If it was the second shot, then go park.
                if (fire.isFinished()){
                    shotCount += 1;
                    if (shotCount == 1){
                        robot.transfer.setIntakeMode();
                        robot.follower.follow(toLoadingZone());
                        setState(PathState.INTAKE);
                    } else if (shotCount == 2) {
                        robot.transfer.setIntakeMode();

                        robot.follower.follow(toFlower1());
                        robot.transfer.setFlowerMechDownPosition();
                        setState(PathState.INTAKE);
                    } else if (shotCount == 3){
                        robot.transfer.setFlowerMechDownPosition();
                        robot.transfer.setIntakeMode();
                        robot.follower.follow(toFlower2());
                        setState(PathState.INTAKE);
                    } else if (shotCount == 4){
                        robot.follower.follow(toPark());
                        setState(PathState.PARKING);
                    }
                }
                break;
            case INTAKE:

                if (!robot.follower.isBusy()){
                    if (intakeCount == 0){
                        robot.follower.follow(backToShoot());
                        intakeCount += 1;
                        setState(PathState.START);
                    } else if (intakeCount == 1){
                        if (timer.seconds() > 2){
                            robot.follower.follow(toHive2Shoot());
                            intakeCount += 1;
                            setState(PathState.START);
                        }
                    } else if (intakeCount == 2){
                        if (timer.seconds() > 2){
                            robot.follower.follow(toShootFromFlower2());
                            intakeCount += 1;
                            setState(PathState.START);
                        }
                    }

                }

                break;
            case PARKING:
                if (!robot.follower.isBusy()){
                    setState(PathState.DONE);
                }
                break;
            case DONE:
                break;

        }
    }

    public void runOpMode(){
            robot = new Robot(hardwareMap, telemetry);
            fire = new Fire(robot);
            robot.follower.setPose(start);

            Robot.autoHasRan = true;
            timer = new Timer();
            waitForStart();
            while (opModeIsActive()){


                fire.update();
                pathUpdate();
                telemetry.addData("Auto State", state);
                telemetry.addData("Fire State", fire.getFireState());

                telemetry.addData("Position", robot.follower.pose());
                telemetry.addData("Shot Count", shotCount);
                telemetry.addData("Is the hive down", robot.limelight.isHiveDown());
                telemetry.update();
                robot.flywheel.setTargetRPM(3580.0);
                robot.turret.calcTurretTarget(
                        robot.aimCalc.calcRawTargetYaw(robot.follower.pose()),
                        robot.follower.pose().heading()
                );
                robot.hood.setPitchTarget(0.0);
                Robot.setTeleOpStartPose(robot.follower.pose(), robot.turret.getTurretRadians());
                robot.update();
                Robot.setTeleOpStartPose(robot.follower.pose(), robot.turret.getTurretRadians());
            }
    }

}