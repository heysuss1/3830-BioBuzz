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



@Autonomous(name = "One tip Repeated")
public class OneTipRepeated extends LinearOpMode{

    enum PathState{
        START,
        SHOOTING,
        INTAKE,
        PARKING,
        DONE
    }

    Robot robot;
    int shotCount = 0;

    PathState state = PathState.START;
    Fire fire;
    Timer timer;

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(52.8, 8.2, 90);
        private final Pose loadingZonePoint = poseFactory.of(9.52, 7.68, 180);
//        private final Pose start_2 = poseFactory.of(56.648, 7.6757, 179.9487);
            private final Pose parkPoint = poseFactory.of(12, 92.54, 90);
        private final Pose parkPointControl = poseFactory.of(9.4716, 20.3571, 90);

        public Path toLoadingZone() {
            return Paths.line(start, loadingZonePoint).linear(start, loadingZonePoint,0.4);
        }

        public Path backToShoot() {
            return Paths.line(loadingZonePoint, start).linear(loadingZonePoint, start, 0.6);
        }

        public Path toPark() {
            return Paths.curve(start, parkPointControl, parkPoint).constant(Math.toRadians(0));
        }
        public void setState(PathState state){
            this.state = state;
            timer.reset();
        }
        public void pathUpdate(){
        switch (state){
            case START:
                robot.flywheel.setTargetRPM(Robot.AUTO_RPM);
                //If the robot is done moving, (so it was either never moving or is that the end of its path),
                //then start shooting.
                if (!robot.follower.isBusy()){
                    fire.start();
                    setState(PathState.SHOOTING);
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
                        robot.follower.follow(toPark());
                        setState(PathState.PARKING);
                    }
                }
                break;
            case INTAKE:
                if (!robot.follower.isBusy()){
                    robot.follower.follow(backToShoot());
                    setState(PathState.START);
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
            Robot.autoHasRan = false;
            robot = new Robot(hardwareMap, telemetry);
            fire = new Fire(robot);
            robot.follower.setPose(start);
            robot.transfer.setFlowerMechUpPosition();

            Robot.autoHasRan = true;
            timer = new Timer();
            waitForStart();
            while (opModeIsActive()){


                fire.update();
//                pathUpdate();
                robot.limelight.update();
                telemetry.addData("test!", "e");
                telemetry.addData("Auto State", state);
                telemetry.addData("Fire State", fire.getFireState());

                telemetry.addData("Position", robot.follower.pose());
                telemetry.addData("Shot Count", shotCount);
                telemetry.addData("Current turret pose", Math.toRadians(robot.turret.getTurretRadians()));
                telemetry.addData("Is the hive down", robot.limelight.isHiveDown());
                telemetry.update();
                robot.flywheel.setTargetRPM(3480.0);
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
