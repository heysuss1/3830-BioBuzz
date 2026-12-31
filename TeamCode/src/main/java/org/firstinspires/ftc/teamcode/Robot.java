package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.math.AimCalculator;
import org.firstinspires.ftc.teamcode.math.ShotCalculator;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TurretServo;

import java.util.List;



public class Robot {
    List<LynxModule> allHubs;
    public final Hood hood;
    public final Flywheel flywheel;
    public final TurretServo turret;
    public final Transfer transfer;
    public final Follower follower;
    public final Limelight limelight;

    public AimCalculator aimCalc;
    public double speed = .5;
    public static double turretPosition = 0;
    public enum Team {RED, BLUE}
    Team team = Team.RED;
    public ShotCalculator shotCalc; //will be made final once cade shenanigans are figured and sorted out

    public static Pose teleOpStartPose;
    public static final Double AUTO_RPM = 2800.0;
    public static Boolean autoHasRan = false;

    public Robot(HardwareMap hwMap, Telemetry telemetry){
        follower = Constants.create(hwMap);
//        driveTrain = new Drive(hwMap);
        hood = new Hood(hwMap, telemetry);
        flywheel = new Flywheel(hwMap);
        aimCalc = new AimCalculator();
        turret = new TurretServo(hwMap, telemetry);

        transfer = new Transfer(hwMap);
        limelight = new Limelight(hwMap, telemetry, follower);
        allHubs = hwMap.getAll(LynxModule.class);
        shotCalc = new ShotCalculator();
    }

    public Team getTeam(){
        return team;
    }
    public void setTeam(Team team){
        this.team = team;
    }
    public void setRobotCentricDriving(Gamepad  gamepad1){
        follower.manual(
        -gamepad1.left_stick_y * speed,
        -gamepad1.left_stick_x * speed,
        -gamepad1.right_stick_x * speed
        );

    }
    public void setFieldCentricDriving(Gamepad gamepad1){
        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);

    }
    public void implementManualBulkReads(){
        for(LynxModule hub : allHubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }
    public void clearCache(){
        for(LynxModule hub : allHubs){
            hub.clearBulkCache();
        }
    }
    public boolean allSystemsReady(){
        return (flywheel.isAtTarget() /*hood.isAtTarget()*/ /*&& turret.isAtTarget()*/);
    }
    public static void setTeleOpStartPose(Pose pose, Double turretAngle){
        teleOpStartPose = pose;
        turretPosition = turretAngle;
    }

    public void startFromTeleop(){
        if (autoHasRan){
            turret.setEncoderOffset(turretPosition);
            follower.setPose(teleOpStartPose);
        }
    }

    public void update(){
        follower.update();
        turret.update();
        flywheel.updateFly();
        transfer.transferUpdate();
        hood.update();
    }
}
