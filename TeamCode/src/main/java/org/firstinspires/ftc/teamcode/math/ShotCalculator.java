package org.firstinspires.ftc.teamcode.math;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.Robot;

public class ShotCalculator
{
    //UNITS: INCHES, SECONDS, ROTATIONS PER MINUTE, RADIANS
    //RPY is RPM, Pitch, and yaw
    //XYZ is cartesian

    //inputs
    Vector hivePos;
    Vector robotPos;
    Vector robotVel;

    //coefficients
    double k = 1; // ball velocity * k = RPM
    //regression coefficients go here

    //outputs
    double rpm = 0;
    double distance = 0;
    double pitch = 0;
    double yaw = 0;

    //constructor (was yeeted)

    private Pose getHiveTarget(Pose robotPos){
        double hivePos_x;
        double hivePos_y;
            if (robotPos.y() > 70.75){
                hivePos_x = FieldConstants.TOP_RED_HIVE_POS.x();
                hivePos_y = FieldConstants.TOP_RED_HIVE_POS.y();
            } else {
                hivePos_x = FieldConstants.BOTTOM_RED_HIVE_POS.x();
                hivePos_y = FieldConstants.BOTTOM_RED_HIVE_POS.y();
            }

        return new Pose(hivePos_x, hivePos_y);
    }
    //update outputs
    public void update(Pose robotPos, Robot.Team team, Vector robotVel) {
        //TODO: refactor to use pedro poses (they have their own inbuilt distance functions)
        //TODO: go to pedropathing and see what velocity they return and refactor ur code to use that
        //pedro stuff goes here to update robotPos, robotVel, hivePos
        double hivePos_x = getHiveTarget(robotPos).x();
        // I want richies big fat cock (chicken btw)
        double hivePos_y = getHiveTarget(robotPos).y();


        Vector robotVector = new Vector(robotPos.x(), robotPos.y(), 6.7); //idk what z is
        Vector hiveVector = new Vector(hivePos_x,hivePos_y, 6.7); // idk what z is


        //Calculate R,P,Y for a stationary robot
        Vector deltaPos = hiveVector.minus(robotVector);
        double distance = deltaPos.absXY();

        double rpm /*Temp*/ = rpmRegress(distance);
        double pitch /*Temp*/ = pitchRegress(distance);
        double yaw /*Temp*/ = Math.atan2( deltaPos.y(), deltaPos.x()  );

        //Convert to X,Y,Z so you can subtract robot movement
//        double ballSpeed = rpmTemp / k;
//        Vector ballVelTemp = Vector.rpyToXYZ(ballSpeed, pitchTemp, yawTemp);
//        Vector ballVel = ballVelTemp.minus(robotVel);

        //Convert back to R,P,Y
//        double radius = ballVel.radius();
//        this.rpm = radius*k;
//        this.pitch = ballVel.pitch();
//        this.yaw = ballVel.yaw();
        this.rpm = rpmRegress(distance);
        this.pitch = pitchRegress(distance);
        this.yaw =  Math.atan2( deltaPos.y(), deltaPos.x()  );
        this.distance = distance;
    }

    public double getDistance(){
        return this.distance;
    }

    //regressions
    //see https://www.desmos.com/calculator/zz6c359i9y
    //meet 2: https://www.desmos.com/calculator/b7catfoboa
    private double rpmRegress(double d) { //returns the rpm
        // using the xy distance to the hive, determine rpm
        // I'd suggest a degree-2
        // meet 1: return 0.4447 * d * d - 15.16*d + 3147.72;
        return 1.8513 * d * d - 114.88236 * d + 5073.6896;
    }
    private double pitchRegress(double d) { //returns the servo position

        // I'd suggest a degree-2
        return -0.2182 * Math.atan(1.03464 * d - 22.63423) + 0.32795;
    }

    //getters
    public double getRPM(){
        return this.rpm;
    }
    public double getPitch(){
        return this.pitch;
    }
    public double getYaw(){
        return this.yaw;
    }
}
