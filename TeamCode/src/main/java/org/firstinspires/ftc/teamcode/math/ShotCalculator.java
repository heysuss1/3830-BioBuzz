package org.firstinspires.ftc.teamcode.math;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.Robot;

import java.nio.file.Path;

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
        // meet 2 old: return 1.8513 * d * d - 114.88236 * d + 5073.6896;
        // meet 2 take 2: return -0.0312795*d*d*d+3.32811*d*d-96.08846*d+3989.91144;
        /* old new meet 2 if (d < 29) { //new
            return 4.16667*d*d - 187.5*d + 5233.33;
        } else if (29 <= d && d <= 37) {
            return 6.25*d + 3118.75;
        } else {
            return -2.64986*d*d + 249.37177*d - 2260.08;
        }
         */
        return 12.92832*d+2884.55711;
    }
    private double pitchRegress(double d) { //returns the servo position

        // I'd suggest a degree-2
        //meet 1: return -0.2182 * Math.atan(1.03464 * d - 22.63423) + 0.32795;
        /*
        if (d <= 29) {
            return Range.clip(-0.0893443*d + 2.57049, 0, 1);
        } else {
            return 0;
        }
         */
        if (d >= 34){
            return 0;
        } else if ((d<34)&&(d>28)){
            return 0.1;
        } else {
            return Range.clip(0.00223214*(d*d)-0.149643*d+2.58429,0,1);
        }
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
