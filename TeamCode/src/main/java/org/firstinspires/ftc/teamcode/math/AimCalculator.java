/**
 * to calculate stuff for the turret
 */

package org.firstinspires.ftc.teamcode.math;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.Robot;

//For turret
public class AimCalculator {
    private static final double FIELD_LENGTH = 141.5;
    private double TARGET_X;
    private double HIVE_LEG_X;
    private double RIGHT_TARGET_Y;
    private double LEFT_TARGET_Y;
    private static final double MAX_SHOOTING_ANGLE = 0.3;
    //radians from y=0 to the line where we can start to shoot, should be small as possible

    public AimCalculator() {
        this.TARGET_X = 57.7;
        this.HIVE_LEG_X = 47.2;
        this.RIGHT_TARGET_Y = 55.0;
        this.LEFT_TARGET_Y = FIELD_LENGTH - RIGHT_TARGET_Y;
    }

    public double RIGHT_HIVE_AIM_BOUNDARY(double x) {
        return -Math.tan(MAX_SHOOTING_ANGLE) * Math.abs(x-TARGET_X) + RIGHT_TARGET_Y;
    }

    public double LEFT_HIVE_AIM_BOUNDARY(double x) {
        return Math.tan(MAX_SHOOTING_ANGLE) * Math.abs(x-TARGET_X) + LEFT_TARGET_Y;
    }

    public void updateTargetPosition(double newTargetX, double newRightTargetY) {
        this.TARGET_X = newTargetX;
        this.RIGHT_TARGET_Y = newRightTargetY;
        this.HIVE_LEG_X = newTargetX - 10.5;
        this.LEFT_TARGET_Y = newRightTargetY + 31.5;
    }

    /**
    From the driver's POV, the angle that the turret should be pointing at. Not subtracted from
    the heading of the robot yet. The set values are meant to predict roughly where it needs to
    point without wasting computing power pointing at the goal when we can't shoot there.
     Reference here: ≈≈
     **/
    public Double calcRawTargetYaw(Pose pose) {
        double x = pose.x();
        double y = pose.y();
//        double targetX = (team == Robot.Team.RED) ? FieldConstants.BOTTOM_RED_HIVE_POS.x() : FieldConstants.BOTTOM_BLUE_HIVE_POS.x();
//        double topTargetY = (team == Robot.Team.RED) ? FieldConstants.TOP_RED_HIVE_POS.y() : FieldConstants.TOP_BLUE_HIVE_POS.y();
//        double bottomTargetY = (team == Robot.Team.RED) ? FieldConstants.BOTTOM_RED_HIVE_POS.y() : FieldConstants.BOTTOM_BLUE_HIVE_POS.y();
//

        if (y < RIGHT_HIVE_AIM_BOUNDARY(x)) { //in the aim @ right hive zone
            //aim towards right hive target
            return Math.atan2(RIGHT_TARGET_Y - y, TARGET_X - x);
        } else if (y > LEFT_HIVE_AIM_BOUNDARY(x)) { //in the aim @ left hive zone
            //aim towards left hive target
            return Math.atan2(LEFT_TARGET_Y - y, TARGET_X - x);
        } else if (x < HIVE_LEG_X) { //closer to the drivers
            if (y < FIELD_LENGTH / 2.0) {
                //aim at pi/6 ish rads
                return Math.PI / 6.0;
            } else {
                //aim at -pi/6 ish rads
                return -Math.PI / 6.0;
            }
        } else if (HIVE_LEG_X < x && x < FIELD_LENGTH - HIVE_LEG_X) { //under the hives
            if (y < FIELD_LENGTH / 2.0) {
                //aim at pi/2 rads
                return Math.PI / 2.0;
            } else {
                //aim at -pi/2 rads
                return -Math.PI / 2.0;
            }
        } else if (FIELD_LENGTH - HIVE_LEG_X < x) { //in the zone across from drivers
            if (y < FIELD_LENGTH / 2.0) {
                //aim at 5pi/6 ish rads
                return 5.0 * Math.PI / 6.0;
            } else {
                //aim at -5pi/6 ish rads
                return -5.0 * Math.PI / 6.0;
            }
        } else {
            //if somehow none of the above conditions are met? I covered the entire plane tho :sob:
            return null;
        }
    }



}
