package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Limelight {

    private HardwareMap hwMap;
    private Telemetry telemetry;
    private Follower follower;
    private Limelight3A limelight;
    public boolean hiveIsDown = false;

    private static final double LIMELIGHT_HEIGHT = 8.0; //inches ACTUALLY MEASURE THIS
    private static final double LIMELIGHT_FORWARD_OFFSET = 4.0; //inches ACTUALLY MEASURE THIS TOO
    //ACUTALLY ACCOUNT FOR THIS
    private double tx, ty, ta, tv;
    public Limelight(HardwareMap hwMap, Telemetry telemetry, Follower follower) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        this.telemetry = telemetry;
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public void update() {
        LLResult result = limelight.getLatestResult();
        if (result != null) {
            if (result.isValid()) {
                tx = result.getTx();
                ty = result.getTy();
                ta = result.getTa();
                //Pose3D botpose = result.getBotpose();
                telemetry.addData("tx", tx);
                telemetry.addData("ty", ty);
                telemetry.addData("ta", ta);
//                telemetry.addData("tv", tv);
                //telemetry.addData("Botpose", botpose.toString());
//                if(tv != 1)
                hiveIsDown = false;


            }else {
                hiveIsDown = true;
            }
            telemetry.addData("is the result valid?", result.isValid());
        }
    }

    public Pose getTargetPose() {
        double x = follower.pose().x();
        double y = follower.pose().x();
        double heading = follower.pose().heading();

        double cameraDeltaX = LIMELIGHT_FORWARD_OFFSET * Math.cos(heading);
        double cameraDeltaY = LIMELIGHT_FORWARD_OFFSET * Math.sin(heading);

        double cameraToBallDistance = LIMELIGHT_HEIGHT / Math.tan(ty);

        //note: it's -tx because tx is measured clockwise, not because the angles need to be subtracted
        double ballDeltaX = cameraToBallDistance * Math.cos(heading - tx);
        double ballDeltaY = cameraToBallDistance * Math.cos(heading - tx);

        double targetX = x + cameraDeltaX + ballDeltaX;
        double targetY = y + cameraDeltaY + ballDeltaY;

        return new Pose(targetX, targetY);
    }

    public boolean isHiveDown(){
        return hiveIsDown;
    }


}
