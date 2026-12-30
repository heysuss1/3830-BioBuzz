package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.math.AimCalculator;

public class DelayedFire {


    private final Robot robot;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime totalTimer = new ElapsedTime();
    private final double SHOT_TIME = 10;
    private final double TIME_TO_SHOOT = .115;
    private final double SHOT_DELAY = 0.3;
    private final double MAX_DELAY = 0.6;
    public static double shotCount = 0;
    public enum FireStates{START, FEED, DELAY, DONE}
    FireStates fireState = FireStates.DONE;
    public FireStates getFireState(){
        return fireState;
    }
    public void setFireState(FireStates fireState){
        timer.reset();
        this.fireState = fireState;
    }
    public DelayedFire(Robot robot) {
        this.robot = robot;
    }
    public boolean isFinished(){
        return fireState == FireStates.DONE;
    }
    public void start(){
        setFireState(FireStates.START);
        totalTimer.reset();
    }


    //This current system has you press a button and then shoot and it's done, you look for more (auto shooting more not yet created)
    public void update(){
        switch(fireState) {
            case START:
                shotCount = 0;
                if (robot.allSystemsReady() || (timer.seconds() > 2)) {
                    setFireState(FireStates.FEED);
                }
                break;
            case FEED:
                robot.transfer.setUptakeMode(false);
                if (timer.seconds() >= TIME_TO_SHOOT){
                    shotCount += 1;
                    robot.transfer.setHoldMode();
                    robot.transfer.setCloseBlockGatePosition();
                    if (shotCount >= 4){
                        setFireState(FireStates.DONE);
                    } else {
                        setFireState(FireStates.DELAY);
                    }
                }
                if (totalTimer.seconds() > SHOT_TIME) {
                    end(false);
                    setFireState(FireStates.DONE);
                    robot.flywheel.setTargetRPM(null);
                }
                break;
            case DELAY:
                if (robot.flywheel.isAtTarget() && (timer.seconds() > SHOT_DELAY || timer.seconds() > MAX_DELAY)){
                    setFireState(FireStates.FEED);
                }
                break;
            case DONE:
                robot.transfer.setCloseBlockGatePosition();
                break;
        }
    }
    public void end(boolean interrupted) {
        robot.transfer.setHoldMode();
    }


}
