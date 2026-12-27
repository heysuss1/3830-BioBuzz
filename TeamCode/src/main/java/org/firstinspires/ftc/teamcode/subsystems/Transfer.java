package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Transfer {

    //Position down - 0.66
    //Position up - 0
    private DcMotor intake;
    private DcMotor transfer;
    public Servo blockGate;
    public Servo flowerMech;
    double flowerMechDownPosition = 0.66;
    double flowerMechUpPosition = 0;
    public boolean flowerMechUp = false;
    double blockPosition = .835;
    double leftOpenPosition = 1;
    double rightOpenPosition = .635;
    private double intakeLeftUpPosition;
    private double intakeRightUpPosition;
    private double intakeLeftDownPosition;
    private double intakeRightDownPosition;
    private double rampLeftUpPosition;
    private double rampRightUpPosition;
    private double rampLeftDownPosition;
    private double rampRightDownPosition;
    // intake, uptake speed constants
    TransferStates transferState = TransferStates.HOLD;
    final double INTAKE_SPEED = 1;
    final double TRANSFER_FOR_INTAKE_SPEED = 0.5;
    public double TRANSFER_FOR_UPTAKE_SPEED = .65;


    public Transfer(HardwareMap hwMap){
        intake = hwMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        transfer = hwMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setPower(0);

        blockGate = hwMap.get(Servo.class, "blockGate");
        flowerMech = hwMap.get(Servo.class, "flowerMech");

//        raiseIntakeR = hwMap.get(Servo.class, "raiseIntakeR");
//        raiseIntakeL = hwMap.get(Servo.class, "raiseIntakeL");
//        rampLeft = hwMap.get(Servo.class, "rampLeft");
//        rampRight = hwMap.get(Servo.class, "rampRight");


    }
    enum TransferStates{
        INTAKE, UPTAKE, HOLD, EMPTY
    }

    public TransferStates getTransferState(){
        return transferState;
    }
    public void setTransferState(TransferStates transferState){
        this.transferState = transferState;
    }
//    public void raiseIntake(){ //sets the ramp down, intake up
//        raiseIntakeL.setPosition(intakeLeftUpPosition);
//        raiseIntakeR.setPosition(intakeRightUpPosition);
//        rampLeft.setPosition(rampLeftDownPosition);
//        rampRight.setPosition(rampRightDownPosition);
//    }
//    public void lowerIntake(){ //sets the intake down, sets the ramp up
//        raiseIntakeL.setPosition(intakeLeftDownPosition);
//        raiseIntakeR.setPosition(intakeRightDownPosition);
//        rampLeft.setPosition(rampLeftUpPosition);
//        rampRight.setPosition(rampRightUpPosition);
//    }

    public void transferUpdate(){
        switch(transferState){
            case HOLD:
                intake.setPower(0);
                transfer.setPower(0);
//                raiseIntake();
                break;
            case EMPTY:
//                raiseIntake();
                intake.setPower(-INTAKE_SPEED);
                transfer.setPower(-INTAKE_SPEED);
                break;
            case INTAKE:
//                lowerIntake();
                setCloseBlockGatePosition();
                intake.setPower(INTAKE_SPEED);
//                transfer.setPower(UPTAKE_BLOCK_SPEED);
                transfer.setPower(TRANSFER_FOR_INTAKE_SPEED);
                break;

            case UPTAKE:
//                 raiseIntake();
                 setOpenBlockGatePositionLeft();
                 intake.setPower(INTAKE_SPEED);
                 transfer.setPower(TRANSFER_FOR_UPTAKE_SPEED);
                 break;
        }
    }
    public void setOpenBlockGatePositionLeft(){
        blockGate.setPosition(leftOpenPosition);
    }
    public void setOpenBlockGatePositionRight(){blockGate.setPosition(rightOpenPosition);}
    public void setCloseBlockGatePosition(){
        blockGate.setPosition(blockPosition);
    }
    public void setFlowerMechDownPosition(){
        flowerMech.setPosition(flowerMechDownPosition);
    }
    public void setFlowerMechUpPosition(){
        flowerMech.setPosition(flowerMechUpPosition);
    }
    public void setHoldMode(){
        setTransferState(TransferStates.HOLD);
    }
    public void setIntakeMode(){
        setTransferState(TransferStates.INTAKE);

    }
    public void setEmptyMode(){
        setTransferState(TransferStates.EMPTY);
    }
    public void setUptakeMode(boolean isLeft){
        if (isLeft) setOpenBlockGatePositionLeft();
        else {
            setOpenBlockGatePositionRight();
        }
        setTransferState(TransferStates.UPTAKE);
    }

    public void setBlock(){

    }


}
