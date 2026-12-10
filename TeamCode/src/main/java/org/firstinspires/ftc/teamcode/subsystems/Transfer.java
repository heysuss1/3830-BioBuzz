package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Transfer {
    private DcMotor intake;
    private DcMotor transfer;
    private Servo blockGate;
    private Servo flowerMech;
    double flowerMechDownPosition = 0.2;
    double flowerMechUpPosition = 0.8;
    public boolean flowerMechUp = false;
    double blockPosition;
    double openPosition;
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
    final double TRANSFER_FOR_INTAKE_SPEED = 0.6;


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
                intake.setPower(INTAKE_SPEED);
//                transfer.setPower(UPTAKE_BLOCK_SPEED);
                transfer.setPower(TRANSFER_FOR_INTAKE_SPEED);
                break;

            case UPTAKE:
//                 raiseIntake();
                 setOpenBlockGatePosition();
                 intake.setPower(INTAKE_SPEED);
                 transfer.setPower(INTAKE_SPEED);
                 break;
        }
        flowerMechUpdate();
    }

    public void flowerMechUpdate(){
        if (flowerMechUp){
            setFlowerMechUpPosition();
        } else {
            setFlowerMechDownPosition();
        }
    }
    public void setOpenBlockGatePosition(){
        blockGate.setPosition(openPosition);
    }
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
    public void setUptakeMode(){
        setTransferState(TransferStates.UPTAKE);
    }

}
