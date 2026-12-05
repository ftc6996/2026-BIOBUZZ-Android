package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class Controller extends OpMode {
    private final Robot robot = new Robot();
    @Override
    public void init(){
        robot.init(hardwareMap);
        //robot.setFE(0.3);
    }
    @Override
    public void loop(){
        robot.processStates();
        /*****************************************************************
         *                                                                *
         *                        Flower Extractor                        *
         *                                                                *
         *****************************************************************/
        if(gamepad1.dpadUpWasPressed()){
            robot.setFE(0.29);
        }
        if(gamepad1.dpadDownWasPressed()){
            robot.setFE(0.6);
        }
        /*****************************************************************
         *                                                                *
         *                            Drive                               *
         *                                                                *
         *****************************************************************/
        double drive  = gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double twist  = gamepad1.right_stick_x;
        robot.move(drive, strafe, twist, time);
        /*****************************************************************
         *                                                                *
         *                           Launcher                             *
         *                                                                *
         *****************************************************************/
        if(gamepad1.right_bumper){
            if(robot.windmillServo.getPower() == 0){
                robot.setFeed(1);
            }else if(robot.windmillServo.getPower() == 1 || robot.windmillServo.getPower() == -1){
                robot.setFeed(0);
            }
        }else if(gamepad1.y){
            if(robot.windmillServo.getPower() == 0){
                robot.setFeed(-1);
            }else if(robot.windmillServo.getPower() == 1 || robot.windmillServo.getPower() == -1){
                robot.setFeed(0);
            }
        }

        if(gamepad1.rightBumperWasPressed()){
            if(robot.launchState == Robot.LaunchState.LAUNCH){
                robot.launchState = Robot.LaunchState.LAUNCHING;
            }else if(robot.launchState == Robot.LaunchState.LAUNCHING){
                robot.launchState = Robot.LaunchState.SPIN_DOWN;
            }
        }

        if(gamepad1.leftBumperWasPressed()){
            if(robot.launchState == Robot.LaunchState.IDLE || robot.launchState == Robot.LaunchState.SPIN_DOWN){
                robot.launchState = Robot.LaunchState.SPIN_UP;
            }else if(robot.launchState == Robot.LaunchState.LAUNCHING){
                robot.launchState = Robot.LaunchState.SPIN_DOWN;
            }
        }
         if(gamepad1.bWasPressed()){
             if(robot.launchState == Robot.LaunchState.LAUNCH || robot.launchState == Robot.LaunchState.LAUNCHING || robot.launchState == Robot.LaunchState.SPIN_UP){
                 robot.launchState = Robot.LaunchState.SPIN_DOWN;
             }
         }
        /*****************************************************************
         *                                                                *
         *                            Intake                              *
         *                                                                *
         *****************************************************************/
        if(gamepad1.rightTriggerWasPressed()){
            if(robot.intakeState == Robot.IntakeState.OFF){
                robot.intakeState = Robot.IntakeState.IN;
            }else if(robot.intakeState == Robot.IntakeState.IN || robot.intakeState == Robot.IntakeState.OUT){
                robot.intakeState = Robot.IntakeState.OFF;
            }
            robot.processIntake();
        }
        if(gamepad1.leftTriggerWasPressed()){
            if(robot.intakeState == Robot.IntakeState.OFF){
                robot.intakeState = Robot.IntakeState.OUT;
            }else if(robot.intakeState == Robot.IntakeState.IN || robot.intakeState == Robot.IntakeState.OUT){
                robot.intakeState = Robot.IntakeState.OFF;
            }
            robot.processIntake();
        }
        /*****************************************************************
         *                                                                *
         *                           Telemetry                            *
         *                                                                *
         *****************************************************************/
        telemetry.addData("Right Actuator Position",robot.getFE());
        telemetry.addData("Intake State:", robot.intakeState);
        telemetry.addData("Launcher Speed:", robot.getLauncher());
        telemetry.addData("Launch State", robot.launchState);
    }
}
