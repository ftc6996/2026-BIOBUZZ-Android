package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.Robot;

@TeleOp
public class Servos extends OpMode {
    private final Robot robot = new Robot();
    @Override
    public void init(){
        robot.init(hardwareMap);
        robot.setFE(0.29);
    }
    private double RAPos;
    @Override
    public void loop(){
        if(gamepad1.dpadUpWasPressed()){
            RAPos -= 0.01;
        }
        if(gamepad1.dpadDownWasPressed()){
            RAPos += 0.01;
        }
        if(gamepad1.yWasPressed()){
            robot.setFE(0.3);
            RAPos = 0.3;
        }
        if(gamepad1.aWasPressed()){
            robot.setFE(0.7);
            RAPos = 0.7;
        }
        if(gamepad1.bWasPressed()){
            robot.setFE(RAPos);
        }
        telemetry.addData("Right Actuator Target Position",RAPos);
        telemetry.addData("Right Actuator Position",robot.getFE());
        telemetry.addLine("Controls:");
        telemetry.addLine("     UP-------------Y");
        telemetry.addLine("     DOWN-----------A");
        telemetry.addLine("    +INCREMENT------UP_ARROW");
        telemetry.addLine("    -INCREMENT------DOWN_ARROW");
    }
}
