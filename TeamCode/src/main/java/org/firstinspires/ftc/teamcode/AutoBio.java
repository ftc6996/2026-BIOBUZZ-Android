package org.firstinspires.ftc.teamcode;

//import static org.firstinspires.ftc.teamcode.Pedro.Constants.*;
//import static org.firstinspires.ftc.teamcode.Constants.Game.*;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Pedro.Constants;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "AutoBio")
public class AutoBio extends OpMode{
    private enum AutonomousState {
        ONE,
        TWO,
        THREE
    }
    private final double tile =  23.58333333;
    private final Robot robot = new Robot();
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime launchtime = new ElapsedTime();
    private ElapsedTime passthroughtime = new ElapsedTime();
    private AutonomousState autonomousState= AutonomousState.ONE;
    //private Pose2D currentPos = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
    //private Pose2D targetPos = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    /*****************************************************************
     *                                                                *
     *                           Poses                                *
     *                                                                *
     *****************************************************************/
    private final Pose startPose = p.of(tile*2.5, 8.0, 270);
    private final Pose flower1 = p.of(tile*2,tile*4.875,90);
    private final Pose flower1Gather = p.of(tile*2,tile*5.25,90);
    private final Pose flower2 = p.of(tile*1,tile*2,180);
    private final Pose flower2Gather = p.of(tile*0.75,tile*2,180);
    private final Pose shootPose1 = p.of(tile*2.5, tile*5.4, 90);
    private final Pose shootPose2 = p.of(tile*2.5, tile*0.6, 270);
    private final Pose parkPose = p.of(tile, tile*4, 180);
    ////////////////////////////Controls///////////////////////////////
    private final Pose controlPose6 = p.of(tile*0.25, tile*3.25, 180);
    private final Pose controlPose5 = p.of(tile*2.5, tile*3, 180);
    private final Pose controlPose4 = p.of(tile*2.125, tile*2.25, 180);
    private final Pose controlPose3 = p.of(tile*0.125,tile*3.75,180);
    private final Pose controlPose2 = p.of(tile*1.875, tile*4.125, 225);
    //private final Pose controlPose2 = p.of(tile*2.25, tile*5.125, 180); original controlPose2
    private final Pose controlPose1 = p.of(tile*0.25,tile*3.25,90);

    private final Pose flower1GatherRotate1 = p.of(flower1Gather.x()+0.01, flower1Gather.y(), 80);
    private final Pose flower1GatherRotate2 = p.of(flower1Gather.x()-0.02, flower1Gather.y(), 100);
    /*****************************************************************
     *                                                                *
     *                             Paths                              *
     *                                                                *
     *****************************************************************/
    private Path move0() {return line(startPose, shootPose2).linear(startPose, shootPose2);}
    private Path move1() {return curve(shootPose2, controlPose1, flower1).linear(shootPose2, flower1);}
    private Path move2() {return line(flower1, flower1Gather).linear(flower1, flower1Gather);}
    private Path turn1() {return line(flower1Gather, flower1GatherRotate1).linear(flower1Gather, flower1GatherRotate1);}
    private Path turn2() {return line(flower1GatherRotate1, flower1GatherRotate2).linear(flower1GatherRotate1, flower1GatherRotate2);}
    private Path turn3() {return line(flower1GatherRotate2, flower1Gather).linear(flower1GatherRotate2, flower1Gather);}
    //private Path move3() {return curve(flower1Gather, controlPose2, shootPose).linear(flower1Gather, shootPose);}
    private Path move3() {return line(flower1Gather, shootPose1).linear(flower1Gather, shootPose1);}
    private Path move4() {return curve(shootPose1, controlPose2, parkPose).linear(shootPose1, parkPose);}
    private Path move5() {return curve(shootPose1, controlPose3, controlPose4, flower2).linear(shootPose1, flower2);}
    private Path move6() {return line(flower2, flower2Gather).linear(flower2, flower2Gather);}
    private Path move7() {return curve(flower2Gather, controlPose5, controlPose6, shootPose1).linear(flower2Gather, shootPose1);}
    /*****************************************************************
     *                                                                *
     *                          Ivy Commands                          *
     *                                                                *
     *****************************************************************/
    private Command launch = Command.build()
        .setStart(() -> {
            // executed on start
            robot.launchState = Robot.LaunchState.IDLE;
        })
        .setExecute(() -> {
            // executed on execute
            robot.setIntake(1);
            if(robot.launchState == Robot.LaunchState.IDLE){
                robot.launchState = Robot.LaunchState.SPIN_UP;
            }else if(robot.launchState == Robot.LaunchState.LAUNCH){
                robot.launchState = Robot.LaunchState.LAUNCHING;
                launchtime.reset();
            }else if(robot.launchState == Robot.LaunchState.LAUNCHING) {
                if (launchtime.seconds() > 4) {
                    robot.launchState = Robot.LaunchState.SPIN_DOWN;
                    robot.setIntake(0);
                }
            }
        })
        .setDone(() -> {
            // return true to end the command
            if(robot.launchState == Robot.LaunchState.SPIN_DOWN){
                return true;
            }else{
                return false;
            }
        })
        .setEnd(endCondition -> {
            // executed on end
        })
        .requiring(/* requirements */);
        //.setInterruptedBehavior(/* interrupted behavior */)
        //.setBlockedBehavior(/* blocked behavior */)
        //.setConflictBehavior(/* conflict behavior */)
        //.setPriority(/* priority */);
    private Command FEdown = Command.build()
        .setStart(() -> {
            // executed on start
        })
        .setExecute(() -> {
            // executed on execute
            robot.setFE(0.68);
        })
        .setDone(() -> {
            // return true to end the command
            if(robot.getFE() >= 0.69 && robot.getFE() <= 0.67){
                return true;
            }else{
                return false;
            }
        })
        .setEnd(endCondition -> {
            // executed on end
        })
        .requiring(/* requirements */);
        //.setInterruptedBehavior(/* interrupted behavior */)
        //.setBlockedBehavior(/* blocked behavior */)
        //.setConflictBehavior(/* conflict behavior */)
        //.setPriority(/* priority */);
    private Command FEup = Command.build()
        .setStart(() -> {
            // executed on start
        })
        .setExecute(() -> {
            // executed on execute
            robot.setFE(0.29);
        })
        .setDone(() -> {
            // return true to end the command
            if(robot.getFE() >= 0.3 && robot.getFE() <= 0.28){
                return true;
            }else{
                return false;
            }
        })
        .setEnd(endCondition -> {
            // executed on end
        })
        .requiring(/* requirements */);
        //.setInterruptedBehavior(/* interrupted behavior */)
        //.setBlockedBehavior(/* blocked behavior */)
        //.setConflictBehavior(/* conflict behavior */)
        //.setPriority(/* priority */);
    private Command intakeStart = Command.build()
            .setStart(() -> {
                // executed on start
            })
            .setExecute(() -> {
                // executed on execute
                robot.setIntake(1);
            })
            .setDone(() -> {
                // return true to end the command
                if(robot.getIntake() >= 0.98){
                    return true;
                }else{
                    return false;
                }
            })
            .setEnd(endCondition -> {
                // executed on end
            })
            .requiring(/* requirements */);
            //.setInterruptedBehavior(/* interrupted behavior */)
            //.setBlockedBehavior(/* blocked behavior */)
            //.setConflictBehavior(/* conflict behavior */)
            //.setPriority(/* priority */);
            private Command intakeStop = Command.build()
                .setStart(() -> {
                    // executed on start
                })
                .setExecute(() -> {
                    // executed on execute
                    robot.setIntake(0);
                })
                .setDone(() -> {
                    // return true to end the command
                    if(robot.getIntake() == 0){
                        return true;
                    }else{
                        return false;
                    }
                })
                .setEnd(endCondition -> {
                    // executed on end
                })
                .requiring(/* requirements */);
    //.setInterruptedBehavior(/* interrupted behavior */)
    //.setBlockedBehavior(/* blocked behavior */)
    //.setConflictBehavior(/* conflict behavior */)
    //.setPriority(/* priority */);
    private Command passthroughStart = Command.build()
                .setStart(() -> {
                    // executed on start
                    passthroughtime.reset();
                })
                .setExecute(() -> {
                    // executed on execute
                    if(passthroughtime.seconds() >= 1){
                        robot.windmillServo.setPower(1);
                    }
                })
                .setDone(() -> {
                    // return true to end the command
                    if(robot.windmillServo.getPower() >= 0.98){
                        return true;
                    }else{
                        return false;
                    }
                })
                .setEnd(endCondition -> {
                    // executed on end
                })
                .requiring(/* requirements */);
    //.setInterruptedBehavior(/* interrupted behavior */)
    //.setBlockedBehavior(/* blocked behavior */)
    //.setConflictBehavior(/* conflict behavior */)
    //.setPriority(/* priority */);
    private Command passthroughStop = Command.build()
        .setStart(() -> {
            // executed on start
            passthroughtime.reset();
        })
        .setExecute(() -> {
            // executed on execute
            if(passthroughtime.seconds() >= 0){
                robot.windmillServo.setPower(1);
            }
        })
        .setDone(() -> {
            // return true to end the command
            if(robot.windmillServo.getPower() == 0){
                return true;
            }else{
                return false;
            }
        })
        .setEnd(endCondition -> {
            // executed on end
        })
        .requiring(/* requirements */);
        //.setInterruptedBehavior(/* interrupted behavior */)
        //.setBlockedBehavior(/* blocked behavior */)
        //.setConflictBehavior(/* conflict behavior */)
        //.setPriority(/* priority */);
    private Command waitfordistanceleft = Command.build()
            .setStart(() -> {
                // executed on start
            })
            .setExecute(() -> {
                // executed on execute
            })
            .setDone(() -> {
                // return true to end the command
                if(follower.distanceToEndpoint() <= 24){
                    return true;
                }else{
                    return false;
                }
            })
            .setEnd(endCondition -> {
                // executed on end
            })
            .requiring(/* requirements */);
    private Command autoRoutine() {
        return sequential(
            follow(follower, move0()),
            waitMs(500),
            deadline(
                launch,
                sequential(
                    waitMs(2000),
                    FEdown
                )
            ),
            deadline(
                follow(follower, move1()),
                FEdown
            ),
            deadline(//intake
                follow(follower, move2()),
                intakeStart,
                passthroughStart
            ),
            deadline(
                parallel(
                    follow(follower, turn1()),
                    waitMs(500)
                ),
                intakeStart
            ),
            deadline(
                parallel(
                    follow(follower, turn2()),
                    waitMs(500)
                ),
                intakeStart
            ),
            deadline(
                parallel(
                    follow(follower, turn3()),
                    waitMs(500)
                ),
                intakeStart
            ),
            deadline(
                follow(follower, move3()),
                intakeStop,
                passthroughStop
            ),
            launch,
            /*parallel( early park
                follow(follower, move4()),
                FEdown
            )*/
            parallel(
                follow(follower, move5()),
                sequential(
                    waitfordistanceleft,
                    FEdown
                )
            ),
            parallel(
                intakeStart,
                follow(follower, move6()),
                passthroughStart
            ),
            deadline(
                follow(follower, move7()),
                FEup,
                passthroughStop
            ),
            launch,
            parallel(
                follow(follower, move4()),
                FEdown
            )
        );
    }


    @Override
    public void init(){
        robot.init(hardwareMap);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        robot.setFE(0.29);
    }
    @Override
    public void start(){
        schedule(autoRoutine());
    }
    @Override
    public void loop(){
        robot.processStates();
        //run();
        follower.update();
        Scheduler.execute();
        telemetry.addData("Auto State", autonomousState);
        telemetry.addData("Launch State", robot.launchState);
        telemetry.addData("Ivy auto state", autoRoutine());
        telemetry.addData("X Pos", robot.getPinpointPosition().getX(DistanceUnit.INCH));
        telemetry.addData("Y Pos", robot.getPinpointPosition().getY(DistanceUnit.INCH));
        telemetry.addData("Heading", robot.getPinpointPosition().getHeading(AngleUnit.DEGREES));
        telemetry.addLine();
        telemetry.addData("FE position", robot.getFE());
    }
    public void run() {
        switch (autonomousState) {
            case ONE:
                if(robot.launchState == Robot.LaunchState.IDLE){
                    robot.launchState = Robot.LaunchState.SPIN_UP;
                }else if(robot.launchState == Robot.LaunchState.LAUNCH){
                    robot.launchState = Robot.LaunchState.LAUNCHING;
                    runtime.reset();
                }else if(robot.launchState == Robot.LaunchState.LAUNCHING){
                    if(runtime.seconds() > 4){
                        robot.launchState = Robot.LaunchState.SPIN_DOWN;
                    }
                }else if(robot.launchState == Robot.LaunchState.SPIN_DOWN){
                    autonomousState = AutonomousState.TWO;
                }
                break;
            case TWO:
                schedule(follow(follower, move1()));
                robot.setFE(0.68);
                if(!follower.following()){
                    autonomousState = AutonomousState.THREE;
                }
            case THREE:
                //robot.stop();
                if(!follower.isBusy()){
                    //autonomousState = autonomousState.FOUR;
                }
                break;
        }
    }
}
