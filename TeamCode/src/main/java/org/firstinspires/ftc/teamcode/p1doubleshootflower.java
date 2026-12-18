package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "p1doubleshootflower", group = "Autonomous")
public class p1doubleshootflower extends LinearOpMode {
    public final int LAUNCHER_TARGET_VELOCITY =1350;
    public final int LAUNCHER_MIN_VELOCITY = 1300;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private DcMotorEx launcher = null;
    private ElapsedTime shootTimer = new ElapsedTime();
    private ElapsedTime collectTimer = new ElapsedTime();
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.1974, 6.0265, 270);
    private final Pose point1 = poseFactory.of(6.4396, 7.8992, 270);
    private final Pose point1Control1 = poseFactory.of(48.0416, 40.7429, 0);
    private final Pose path2Start = poseFactory.of(6.4396, 7.8992, 270);
    private final Pose path2 = poseFactory.of(58.613, 129.3466, 90);
    private final Pose path2Control1 = poseFactory.of(42.2645, 28.0033, 0);
    private final Pose path2Control2 = poseFactory.of(17.5294, 114.0476, 0);
    private final Pose point3Start = poseFactory.of(58.613, 129.3466, 0);
    private final Pose point3 = poseFactory.of(52.3095, 130.0114, 90);
    private final Pose point3Control1 = poseFactory.of(43.9264, 98.0979, 0);
    private final Pose point4Start = poseFactory.of(52.3095, 130.0114, 0);
    private final Pose point4 = poseFactory.of(59.3177, 129.0764, 90);
    private final Pose point5Start = poseFactory.of(59.3177, 129.0764, 0);
    private final Pose point5 = poseFactory.of(10.3927, 91.9282, 90);
    private final Pose point5Control1 = poseFactory.of(46.4495, 104.8272, 0);
    Command sleep = Command.build()
            .setStart(() -> {
                launcher.setVelocity(0);
                shootTimer.reset();
                windmillServo.setPower(0);
            })
            .setExecute(() -> {
                if(launcher.getVelocity()>0){
                    windmillServo.setPower(0);//set windmill power
                }
            })
            .setDone(() -> {
                return shootTimer.seconds() > 15.0; //long enough to shoot 4 shots
            })
            .setEnd(endCondition -> {
                launcher.setVelocity(0.0);
                windmillServo.setPower(0);
                //stop windmill
            });
    Command shoot = Command.build()
            .setStart(() -> {
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                shootTimer.reset();
                windmillServo.setPower(0);
            })
            .setExecute(() -> {
                if(launcher.getVelocity()>LAUNCHER_MIN_VELOCITY){
                    windmillServo.setPower(2);//set windmill power
                }
            })
            .setDone(() -> {
                return shootTimer.seconds() > 5.0; //long enough to shoot 4 shots
            })
            .setEnd(endCondition -> {
                launcher.setVelocity(0.0);
                windmillServo.setPower(0);
                //stop windmill
            });

    Command collect = Command.build()
            .setStart(() -> {
                launcher.setPower(0);
                windmillServo.setPower(0);
                intake.setPower(1);
                leftIntakeServo.setPower(1);
                rightIntakeServo.setPower(1);
                collectTimer.reset();
            })
            .setExecute(() -> {

            })
            .setDone(() -> {
                return collectTimer.seconds() > 5.0;
            })            .setEnd(endCondition -> {
                launcher.setPower(0);
                windmillServo.setPower(0);
                leftIntakeServo.setPower(0);
                rightIntakeServo.setPower(0);
                intake.setPower(0);
            })
            ;
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shoot,
                follow(follower, path1()),
                collect,
                follow(follower, path2()),
                shoot,
                follow(follower, path3()),
                collect,
                follow(follower, path4()),
                shoot,
                follow(follower, path5())
        );
    }

    // Autonomous routine
    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        intake.setZeroPowerBehavior(BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setDirection(CRServo.Direction.REVERSE);
        windmillServo.setDirection(CRServo.Direction.REVERSE);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(path2Start, path2Control1, path2Control2, path2).linear(path2Start, path2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
}

