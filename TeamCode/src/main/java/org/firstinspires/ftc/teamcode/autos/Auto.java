package org.firstinspires.ftc.teamcode.autos;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;

import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;


@Autonomous
public class Auto extends OpMode {
    private DcMotor frontIntake;
    private DcMotor middleIntake;
    private DcMotor backIntake;
    private DcMotor launcher;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(59, 8.75, 90);
    private final Pose controlPose1 = p.of(24, 70, 0);
    private final Pose intakePose = p.of(10, 7.5, 270);

    private final Pose controlPose2 = p.of(21, 118, 0);
    private final Pose controlPose3 = p.of(61, 111, 0);
    private final Pose shootPose = p.of(59, 133.25, 270);
    private final Pose controlPose4 = p.of(61, 111, 0);
    private final Pose parkPose = p.of(10.25, 95.75, 270);

    private Path intake() {
        return curve(startPose, controlPose1, intakePose).tangent();
    }

    private Path shoot () {
        return curve(intakePose, controlPose2, controlPose3, shootPose).heading(Interpolator.linear(intakePose, shootPose));
    }
    private Path park() {
        return curve(shootPose, controlPose4, parkPose).heading(Interpolator.linear(intakePose, shootPose));
    }
   private Command launchSequence() {
        return sequential(
        instant(() -> launcher.setPower(-0.9)),
        waitMs(500),
        instant(() -> middleIntake.setPower(-1)),
        instant(() -> backIntake.setPower(-1)),
        waitMs(5000),
        instant(() -> middleIntake.setPower(0)),
        instant(() -> backIntake.setPower(0)),
        instant(() -> launcher.setPower(0))
        );
    }

    private Command intakeSequence() {
        return sequential(
        instant(() -> frontIntake.setPower(-1)),
        instant(() -> middleIntake.setPower(-1))
        );
    }

    private Command autoRoutine() {
        return sequential(
        launchSequence(),
        follow(follower, intake()).with(waitUntil(() -> follower.completion() >= 0.5).then(intakeSequence())),
        waitMs(2000),
        instant(() -> frontIntake.setPower(0)),
        instant(() -> middleIntake.setPower(0)),
        follow(follower, shoot()),
        launchSequence(),
        follow(follower, park())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        frontIntake = hardwareMap.get(DcMotor.class, "frontIntake");
        middleIntake = hardwareMap.get(DcMotor.class, "middleIntake");
        backIntake = hardwareMap.get(DcMotor.class, "backIntake");
        launcher = hardwareMap.get(DcMotor.class, "launcher");
    }


    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}