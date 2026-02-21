package org.firstinspires.ftc.teamcode.pedroPathing;


import androidx.core.view.ViewPropertyAnimatorListener;


import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


import dev.nextftc.core.commands.CommandManager;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.ParallelRaceGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.FollowPath;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;


@Autonomous
public class RedAuto extends NextFTCOpMode{


    private DcMotorEx rshoot;
    private DcMotorEx lshoot;
    private DcMotor intake;
    private DcMotor belt;
    private Servo push;
    private Servo servo;
    private CRServo helper;


    public final Pose startPose = new Pose(27, 131.8, Math.toRadians(320)).mirror();
    final Pose preScorePose = new Pose(50, 115, Math.toRadians(324)).mirror();
    final Pose row1Line = new Pose(48, 85, Math.toRadians(180)).mirror(), row1Grab = new Pose(17, 85, Math.toRadians(180)).mirror(), row1Score = new Pose(50, 93, Math.toRadians(320)).mirror();
    final Pose row2Line = new Pose(50, 60, Math.toRadians(180)).mirror(), row2Grab = new Pose(12, 60, Math.toRadians(180)).mirror(), row2ScoreCP = new Pose(53, 58).mirror(), row2Score = new Pose(50, 93, Math.toRadians(315)).mirror();
    final Pose row3Line = new Pose(50, 35.5, Math.toRadians(180)).mirror(), row3Grab = new Pose(10, 35.5, Math.toRadians(180)).mirror(), row3Score = new Pose(58, 107, Math.toRadians(330)).mirror();




    public PathChain pathPreScore;
    public PathChain pathRow1Line;
    public PathChain pathRow1Grab;
    public PathChain pathRow1Score;
    public PathChain pathRow2Line;
    public PathChain pathRow2Grab;
    public PathChain pathRow2Score;


    public PathChain pathRow3Line;
    public PathChain pathRow3Grab;
    public PathChain pathRow3Score;


    public void buildPaths(){


        pathPreScore = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(startPose, preScorePose))
                .setLinearHeadingInterpolation(startPose.getHeading(), preScorePose.getHeading())
                .build();


        pathRow1Line = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(preScorePose, row1Line))
                .setLinearHeadingInterpolation(preScorePose.getHeading(), row1Line.getHeading())
                .build();


        pathRow1Grab = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row1Line, row1Grab))
                .setLinearHeadingInterpolation(row1Line.getHeading(), row1Grab.getHeading())
                .build();


        pathRow1Score = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row1Grab, row1Score))
                .setLinearHeadingInterpolation(row1Grab.getHeading(), row1Score.getHeading())
                .build();


        pathRow2Line = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row1Score, row2Line))
                .setLinearHeadingInterpolation(row1Score.getHeading(), row2Line.getHeading())
                .build();


        pathRow2Grab = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row2Line, row2Grab))
                .setLinearHeadingInterpolation(row2Line.getHeading(), row2Grab.getHeading())
                .build();


        pathRow2Score = PedroComponent.follower().pathBuilder()
                .addPath(new BezierCurve(row2Grab,  row2ScoreCP, row2Score)) .setLinearHeadingInterpolation(row2Grab.getHeading(), row2Score.getHeading())
                .build();


        pathRow3Line = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row2Score, row3Line))
                .setLinearHeadingInterpolation(row2Score.getHeading(), row3Line.getHeading())
                .build();


        pathRow3Grab = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row3Line, row3Grab))
                .setLinearHeadingInterpolation(row3Line.getHeading(), row3Grab.getHeading())
                .build();


        pathRow3Score = PedroComponent.follower().pathBuilder()
                .addPath(new BezierLine(row3Grab, row3Score))
                .setLinearHeadingInterpolation(row3Grab.getHeading(), row3Score.getHeading())
                .build();




    }


    public RedAuto () {
        addComponents(new PedroComponent(Constants::createFollower));
    }


    private void Shoot_3 () {


        lshoot.setVelocity(1090);
        rshoot.setVelocity(1090);
        // Shooter up to speed
        sleep(10);
        // Unlock and Shoot All
        servo.setPosition(0.5);
        belt.setPower(0.5);
        intake.setPower(0.5);
        helper.setPower(1);
        sleep(2500);
        // turn all off or reset
        push.setPosition(0);
        servo.setPosition(0.1);
        belt.setPower(0);
        intake.setPower(0);
        helper.setPower(0);
        sleep(10);


    }


    private void Shoot_3_pt_2 () {


        lshoot.setVelocity(1090);
        rshoot.setVelocity(1090);
        // Shooter up to speed
        sleep(10);
        // Unlock and Shoot All
        servo.setPosition(0.5);
        belt.setPower(0.5);
        intake.setPower(0.5);
        helper.setPower(1);
        sleep(2500);
        // turn all off or reset
        push.setPosition(0);
        servo.setPosition(0.1);
        belt.setPower(0);
        intake.setPower(0);
        helper.setPower(0);
        sleep(10);

    }


    private void Flywheels_On () {
        lshoot.setVelocity(1100);
        rshoot.setVelocity(1100);
    }


    private void Intake_On () {
        belt.setPower(1);
        intake.setPower(.7);
    }


    private void Intake_Off () {
        belt.setPower(0);
        intake.setPower(0);
    }


    private SequentialGroup AutonomousRoutine (){


        rshoot = hardwareMap.get(DcMotorEx.class, "rshoot");
        lshoot = hardwareMap.get(DcMotorEx.class, "lshoot");
        intake = hardwareMap.get(DcMotor.class, "intake");
        belt = hardwareMap.get(DcMotor.class, "belt");
        push = hardwareMap.get(Servo.class, "push");
        servo = hardwareMap.get(Servo.class, "servo");
        helper = hardwareMap.get(CRServo.class, "helper");


        rshoot.setDirection(DcMotorEx.Direction.REVERSE);
        lshoot.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        belt.setDirection(DcMotor.Direction.FORWARD);
        rshoot.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        lshoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        belt.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rshoot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        lshoot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        belt.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        push.setDirection(Servo.Direction.REVERSE);
        push.setPosition(0);
        servo.setDirection(Servo.Direction.FORWARD);
        servo.setPosition(0.1);
        helper.setDirection(CRServo.Direction.REVERSE);


        PedroComponent.follower().setStartingPose(startPose);


        buildPaths();


        InstantCommand shootCommand = new InstantCommand(() -> {


            Shoot_3();
        });


        InstantCommand shootAgainCommand = new InstantCommand(() -> {


            Shoot_3_pt_2();
        });


        InstantCommand prepShootCommand = new InstantCommand(() -> {


            Flywheels_On();
        });


        InstantCommand intakeCommand = new InstantCommand(() -> {


            Intake_On();


        });


        InstantCommand intakeOffCommand = new InstantCommand(() -> {


            Intake_Off();
        });


        return new SequentialGroup(
                new ParallelGroup(prepShootCommand),
                new FollowPath(pathPreScore),
                new ParallelGroup(shootCommand),
                new FollowPath(pathRow1Line),
                new ParallelGroup(intakeCommand),
                new FollowPath(pathRow1Grab),
                new ParallelGroup(intakeOffCommand),
                new FollowPath(pathRow1Score),
                new ParallelGroup(shootAgainCommand),
                new FollowPath(pathRow2Line),
                new ParallelGroup(intakeCommand),
                new FollowPath(pathRow2Grab),
                new ParallelGroup(intakeOffCommand),
                new FollowPath(pathRow2Score),
                new Delay(.75),
                new ParallelGroup(shootAgainCommand),
                new FollowPath(pathRow3Line),
                new ParallelGroup(intakeCommand),
                new FollowPath(pathRow3Grab),
                new ParallelGroup(intakeOffCommand),
                new FollowPath(pathRow3Score),
                new Delay(.75),
                new ParallelGroup(shootAgainCommand));
    }


    @Override
    public void onStartButtonPressed()
    {
        SequentialGroup autoCommands = AutonomousRoutine();
        autoCommands.schedule();
    }
    @Override
    public void onUpdate()
    {
        CommandManager.INSTANCE.run();
    }
}

