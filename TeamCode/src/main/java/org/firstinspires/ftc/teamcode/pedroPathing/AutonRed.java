package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.*;

import com.bylazar.field.Line;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

@Autonomous(name = "AutoRed", group = "Autonomous")

public class AutonRed extends LinearOpMode {

    private Follower follower;
    private final RobotHardware robot = RobotHardware.getInstance();
    private Intake intake;     // null if not in the hub config
    private Outtake outtake;   // null if not in the hub config

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Time limit for the drive into the intake spot. The wall can stop the robot short of the
    // end point, and this lets the auton carry on anyway.
    private static final double INTAKE_TIMEOUT_MS = 4000;

    // Extra time spent at the intake spot, with the intake still running, before driving back.
    // 0 = no stop; 1000 = one second.
    private static final double INTAKE_PAUSE_MS = 0;

    // How long the robot waits at the shoot position with the feeder running.
    private static final double SHOOT_MS = 3000;

    // The outtake is switched off in auto until it has been tested. Set to true to run it
    // for the whole auto.
    private static final boolean RUN_OUTTAKE = false;

    // Poses from the Pedro Visualizer export. Heading is in degrees.
    private final Pose start = poseFactory.of(56.0715, 8, 90);
    private final Pose shoot = poseFactory.of(56.38, 36.0264, 90);
    private final Pose intakeStart = poseFactory.of(56.38, 36.0264, 270);
    private final Pose intakeControl = poseFactory.of(11.3108, 33.9912, 0);
    private final Pose intakeEnd = poseFactory.of(5.2008, 3.5917, 270);
    private final Pose returnControl = poseFactory.of(52.4281, 17.6557, 0);
    private final Pose returnShoot = poseFactory.of(55.7141, 35.6306, 90);
    private final Pose spawnControl = poseFactory.of(17.3867, 20.666, 0);
    private final Pose spawn = poseFactory.of(9.0906, 94.9196, 0);

    // Autonomous routine.
    //   Intake: from leaving the shoot position until the robot is back at it.
    //   Feeder: while shooting at the shoot position, and also during the intake drives.
    public Command autoRoutine() {
        return sequential(
                // start -> shoot position
                follow(follower, line(start, shoot).linear(start, shoot)),
                // shoot the preloads
                instant(() -> setFeeder(true)),
                waitMs(SHOOT_MS),
                instant(() -> setIntake(true)),
                // curve into the intake spot, giving up after INTAKE_TIMEOUT_MS
                race(
                        follow(follower, curve(intakeStart, intakeControl, intakeEnd)
                                .linear(intakeStart, intakeEnd)),
                        waitMs(INTAKE_TIMEOUT_MS)),
                waitMs(INTAKE_PAUSE_MS),
                // intake spot -> back to shoot
                follow(follower, curve(intakeEnd, returnControl, returnShoot)
                        .linear(intakeEnd, returnShoot)),
                // shoot what was collected: intake off, feeder keeps running
                instant(() -> setIntake(false)),
                waitMs(SHOOT_MS),
                instant(() -> setFeeder(false)),
                // shoot position -> spawn, turning from 90 to 0 gradually along the curve
                follow(follower, curve(returnShoot, spawnControl, spawn).linear(returnShoot, spawn)),
                hold(follower, spawn)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        try {
            // Mechanisms first, so Pedro's own drivetrain setup is applied last.
            robot.init(hardwareMap);
            follower = Constants.create(hardwareMap);
        } catch (RuntimeException e) {
            // Usually a hardware-config mismatch (e.g. no device named "pinpoint").
            // Show it on the Driver Station instead of crashing the OpMode.
            telemetry.addLine("Follower init FAILED - check the hardware config:");
            telemetry.addLine(String.valueOf(e.getMessage()));
            telemetry.update();
            while (!isStopRequested()) {
                sleep(50);
            }
            return;
        }
        intake = robot.intakeMotor != null ? new Intake() : null;
        outtake = robot.outtakeMotor != null && robot.feederMotor != null ? new Outtake() : null;
        follower.setPose(start);
        follower.update();

        // Before Play: keep reading the Pinpoint so the pose shows on the Driver Station.
        // Nudge the robot by hand and watch x/y to check the Pinpoint tracks correctly.
        // (Nothing is scheduled yet, so the follower is idle and the robot will not move.)
        while (!isStarted() && !isStopRequested()) {
            follower.update();
            telemetry.addLine("Ready - place robot at start pose, then press Play");
            telemetry.addData("Intake", intake != null ? "ready" : "not in config");
            telemetry.addData("Outtake", outtake != null ? "ready" : "not in config");
            addPoseTelemetry();
            telemetry.update();
        }
        if (isStopRequested()) return;
        if (RUN_OUTTAKE && outtake != null) {
            outtake.setOuttakeVelocity(RobotConstants.Outtake.outtakeVelocity);
        }
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            addPoseTelemetry();
            if (outtake != null) {
                telemetry.addData("Outtake actual (rad/s)", outtake.getOuttakeVelocity());
            }

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    private void setIntake(boolean on) {
        if (intake != null) {
            intake.setIntakeMotorVelocity(on ? RobotConstants.Intake.intakeVelocity : 0);
        }
    }

    private void setFeeder(boolean on) {
        if (outtake != null) {
            outtake.setFeederVelocity(on ? RobotConstants.Outtake.feederVelocity : 0);
        }
    }

    private void addPoseTelemetry() {
        telemetry.addData("x (in)", "%.2f", follower.pose().x());
        telemetry.addData("y (in)", "%.2f", follower.pose().y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
    }
}
