package org.firstinspires.ftc.teamcode.pedroPathing;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Leave-only auton: drives from the chosen starting position to home and holds there.
 *
 * Choose the case during Init with gamepad1 D-pad left / right, check it on the Driver
 * Station, then press Play. The last choice is remembered until the app restarts.
 */
@Autonomous(name = "AutoLeave", group = "Autonomous")
public class AutonLeave extends LinearOpMode {

    /** One starting position and where to drive from it. */
    private static class LeaveCase {
        final String name;
        final Pose start, control, home;   // control = null drives a straight line

        final boolean enabled;

        LeaveCase(String name, Pose start, Pose control, Pose home, boolean enabled) {
            this.name = name;
            this.start = start;
            this.control = control;
            this.home = home;
            this.enabled = enabled;
        }
    }

    // 0 = case 1, 1 = case 2, 2 = case 3, 3 = case 4
    private static int selected = 0;

    private static final PoseFactory POSES = PoseFactory.degrees();

    // Poses from the Pedro Visualizer export: x, y, heading in degrees.
    private static final Pose redStartOne = POSES.of(8.3091, 77.1824, 0);
    private static final Pose redHome = POSES.of(9.915, 94.711, 0);
    // The headings below are estimates (mirrored from Red and the earlier autons), replacing
    // the exported ones, which were just the direction of the line from the previous point.
    // Check them on the field.
    private static final Pose redStartTwo = POSES.of(57.0136, 4.7542, 90);
    private static final Pose blueStartTwo = POSES.of(135.001, 70.6023, 180);
    private static final Pose blueStartOne = POSES.of(94.378, 134.5268, 270);
    private static final Pose blueSpawn = POSES.of(131.1608, 44.9019, 180);

    // The last value is the safety switch: a case set to false will not move the robot.
    private final LeaveCase[] cases = {
            //            name        start         control  home       enabled
            new LeaveCase("1: Red One",  redStartOne,  null,    redHome,   true),
            new LeaveCase("2: Red Two",  redStartTwo,  null,    redHome,   true),
            new LeaveCase("3: Blue One", blueStartOne, null,    blueSpawn, true),
            new LeaveCase("4: Blue Two", blueStartTwo, null,    blueSpawn, true),
    };

    private Follower follower;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        try {
            follower = Constants.create(hardwareMap);
        } catch (RuntimeException e) {
            telemetry.addLine("Follower init FAILED - check the hardware config:");
            telemetry.addLine(String.valueOf(e.getMessage()));
            telemetry.update();
            while (!isStopRequested()) {
                sleep(50);
            }
            return;
        }
        applyStartPose();

        // Before Play: pick the case. Nothing is scheduled, so the robot will not move.
        while (!isStarted() && !isStopRequested()) {
            int change = (gamepad1.dpadRightWasPressed() ? 1 : 0)
                    - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
            if (change != 0) {
                selected = (selected + change + cases.length) % cases.length;
                applyStartPose();
            }
            follower.update();

            telemetry.addLine("D-pad left / right to choose the starting position");
            telemetry.addData("CASE", cases[selected].name);
            telemetry.addData("Status", cases[selected].enabled
                    ? "ready" : "DISABLED - robot will not move");
            addPoseTelemetry();
            telemetry.update();
        }
        if (isStopRequested()) return;

        LeaveCase chosen = cases[selected];
        if (chosen.enabled) {
            applyStartPose();
            schedule(leaveRoutine(chosen));
        }

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("CASE", chosen.name);
            if (!chosen.enabled) {
                telemetry.addLine("Case disabled - not moving");
            }
            addPoseTelemetry();
            telemetry.update();
        }
    }

    private Command leaveRoutine(LeaveCase c) {
        Path path = c.control == null
                ? line(c.start, c.home).linear(c.start, c.home)
                : curve(c.start, c.control, c.home).linear(c.start, c.home);
        return sequential(
                follow(follower, path),
                hold(follower));
    }

    // Tells the follower where the robot is sitting for the selected case.
    private void applyStartPose() {
        follower.setPose(cases[selected].start);
        follower.update();
    }

    private void addPoseTelemetry() {
        telemetry.addData("x (in)", "%.2f", follower.pose().x());
        telemetry.addData("y (in)", "%.2f", follower.pose().y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
    }
}
