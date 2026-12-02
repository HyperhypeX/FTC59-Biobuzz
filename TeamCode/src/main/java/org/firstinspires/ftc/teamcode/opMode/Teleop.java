package org.firstinspires.ftc.teamcode.opMode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.OuttakePressure;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

/**
 * Controls (PS4 names):
 *   Left stick / right stick X ... drive / turn (field-centric when an IMU is configured)
 *   Options (Start) .............. reset field-centric heading
 *   R2 ........................... toggle outtake at the set velocity
 *   L2 ........................... toggle intake
 *   L1 ........................... toggle feeder
 *   R1 ........................... toggle intake + feeder together
 *   D-pad up ..................... toggle intake + feeder in reverse (jam clear)
 *   D-pad right / left ........... outtake velocity +10 / -10 rad/s
 *   D-pad down ................... unused
 *
 * Second controller (gamepad2):
 *   D-pad left / right (held) .... swivel turret
 *   Cross ........................ center turret
 *   D-pad up / down .............. pressure piece angle +/- step
 *   Square ....................... pressure piece to the pollen angle
 *   Triangle ..................... pressure piece to the nectar angle
 *   Circle ....................... pressure piece back to rest
 */
@TeleOp(name="TeleOpMain", group="TeleOpModes")
public class Teleop extends CommandOpMode {
    private static final double STICK_DEADBAND = 0.15;
    private static final double TRIGGER_THRESHOLD = 0.3;
    private static final double OUTTAKE_STEP = 10;      // rad/s per D-pad press
    private static final double OUTTAKE_MAX = 628;      // ~6000 RPM free speed in rad/s

    private final RobotHardware robot = RobotHardware.getInstance();
    private GamepadEx driver;
    private MecanumDrive drivetrain;
    private Intake intake;
    private Outtake outtake;
    private GamepadEx operator;
    private Turret turret;
    private OuttakePressure pressure;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Toggle state. Intake and feeder: 1 = forward, -1 = reverse, 0 = off.
    private boolean outtakeOn = false;
    private double outtakeTarget = RobotConstants.Outtake.outtakeVelocity;
    private int intakeDir = 0;
    private int feederDir = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        driver = new GamepadEx(gamepad1);
        robot.init(hardwareMap, driver);

        drivetrain = new MecanumDrive();
        configureDrive();

        // Everything below is null-safe: missing mechanisms are simply skipped.
        if (robot.intakeMotor != null) {
            intake = new Intake();
        }
        if (robot.outtakeMotor != null && robot.feederMotor != null) {
            outtake = new Outtake();
        }
        configureMechanisms();

        operator = new GamepadEx(gamepad2);
        if (robot.turretServo != null) {
            turret = new Turret();
            configureTurret();
        }
        if (robot.pressureServo != null) {
            pressure = new OuttakePressure();
            configurePressure();
        }

        telemetry.addData("Drive mode", robot.imu != null ? "field-centric" : "ROBOT-CENTRIC (no imu in config)");
        telemetry.addData("Intake", intake != null ? "ready" : "not in config - controls off");
        telemetry.addData("Outtake", outtake != null ? "ready" : "not in config - controls off");
        telemetry.addData("Turret", turret != null ? "ready (gamepad2)" : "not in config - controls off");
        telemetry.addData("Pressure piece", pressure != null ? "ready (gamepad2)" : "not in config - controls off");
        telemetry.update();
    }

    @Override
    public void run() {
        super.run();
        if (robot.imu != null) {
            telemetry.addData("IMU heading (deg)", "%.1f",
                    robot.imu.getRobotYawPitchRollAngles().getYaw(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES));
        }
        telemetry.addData("Outtake", outtakeOn ? "ON" : "off");
        telemetry.addData("Outtake velocity set to (rad/s)", outtakeTarget);
        if (outtake != null) {
            telemetry.addData("Outtake actual (rad/s)", outtake.getOuttakeVelocity());
        }
        telemetry.addData("Intake", dirLabel(intakeDir));
        telemetry.addData("Feeder", dirLabel(feederDir));
        if (turret != null) {
            telemetry.addData("Turret angle (deg)", "%.1f", turret.getAngle());
        }
        if (pressure != null) {
            telemetry.addData("Pressure angle (deg)", "%.1f", pressure.getAngle());
        }
        telemetry.update();
    }

    // Field-centric drive
    private void configureDrive() {
        drivetrain.setDefaultCommand(new RunCommand(() -> drivetrain.drive(
                deadband(driver.getLeftY()),
                deadband(driver.getLeftX()),
                deadband(driver.getRightX())), drivetrain));
        if (robot.imu != null) {
            driver.getGamepadButton(GamepadKeys.Button.START).whenPressed(
                    new InstantCommand(() -> robot.imu.resetYaw()));
        }
    }

    private void configureMechanisms() {
        // R2: toggle outtake
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD)
                .whenActive(new InstantCommand(() -> {
                    outtakeOn = !outtakeOn;
                    applyOuttake();
                }));

        // L2: toggle intake
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD)
                .whenActive(new InstantCommand(() -> {
                    intakeDir = intakeDir == 1 ? 0 : 1;
                    applyIntakeAndFeeder();
                }));

        // L1: toggle feeder
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new InstantCommand(() -> {
                    feederDir = feederDir == 1 ? 0 : 1;
                    applyIntakeAndFeeder();
                }));

        // R1: toggle intake + feeder together
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(new InstantCommand(() -> {
                    boolean bothForward = intakeDir == 1 && feederDir == 1;
                    intakeDir = feederDir = bothForward ? 0 : 1;
                    applyIntakeAndFeeder();
                }));

        // D-pad up: toggle intake + feeder in reverse
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> {
                    boolean bothReverse = intakeDir == -1 && feederDir == -1;
                    intakeDir = feederDir = bothReverse ? 0 : -1;
                    applyIntakeAndFeeder();
                }));

        // D-pad right / left: outtake velocity trim
        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> adjustOuttake(OUTTAKE_STEP)));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> adjustOuttake(-OUTTAKE_STEP)));
    }

    // Gamepad2: hold D-pad left/right to swivel, Cross to center. The default command only
    // runs after Play, and its first run centers the turret.
    private void configureTurret() {
        turret.setDefaultCommand(new RunCommand(() -> {
            // Capped so a long first loop cannot make the turret jump.
            double dt = Math.min(turretTimer.seconds(), 0.05);
            turretTimer.reset();
            int dir = (operator.getButton(GamepadKeys.Button.DPAD_RIGHT) ? 1 : 0)
                    - (operator.getButton(GamepadKeys.Button.DPAD_LEFT) ? 1 : 0);
            turret.moveBy(dir * RobotConstants.Turret.speed * dt);
        }, turret));
        // Cross on a PS4 pad is A.
        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(turret::center));
    }

    // Gamepad2: D-pad up/down nudges the angle, Square/Triangle jump to the pollen/nectar
    // presets, Circle goes back to rest. The default command only runs after Play and puts the
    // piece at its start angle once, so it does not move during Init.
    private void configurePressure() {
        pressure.setDefaultCommand(new RunCommand(() -> {
            if (!pressure.hasBeenCommanded()) {
                pressure.rest();
            }
        }, pressure));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> pressure.moveBy(RobotConstants.Pressure.step)));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> pressure.moveBy(-RobotConstants.Pressure.step)));
        // Square = X, Triangle = Y, Circle = B on a PS4 pad.
        operator.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(pressure::pollen));
        operator.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new InstantCommand(pressure::nectar));
        operator.getGamepadButton(GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(pressure::rest));
    }

    private void adjustOuttake(double delta) {
        outtakeTarget = Math.max(0, Math.min(OUTTAKE_MAX, outtakeTarget + delta));
        applyOuttake(); // takes effect immediately if the outtake is already running
    }

    private void applyOuttake() {
        if (outtake == null) return;
        if (outtakeOn) {
            outtake.setOuttakeVelocity(outtakeTarget);
        } else {
            outtake.stopOuttakeMotor();
        }
    }

    private void applyIntakeAndFeeder() {
        if (intake != null) {
            intake.setIntakeMotorVelocity(intakeDir * RobotConstants.Intake.intakeVelocity);
        }
        if (outtake != null) {
            outtake.setFeederVelocity(feederDir * RobotConstants.Outtake.feederVelocity);
        }
    }

    private static String dirLabel(int dir) {
        return dir > 0 ? "forward" : dir < 0 ? "REVERSE" : "off";
    }

    private static double deadband(double value) {
        return Math.abs(value) > STICK_DEADBAND ? value : 0;
    }
}
