package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

public class RobotConstants {
    public static class Drivetrain {
        public static String leftFront = "frontLeftMotor";
        public static String leftRear = "backLeftMotor";
        public static String rightFront = "frontRightMotor";
        public static String rightRear = "backRightMotor";
        public static DcMotorSimple.Direction leftFrontDirection = DcMotorSimple.Direction.REVERSE;
        public static DcMotorSimple.Direction leftRearDirection = DcMotorSimple.Direction.REVERSE;
        public static DcMotorSimple.Direction rightFrontDirection = DcMotorSimple.Direction.FORWARD;
        public static DcMotorSimple.Direction rightRearDirection = DcMotorSimple.Direction.FORWARD;
    }

    public static class Intake {
        public static String intake = "intakeMotor";
        public static double intakeVelocity = Math.PI*10; // rad/s = 300 RPM
        // Flip this if the intake spins the wrong way.
        public static DcMotorSimple.Direction direction = DcMotorSimple.Direction.REVERSE;
    }

    public static class Outtake {
        public static String outtake = "outtakeMotor";
        public static String feeder = "feederMotor";
        public static double feederVelocity = Math.PI*12; //300 RPM
        public static double outtakeVelocity = 3;
        public static DcMotorEx.Direction outtakeDirection = DcMotorEx.Direction.FORWARD;
    }

    // Servo values are raw servo positions from 0 to 1.
    // goBILDA Dual Mode servo, programmed to POSITIONAL (standard) mode.
    public static class Turret {
        public static String servo = "turretServo";
        // Flip this if D-pad right turns the turret left.
        public static Servo.Direction direction = Servo.Direction.FORWARD;
        // Position at which the turret faces straight ahead.
        public static double centerPosition = 0.5;
        // Limits. Keep narrow until the wiring is checked.
        public static double minPosition = 0.2;
        public static double maxPosition = 0.8;
        // How far the position changes per second while the D-pad is held.
        public static double speed = 0.3;
    }

    // Servo that angles the 3D-printed piece pressing the pollen / nectar.
    // All positions are PLACEHOLDERS: find the real ones by moving the piece with the D-pad
    // and reading the Driver Station.
    public static class Pressure {
        public static String servo = "pressureServo";
        // Flip this if D-pad up moves the piece the wrong way.
        public static Servo.Direction direction = Servo.Direction.FORWARD;
        // The positions below are measured from the servo's middle: 0 = middle, and they can
        // run from -0.5 to 0.5. This is the raw servo position that counts as the middle.
        public static double centerPosition = -0.7;
        // Where the piece sits at Play, and the limits it may never go past.
        public static double startPosition = -0.4;
        public static double minPosition = -1;
        public static double maxPosition = -0.4;
        // Position change per D-pad press.
        public static double step = 0.025;
        // Presets for each game piece.
        public static double pollenPosition = -0.4;
        public static double nectarPosition = -0.6;
    }
}
