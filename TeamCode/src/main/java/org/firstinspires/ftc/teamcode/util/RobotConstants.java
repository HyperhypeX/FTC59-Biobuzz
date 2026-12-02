package org.firstinspires.ftc.teamcode.util;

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
        public static double feederVelocity = Math.PI*10; //300 RPM
        public static double outtakeVelocity = 250;
        public static DcMotorSimple.Direction outtakeDirection = DcMotorSimple.Direction.REVERSE;
    }

    // goBILDA Dual Mode servo, programmed to POSITIONAL (standard) mode.
    public static class Turret {
        public static String servo = "turretServo";
        // Flip this if D-pad right turns the turret left.
        public static Servo.Direction direction = Servo.Direction.FORWARD;
        // Servo position (0..1) at which the turret faces straight ahead.
        public static double centerPosition = 0.5;
        // Full travel of the servo in degrees over the 500-2500us pulse range.
        public static double servoRange = 300;
        // Servo degrees per turret degree. 1 = direct drive; 2 = a 2:1 reduction.
        public static double gearRatio = 1.0;
        // Soft limit each side of center, in turret degrees. Keep small until wiring is checked.
        public static double maxAngle = 90;
        // How fast the D-pad swivels the turret, turret degrees per second.
        public static double speed = 90;
    }

    // Servo that angles the 3D-printed piece pressing the pollen / nectar.
    // Angles are degrees measured from servo position 0. All angle values are PLACEHOLDERS:
    // find the real ones by moving the piece with the D-pad and reading the Driver Station.
    public static class Pressure {
        public static String servo = "pressureServo";
        // Flip this if D-pad up moves the piece the wrong way.
        public static Servo.Direction direction = Servo.Direction.FORWARD;
        // Full travel of the servo in degrees (180 for a standard servo, 300 for a goBILDA
        // Dual Mode servo in positional mode).
        public static double servoRange = 180;
        // Where the piece sits at Play, and the limits it may never go past.
        public static double startAngle = 0;
        public static double minAngle = 0;
        public static double maxAngle = 90;
        // Degrees moved per D-pad press.
        public static double step = 5;
        // Preset angles for each game piece.
        public static double pollenAngle = 30;
        public static double nectarAngle = 60;
    }
}
