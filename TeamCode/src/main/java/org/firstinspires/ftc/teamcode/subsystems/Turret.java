package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

/**
 * Swivel turret on a goBILDA Dual Mode servo in POSITIONAL (standard) mode.
 * Angles are turret degrees: 0 = centered, positive = turned right.
 * The servo has no feedback, so the angle is the commanded one, not a measured one.
 */
public class Turret implements Subsystem {
    private final RobotHardware robot;
    private double angle = 0;

    public Turret() {
        robot = RobotHardware.getInstance();
    }

    /** Turn by this many degrees, stopping at the soft limits. */
    public void moveBy(double degrees) {
        setAngle(angle + degrees);
    }

    public void center() {
        setAngle(0);
    }

    /** Command an absolute turret angle, clamped to +/- maxAngle. */
    public void setAngle(double degrees) {
        double max = RobotConstants.Turret.maxAngle;
        angle = Range.clip(degrees, -max, max);

        double servoDegrees = angle * RobotConstants.Turret.gearRatio;
        double position = RobotConstants.Turret.centerPosition
                + servoDegrees / RobotConstants.Turret.servoRange;
        robot.turretServo.setPosition(Range.clip(position, 0, 1));
    }

    public double getAngle() {
        return angle;
    }
}
