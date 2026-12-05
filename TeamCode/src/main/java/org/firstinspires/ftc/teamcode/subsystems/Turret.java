package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

/**
 * Swivel turret on a goBILDA Dual Mode servo in POSITIONAL (standard) mode.
 * Positions are raw servo positions (0..1).
 * The servo has no feedback, so the position is the commanded one, not a measured one.
 */
public class Turret implements Subsystem {
    private final RobotHardware robot;
    private double position = RobotConstants.Turret.centerPosition;

    public Turret() {
        robot = RobotHardware.getInstance();
    }

    /** Move by this much, stopping at the limits. */
    public void moveBy(double delta) {
        setPosition(position + delta);
    }

    public void center() {
        setPosition(RobotConstants.Turret.centerPosition);
    }

    public void setPosition(double target) {
        position = Range.clip(target, RobotConstants.Turret.minPosition,
                RobotConstants.Turret.maxPosition);
        robot.turretServo.setPosition(position);
    }

    public double getPosition() {
        return position;
    }
}
