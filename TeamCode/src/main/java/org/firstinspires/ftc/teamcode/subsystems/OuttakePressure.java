package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

/**
 * Servo-angled 3D-printed piece that changes how hard the game piece (pollen or nectar) is
 * pressed. The position is set by hand for now (see Teleop, gamepad2).
 *
 * Everything that wants to move the piece goes through {@link #setPosition(double)}, so a
 * sensor or an RPM-based rule can call it later without touching the servo code.
 *
 * The servo has no feedback, so the position is the commanded one, not a measured one.
 */
public class OuttakePressure implements Subsystem {
    private final RobotHardware robot;
    private double position = RobotConstants.Pressure.startPosition;
    private boolean commanded = false;

    public OuttakePressure() {
        robot = RobotHardware.getInstance();
    }

    /** Command a position relative to the middle, clamped to [minPosition, maxPosition]. */
    public void setPosition(double target) {
        position = Range.clip(target, RobotConstants.Pressure.minPosition,
                RobotConstants.Pressure.maxPosition);
        robot.pressureServo.setPosition(
                Range.clip(RobotConstants.Pressure.centerPosition + position, 0, 1));
        commanded = true;
    }

    public void moveBy(double delta) {
        setPosition(position + delta);
    }

    public void rest() {
        setPosition(RobotConstants.Pressure.startPosition);
    }

    public void pollen() {
        setPosition(RobotConstants.Pressure.pollenPosition);
    }

    public void nectar() {
        setPosition(RobotConstants.Pressure.nectarPosition);
    }

    public double getPosition() {
        return position;
    }

    /** False until the first command, so nothing moves before Play. */
    public boolean hasBeenCommanded() {
        return commanded;
    }
}
