package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotHardware;

/**
 * Servo-angled 3D-printed piece that changes how hard the game piece (pollen or nectar) is
 * pressed. The angle is set by hand for now (see Teleop, gamepad2).
 *
 * Everything that wants to move the piece goes through {@link #setAngle(double)}, so a
 * sensor or an RPM-based rule can call it later without touching the servo code.
 *
 * The servo has no feedback, so the angle is the commanded one, not a measured one.
 */
public class OuttakePressure implements Subsystem {
    private final RobotHardware robot;
    private double angle = RobotConstants.Pressure.startAngle;
    private boolean commanded = false;

    public OuttakePressure() {
        robot = RobotHardware.getInstance();
    }

    /** Command an absolute angle in degrees, clamped to [minAngle, maxAngle]. */
    public void setAngle(double degrees) {
        angle = Range.clip(degrees, RobotConstants.Pressure.minAngle, RobotConstants.Pressure.maxAngle);
        robot.pressureServo.setPosition(Range.clip(angle / RobotConstants.Pressure.servoRange, 0, 1));
        commanded = true;
    }

    public void moveBy(double degrees) {
        setAngle(angle + degrees);
    }

    public void rest() {
        setAngle(RobotConstants.Pressure.startAngle);
    }

    public void pollen() {
        setAngle(RobotConstants.Pressure.pollenAngle);
    }

    public void nectar() {
        setAngle(RobotConstants.Pressure.nectarAngle);
    }

    public double getAngle() {
        return angle;
    }

    /** False until the first command, so nothing moves before Play. */
    public boolean hasBeenCommanded() {
        return commanded;
    }
}
