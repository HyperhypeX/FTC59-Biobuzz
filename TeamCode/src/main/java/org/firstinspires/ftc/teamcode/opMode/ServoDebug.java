package org.firstinspires.ftc.teamcode.opMode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.util.RobotConstants;

import java.util.List;

/**
 * Temporary servo diagnostic. Needs no controller: after Play it sweeps each servo on its own
 * and records how much current every hub's servo rail draws. Results go to the Driver Station
 * and to the robot log (tag SERVODEBUG).
 */
@TeleOp(name = "DEBUG Servo Test", group = "Debug")
public class ServoDebug extends LinearOpMode {
    private static final String TAG = "SERVODEBUG";
    private static final double PHASE_SECONDS = 6;
    private static final double SWAP_SECONDS = 1;

    private List<LynxModule> hubs;

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        Servo turret = hardwareMap.tryGet(Servo.class, RobotConstants.Turret.servo);
        Servo pressure = hardwareMap.tryGet(Servo.class, RobotConstants.Pressure.servo);

        describe(RobotConstants.Turret.servo, turret);
        describe(RobotConstants.Pressure.servo, pressure);
        telemetry.addLine("Press Play. Both servos will move a small amount.");
        telemetry.update();
        waitForStart();

        phase("BASELINE (no servo commanded)", null, 0, 0);
        // Small sweeps that stay inside the limits TeleOp already allows.
        phase("TURRET sweep", turret, 0.40, 0.60);
        phase("PRESSURE sweep", pressure, 0.10, 0.35);

        telemetry.addLine("Done. Press Stop.");
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }

    private void describe(String name, Servo servo) {
        String info;
        if (servo == null) {
            info = "NOT IN CONFIG";
        } else {
            info = servo.getController().getConnectionInfo() + " port " + servo.getPortNumber();
            if (servo instanceof ServoImplEx) {
                ServoImplEx ex = (ServoImplEx) servo;
                info += ", pulse " + ex.getPwmRange().usPulseLower + "-" + ex.getPwmRange().usPulseUpper;
            }
        }
        telemetry.addData(name, info);
        RobotLog.ii(TAG, "%s: %s", name, info);
    }

    private void phase(String label, Servo servo, double low, double high) {
        if (!opModeIsActive()) return;
        double[] max = new double[hubs.size()];
        double[] sum = new double[hubs.size()];
        int samples = 0;
        ElapsedTime time = new ElapsedTime();

        while (opModeIsActive() && time.seconds() < PHASE_SECONDS) {
            if (servo != null) {
                boolean atHigh = ((int) (time.seconds() / SWAP_SECONDS)) % 2 == 1;
                servo.setPosition(atHigh ? high : low);
            }
            telemetry.addData("Phase", label);
            if (servo != null) {
                telemetry.addData("Commanded position", "%.2f", servo.getPosition());
                if (servo instanceof ServoImplEx) {
                    telemetry.addData("PWM enabled", ((ServoImplEx) servo).isPwmEnabled());
                }
            }
            for (int i = 0; i < hubs.size(); i++) {
                double current = read(hubs.get(i), LynxGetADCCommand.Channel.SERVO_CURRENT);
                max[i] = Math.max(max[i], current);
                sum[i] += current;
                telemetry.addData(hubName(hubs.get(i)) + " servo current (mA)", "%.0f", current);
                telemetry.addData(hubName(hubs.get(i)) + " 5V rail (mV)", "%.0f",
                        read(hubs.get(i), LynxGetADCCommand.Channel.FIVE_VOLT_MONITOR));
            }
            samples++;
            telemetry.update();
            sleep(50);
        }

        for (int i = 0; i < hubs.size(); i++) {
            RobotLog.ii(TAG, "%s | %s servo current avg %.0f mA, max %.0f mA, 5V %.0f mV",
                    label, hubName(hubs.get(i)), sum[i] / Math.max(1, samples), max[i],
                    read(hubs.get(i), LynxGetADCCommand.Channel.FIVE_VOLT_MONITOR));
        }
    }

    private String hubName(LynxModule hub) {
        return "Hub " + hub.getModuleAddress();
    }

    private double read(LynxModule hub, LynxGetADCCommand.Channel channel) {
        try {
            return new LynxGetADCCommand(hub, channel, LynxGetADCCommand.Mode.ENGINEERING)
                    .sendReceive().getValue();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
            RobotLog.ww(TAG, "read %s failed: %s", channel, e.getMessage());
        }
        return -1;
    }
}
