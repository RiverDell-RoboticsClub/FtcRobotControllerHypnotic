package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Writes volts and amps to a CSV file 5 times a second, to find what is pulling the battery down.
 * Each run makes a new file: /sdcard/FIRST/data/current_(OpMode)_(date).csv
 *
 * Make one at the end of init(), call update() at the end of loop(), and close() in stop().
 * It finds every motor and hub in the configuration by itself.
 */
public class CurrentLogger {
    /** Not every loop: each current reading is its own message to the hub and slows the loop. */
    private static final double PERIOD_S = 0.2;
    private static final double SHOOTER_TICKS_PER_REV = 28;
    /** More power than this with less current than that: the motor is probably unplugged. */
    private static final double DRIVEN_POWER = 0.5;
    private static final double NO_CURRENT_AMPS = 0.05;

    private final List<LynxModule> hubs;
    private final List<DcMotorEx> motors;
    private final String[] motorNames;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastRowS = -PERIOD_S;
    private BufferedWriter file;

    public CurrentLogger (HardwareMap hardwareMap, String opModeName) {
        hubs = hardwareMap.getAll(LynxModule.class);
        motors = hardwareMap.getAll(DcMotorEx.class);
        motorNames = new String[motors.size()];

        StringBuilder header = new StringBuilder("seconds");
        for (LynxModule hub : hubs) {
            String name = nameOf(hardwareMap, hub);
            header.append(',').append(name).append(" volts,").append(name).append(" amps");
        }
        for (int m = 0; m < motorNames.length; m++) {
            motorNames[m] = nameOf(hardwareMap, motors.get(m));
            header.append(',').append(motorNames[m]).append(" power,").append(motorNames[m]).append(" amps");
            if (isShooter(m)) {
                header.append(',').append(motorNames[m]).append(" rpm");
            }
        }
        header.append(",check");

        try {
            File folder = new File("/sdcard/FIRST/data");
            folder.mkdirs();
            String date = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
            file = new BufferedWriter(new FileWriter(new File(folder, "current_" + opModeName + "_" + date + ".csv")));
            write(header.toString());
        } catch (IOException e) {
            giveUp(e);
        }
    }

    /** Call once every loop. It does nothing until it is time for the next row. */
    public void update () {
        double now = clock.seconds();
        if (file == null || now - lastRowS < PERIOD_S) {
            return;
        }
        lastRowS = now;

        StringBuilder row = new StringBuilder(number(now));
        for (LynxModule hub : hubs) {
            row.append(',').append(number(hub.getInputVoltage(VoltageUnit.VOLTS)));
            row.append(',').append(number(hub.getCurrent(CurrentUnit.AMPS)));
        }
        StringBuilder check = new StringBuilder();
        for (int m = 0; m < motorNames.length; m++) {
            DcMotorEx motor = motors.get(m);
            double power = motor.getPower();
            double amps = motor.getCurrent(CurrentUnit.AMPS);
            row.append(',').append(number(power)).append(',').append(number(amps));
            if (isShooter(m)) {
                row.append(',').append(number(motor.getVelocity() / SHOOTER_TICKS_PER_REV * 60));
            }
            if (Math.abs(power) > DRIVEN_POWER && amps < NO_CURRENT_AMPS) {
                check.append(motorNames[m]).append(" unplugged? ");
            }
        }
        write(row.append(',').append(check.toString().trim()).toString());
    }

    /** Call in stop(). */
    public void close () {
        if (file == null) {
            return;
        }
        try {
            file.close();
        } catch (IOException e) {
            RobotLog.ee("CurrentLogger", e, "could not close the file");
        }
        file = null;
    }

    private void write (String line) {
        try {
            file.write(line);
            file.newLine();
            //saved row by row, so a crash does not lose the run
            file.flush();
        } catch (IOException e) {
            giveUp(e);
        }
    }

    /** A full or missing disk must never stop the robot, so logging just ends. */
    private void giveUp (IOException e) {
        RobotLog.ee("CurrentLogger", e, "logging is off for this run");
        close();
    }

    private boolean isShooter (int m) {
        return motorNames[m].toLowerCase(Locale.US).contains("shooter");
    }

    private static String nameOf (HardwareMap hardwareMap, com.qualcomm.robotcore.hardware.HardwareDevice device) {
        return hardwareMap.getNamesOf(device).iterator().next();
    }

    private static String number (double value) {
        return String.format(Locale.US, "%.2f", value);
    }
}
