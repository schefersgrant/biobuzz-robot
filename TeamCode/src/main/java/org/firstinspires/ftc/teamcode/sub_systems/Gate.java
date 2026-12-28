package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Gate servo: blocks pieces from entering the launcher until we want to shoot.
 *
 * Positions are not known yet: find them with the "Launcher Test" OpMode and write them below.
 * Until a position is filled in, commands to it are ignored.
 */
public class Gate {
    public static final String HARDWARE_NAME = "cs0"; // TODO: Control Hub servo port 0? confirm

    public static double CLOSED = 0.15;
    public static double OPEN = 0.34;

    /** When shooting: time for the gate to open before the balls are fed. */
    public static double OPEN_TIME_S = 0.15;

    public enum State { UNKNOWN, CLOSED, OPEN }

    public final Servo servo;
    private State state = State.UNKNOWN;

    public Gate(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, HARDWARE_NAME);
        // No setPosition() here: the servo stays unpowered until the first command.
    }

    public static boolean positionsSet() {
        return !Double.isNaN(CLOSED) && !Double.isNaN(OPEN);
    }

    public void close() {
        if (go(CLOSED)) state = State.CLOSED;
    }

    public void open() {
        if (go(OPEN)) state = State.OPEN;
    }

    public void toggle() {
        if (state == State.OPEN) close(); else open();
    }

    /** Raw position, for finding positions. */
    public void setPosition(double position) {
        servo.setPosition(position);
        state = State.UNKNOWN;
    }

    public State state() {
        return state;
    }

    private boolean go(double position) {
        if (Double.isNaN(position)) return false;
        servo.setPosition(position);
        return true;
    }
}
