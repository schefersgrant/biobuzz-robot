package org.firstinspires.ftc.teamcode.sub_systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The servo that actuates to collect pollen from the flowers.
 *
 * Positions are not known yet. Find them with the "Flower Servo Position Finder" OpMode and
 * write them below. Until a position is filled in, commands to it are ignored, so the servo
 * never gets driven to a made-up position.
 */
public class FlowerServo {
    public static final String HARDWARE_NAME = "es0"; // Expansion Hub servo port 0

    public static double STOWED = 0.21;
    public static double COLLECT = 0.965;

    public enum State { UNKNOWN, STOWED, COLLECT }

    private final Servo servo;
    private State state = State.UNKNOWN;

    public FlowerServo(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, HARDWARE_NAME);
        // Deliberately no setPosition() here: the servo stays unpowered until the first command.
    }

    public static boolean positionsSet() {
        return !Double.isNaN(STOWED) && !Double.isNaN(COLLECT);
    }

    public void stow() {
        if (go(STOWED)) state = State.STOWED;
    }

    public void collect() {
        if (go(COLLECT)) state = State.COLLECT;
    }

    public void toggle() {
        if (state == State.COLLECT) stow(); else collect();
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
