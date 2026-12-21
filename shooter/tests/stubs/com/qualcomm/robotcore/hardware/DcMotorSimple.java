package com.qualcomm.robotcore.hardware;

/** Minimal standalone test stub for FTC SDK DcMotorSimple (no external jars required). */
public interface DcMotorSimple {
    enum Direction { FORWARD, REVERSE }

    void setDirection(Direction direction);
    Direction getDirection();
    void setPower(double power);
    double getPower();
}
