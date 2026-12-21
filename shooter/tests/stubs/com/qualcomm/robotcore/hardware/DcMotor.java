package com.qualcomm.robotcore.hardware;

/** Minimal standalone test stub for FTC SDK DcMotor (no external jars required). */
public interface DcMotor extends DcMotorSimple {
    enum RunMode {
        RUN_WITHOUT_ENCODER,
        RUN_USING_ENCODER,
        RUN_TO_POSITION,
        STOP_AND_RESET_ENCODER
    }

    enum ZeroPowerBehavior {
        UNKNOWN,
        BRAKE,
        FLOAT
    }

    void setMode(RunMode mode);
    RunMode getMode();
    void setZeroPowerBehavior(ZeroPowerBehavior zeroPowerBehavior);
    ZeroPowerBehavior getZeroPowerBehavior();
    int getCurrentPosition();
}
