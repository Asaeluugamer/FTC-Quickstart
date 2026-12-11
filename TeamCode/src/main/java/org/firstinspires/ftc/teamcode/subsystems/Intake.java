package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Intake + index: un solo motor mete las piezas y también las empuja al shooter.
 */
public class Intake {

    // ---------- Ajustes ----------
    public static String MOTOR_NAME = "intake";
    /** Potencia al meter piezas. Cambia el signo si gira al revés. */
    public static double INTAKE_POWER = 1.0;
    /** Potencia al lanzar (empujar al shooter). */
    public static double LAUNCH_POWER = 1.0;

    private final DcMotor motor;
    private String state = "PARADO";

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // potencia directa, sin límite por encoder
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    /** Meter piezas. */
    public void collect() { set(INTAKE_POWER, "METIENDO"); }

    /** Empujar la pieza al shooter. */
    public void launch() { set(LAUNCH_POWER, "LANZANDO"); }

    /** Al revés, para sacar o desatorar. */
    public void reverse() { set(-INTAKE_POWER, "AL REVÉS"); }

    public void stop() { set(0, "PARADO"); }

    public String getState() { return state; }

    private void set(double power, String newState) {
        motor.setPower(power);
        state = newState;
    }
}
