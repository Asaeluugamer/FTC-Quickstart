package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * La pieza que mueven servo1 y servo2 juntos, uno de cada lado (servo2 montado en espejo).
 * Posiciones encontradas con el OpMode "Calibrar servos (servo1 + servo2)".
 */
public class ServoPair {

    // ---------- Ajustes ----------
    public static String LEFT_NAME = "servo1";
    public static String RIGHT_NAME = "servo2";
    /** servo2 está en espejo, por eso gira al revés para mover la pieza igual. */
    public static boolean RIGHT_REVERSED = true;
    public static double POS_BASE = 0.130;   // posición al iniciar
    public static double POS_ABAJO = 0.880;  // posición abajo

    private final Servo left;
    private final Servo right;
    private boolean down = false;

    public ServoPair(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, LEFT_NAME);
        right = hardwareMap.get(Servo.class, RIGHT_NAME);
        right.setDirection(RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public void base() { setPosition(POS_BASE); down = false; }
    public void abajo() { setPosition(POS_ABAJO); down = true; }

    /** Cambia entre BASE y ABAJO. */
    public void toggle() {
        if (down) base(); else abajo();
    }

    public boolean isDown() { return down; }

    private void setPosition(double position) {
        left.setPosition(position);
        right.setPosition(position);
    }
}
