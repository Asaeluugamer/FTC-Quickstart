package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Torreta que apunta sola a un ángulo de la cancha, respetando que el cable solo da una vuelta.
 *
 * IMPORTANTE: al construirla (INIT) la torreta debe estar mirando al frente del robot,
 * porque ahí se pone su encoder en 0.
 */
public class Turret {

    // ---------- Ajustes ----------
    public static String MOTOR_NAME = "turretMotor";
    /** Igual que en AbsoluteEncoderTest. */
    public static double TICKS_PER_DEGREE = 0.40;
    /** true si la torreta gira al revés (positivo debe ser antihorario visto desde arriba). */
    public static boolean REVERSED = false;
    /** Ángulo (grados, relativo al frente del robot) en que queda la torreta con el encoder en 0. */
    public static double ZERO_OFFSET_DEG = 0;

    /** Límites del cable: una sola vuelta, de MIN_DEG a MAX_DEG (0 = frente del robot). */
    public static double MIN_DEG = -90, MAX_DEG = 90;
    /** Cuánto se puede pasar el objetivo del límite antes de regresarse por el otro lado. */
    public static double UNWIND_MARGIN_DEG = 9;
    /** Se considera "apuntando" si el error es menor a esto. */
    public static double AIM_OK_DEG = 5;

    /** Copia aquí los valores que encontraste con AbsoluteEncoderTest. */
    public static double KP = 0.02;            // potencia por grado de error
    public static double KD = 0.0015;          // potencia por grado/segundo
    /** Compensa que el robot gire: la torreta gira al revés al mismo tiempo. */
    public static double KF_ROBOT_TURN = 0.0025; // potencia por grado/segundo del robot
    public static double MIN_POWER = 0.15;     // para vencer la fricción
    public static double MAX_POWER = 0.65;
    public static double TOLERANCE_DEG = 1.0;
    public static double MANUAL_POWER = 0.65;

    private final DcMotorEx motor;
    private double lastDeg;
    private double targetDeg = 0;
    private double error = 0;
    private double power = 0;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lastDeg = getDegrees();
    }

    /** Ángulo actual en grados (positivo = antihorario visto desde arriba). */
    public double getDegrees() {
        double deg = motor.getCurrentPosition() / TICKS_PER_DEGREE;
        return REVERSED ? -deg : deg;
    }

    public double getTargetDegrees() { return targetDeg; }
    public double getError() { return error; }
    public double getPower() { return power; }
    public boolean isAimed() { return Math.abs(error) < AIM_OK_DEG; }
    /** true mientras se regresa dando la vuelta por el límite del cable. */
    public boolean isUnwinding() { return Math.abs(targetDeg - getDegrees()) > 180; }

    /**
     * Apunta automáticamente.
     * @param fieldAngleRad    ángulo en la cancha hacia el objetivo (rad)
     * @param robotHeadingRad  ángulo del robot (rad)
     * @param robotOmegaRad    velocidad de giro del robot (rad/s)
     * @param trimDeg          corrección extra en grados (+ = a la izquierda)
     * @param dt               segundos desde el loop anterior
     */
    public void aim(double fieldAngleRad, double robotHeadingRad, double robotOmegaRad, double trimDeg, double dt) {
        double current = getDegrees();
        double velocity = (current - lastDeg) / Math.max(dt, 1e-3);
        lastDeg = current;

        double wantedRel = Math.toDegrees(normalize(fieldAngleRad - robotHeadingRad)) + trimDeg - ZERO_OFFSET_DEG;
        targetDeg = chooseTarget(wantedRel, current);
        error = targetDeg - current;

        double omegaDeg = Math.toDegrees(robotOmegaRad);
        double p = KP * error - KD * velocity - KF_ROBOT_TURN * omegaDeg;
        if (Math.abs(error) < TOLERANCE_DEG && Math.abs(omegaDeg) < 5) {
            p = 0;
        } else if (Math.abs(p) < MIN_POWER) {
            p = Math.signum(p) * MIN_POWER;
        }
        setPowerSafe(p, current);
    }

    /** Mueve la torreta a mano (-1 a 1, positivo = antihorario). */
    public void manual(double input) {
        lastDeg = getDegrees();
        error = 0;
        setPowerSafe(input * MANUAL_POWER, lastDeg);
    }

    public void stop() {
        motor.setPower(0);
        power = 0;
    }

    private void setPowerSafe(double p, double current) {
        // Nunca pasar los límites del cable
        if (current >= MAX_DEG && p > 0) p = 0;
        if (current <= MIN_DEG && p < 0) p = 0;
        p = Range.clip(p, -MAX_POWER, MAX_POWER);
        power = p;
        motor.setPower(REVERSED ? -p : p);
    }

    private static double normalize(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    /**
     * Escoge a qué ángulo mandar la torreta, respetando que el cable solo da una vuelta.
     * 1. La forma de llegar más cercana a la posición actual (a, a+360, a-360...).
     * 2. Si queda dentro de los límites, va ahí.
     * 3. Si se pasa del límite por poco (menos de UNWIND_MARGIN_DEG), se queda en el límite.
     * 4. Si se pasa más, se regresa por el otro lado (+/-360) y apunta de nuevo.
     */
    public static double chooseTarget(double angleDeg, double currentDeg) {
        double nearest = angleDeg + 360.0 * Math.round((currentDeg - angleDeg) / 360.0);
        if (nearest >= MIN_DEG && nearest <= MAX_DEG) return nearest;
        if (nearest > MAX_DEG && nearest <= MAX_DEG + UNWIND_MARGIN_DEG) return MAX_DEG;
        if (nearest < MIN_DEG && nearest >= MIN_DEG - UNWIND_MARGIN_DEG) return MIN_DEG;
        double other = nearest > MAX_DEG ? nearest - 360.0 : nearest + 360.0;
        return Range.clip(other, MIN_DEG, MAX_DEG);
    }
}
