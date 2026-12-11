package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Control del shooter SIN encoder: solo con la potencia.
 *
 * Sin sensor no se puede MEDIR la velocidad real, así que un PID normal no es posible
 * (la P, la I y la D necesitan saber la velocidad). Lo que sí se puede hacer:
 *
 *  F  (feedforward)  -> la potencia que, en teoría, da la velocidad que quieres.
 *                       Se compensa con el voltaje de la batería: con la batería baja
 *                       manda más potencia para que el shooter gire igual de rápido.
 *
 *  P y D sobre un MODELO -> el código "imagina" la velocidad del shooter con un modelo
 *                       simple (tarda TAU segundos en llegar a la velocidad). Si el modelo
 *                       dice que va lento (al arrancar o después de un tiro), da un empujón
 *                       extra de potencia para recuperarse más rápido.
 *
 *  I                 -> no se usa: sin medir la velocidad, el error acumulado no tiene sentido.
 *
 * Todas las velocidades van de 0 a 1 (1 = la velocidad que da potencia 1.0 con la batería a NOMINAL_VOLTAGE).
 */
public class Shooter {

    // ---------- Ajustes ----------
    /** Nombre del motor en el Driver Hub. */
    public static String MOTOR_NAME = "shooter";
    /** Velocidad normal (0 a 1) si el mapa no tiene valor para esa posición. Se mantiene aunque baje la batería. */
    public static double DEFAULT_SPEED = 0.8;
    /** Voltaje de referencia. Con la batería en este voltaje, kV se mide directo. */
    public static double NOMINAL_VOLTAGE = 12.5;
    /** Potencia mínima para que el shooter empiece a girar (vence la fricción). */
    public static double kS = 0.03;
    /** Potencia por unidad de velocidad. Con kS = 0 y kV = 1, velocidad 0.8 = potencia 0.8 a 12.5 V. */
    public static double kV = 1.0;
    /** Empujón extra cuando el modelo dice que el shooter va lento. */
    public static double kP = 2.0;
    /** Amortigua el empujón para que no se pase. */
    public static double kD = 0.05;
    /** Segundos que tarda el shooter en llegar a ~63 % de su velocidad. Mídelo con un cronómetro. */
    public static double TAU = 0.6;
    /** Cuánta velocidad (0 a 1) pierde el shooter con cada tiro. */
    public static double SHOT_DROP = 0.10;
    /** Qué tan cerca de la velocidad objetivo debe estar para decir "LISTO". */
    public static double READY_TOLERANCE = 0.03;
    /** Ponlo en true si el shooter gira al revés. */
    public static boolean REVERSED = false;
    /** Suavizado del voltaje (0 a 1). Más bajo = más suave. */
    public static double VOLTAGE_FILTER = 0.05;

    private final DcMotor motor;
    private final VoltageSensor voltageSensor;

    private double target = 0;          // velocidad deseada (0 a 1)
    private double estimatedSpeed = 0;  // velocidad que imagina el modelo (0 a 1)
    private double lastModelError = 0;
    private double voltage;
    private double lastPower = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // frena solo, sin golpe
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();
    }

    /** Velocidad deseada, de 0 a 1. 0 = apagado. */
    public void setTarget(double speed) {
        target = Math.max(0, Math.min(1, speed));
    }

    public double getTarget() { return target; }

    /** Avísale cada vez que lanzas una pieza, para que el modelo sepa que perdió velocidad. */
    public void onShot() {
        estimatedSpeed = Math.max(0, estimatedSpeed - SHOT_DROP);
    }

    /** true cuando el modelo cree que ya llegó a la velocidad. */
    public boolean isReady() {
        return target > 0 && estimatedSpeed >= target - READY_TOLERANCE;
    }

    public double getEstimatedSpeed() { return estimatedSpeed; }
    public double getVoltage() { return voltage; }
    public double getPower() { return lastPower; }

    /** Llámalo una vez por loop. dt = segundos desde el loop anterior. */
    public void update(double dt) {
        // Voltaje suavizado (cuando el robot acelera, el voltaje baja de golpe por un momento)
        double v = voltageSensor.getVoltage();
        if (v > 1) voltage += VOLTAGE_FILTER * (v - voltage);

        double power;
        if (target <= 0) {
            power = 0;
            lastModelError = 0;
        } else {
            // F: potencia para la velocidad deseada
            double ff = kS + kV * target;

            // P y D sobre el modelo
            double modelError = target - estimatedSpeed;
            double dError = (modelError - lastModelError) / Math.max(dt, 1e-3);
            lastModelError = modelError;

            power = ff + kP * modelError + kD * dError;

            // Compensación de voltaje
            power *= NOMINAL_VOLTAGE / voltage;
        }
        power = Math.max(0, Math.min(1, power));

        // Actualiza el modelo con la potencia que de verdad se mandó
        double effective = power * voltage / NOMINAL_VOLTAGE;          // potencia "a 12.5 V"
        double steadySpeed = Math.max(0, (effective - kS) / kV);       // a qué velocidad llegaría
        if (power == 0) steadySpeed = 0;
        estimatedSpeed += (steadySpeed - estimatedSpeed) * Math.min(1, dt / TAU);

        motor.setPower(power);
        lastPower = power;
    }

    public void stop() {
        target = 0;
        motor.setPower(0);
        lastPower = 0;
    }
}
