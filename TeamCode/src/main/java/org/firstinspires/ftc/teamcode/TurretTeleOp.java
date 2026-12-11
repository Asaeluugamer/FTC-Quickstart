package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TeleOp field-centric + heading hold + torreta que siempre apunta a un punto de la cancha.
 *
 * El Pinpoint sabe dónde está el robot (x, y, ángulo). Con eso se calcula hacia dónde
 * queda el objetivo y se mueve la torreta para que lo apunte, aunque el robot se mueva o gire.
 *
 * Controles (gamepad1):
 *   Stick izquierdo   -> moverse (relativo a la cancha)
 *   Stick derecho X   -> girar el robot
 *   LB (mantener)     -> modo lento
 *   D-pad             -> girar el robot a 0 / 90 / 180 / 270 grados (relativo al piloto)
 *   Options (o Back)  -> reiniciar el "adelante" (el robot debe mirar como en START_POSE)
 *   Y                 -> activar / desactivar el auto-apuntado de la torreta
 *   LT (mantener)     -> intake mete piezas (motor "intake")
 *   B  (mantener)     -> intake al revés, para sacar piezas
 *   RB                -> prender / apagar el shooter (motor "shooter")
 *   RT (mantener)     -> lanzar: el MISMO motor "intake" empuja la pieza al shooter
 *                        (solo si el shooter ya llegó a su velocidad y la torreta ya apunta)
 *   X  (mantener)     -> intake al revés, para desatorar (igual que B)
 *   A                 -> mover la pieza de servo1 + servo2 entre BASE (0.130) y ABAJO (0.880)
 *
 * Controles (gamepad2, opcional):
 *   Bumpers L / R     -> ajuste fino de la puntería (corre el objetivo unos grados)
 *   Stick izq. X      -> mover la torreta a mano (solo con el auto-apuntado apagado)
 *
 * IMPORTANTE: al presionar INIT la torreta debe estar mirando hacia el frente del robot
 * (ahí se pone su encoder en 0) y el robot debe estar en START_POSE.
 */
@TeleOp(name = "Field Centric + Torreta", group = "Drive")
public class TurretTeleOp extends LinearOpMode {

    // ================= POSICIONES EN LA CANCHA (pulgadas, coordenadas de Pedro 0-144) =================
    /** Dónde empieza el robot (la misma que en AutoPath). */
    public static double START_X = 56, START_Y = 8, START_HEADING_DEG = 90;
    /** Punto al que debe apuntar la torreta. CÁMBIALO al centro de tu objetivo. */
    public static double TARGET_X = 12, TARGET_Y = 136;

    // ================= TORRETA =================
    public static String TURRET_MOTOR_NAME = "turretMotor";
    /** Igual que en AbsoluteEncoderTest. */
    public static double TICKS_PER_DEGREE = 0.40;
    /** Ponlo en true si la torreta gira al revés (positivo debe ser giro antihorario visto desde arriba). */
    public static boolean TURRET_REVERSED = false;
    /** Ángulo (grados, relativo al frente del robot) en que queda la torreta con el encoder en 0. */
    public static double TURRET_ZERO_OFFSET_DEG = 0;
    /**
     * Límites del cable: la torreta solo puede dar UNA vuelta, de TURRET_MIN_DEG a TURRET_MAX_DEG
     * (0 = mirando al frente del robot al darle INIT, positivo = antihorario visto desde arriba).
     * Igual que en AbsoluteEncoderTest: de 0 a 360.
     * Si el objetivo se pasa del límite, la torreta se regresa dando la vuelta completa
     * por el otro lado y vuelve a apuntar.
     */
    public static double TURRET_MIN_DEG = 0, TURRET_MAX_DEG = 360;
    /**
     * Cuántos grados se puede pasar el objetivo del límite antes de regresarse.
     * Mientras tanto la torreta se queda en el límite. Evita que se regrese y vuelva
     * una y otra vez cuando el objetivo está justo en la orilla.
     */
    public static double UNWIND_MARGIN_DEG = 15;
    /** RT solo lanza si la torreta está apuntando con menos de este error. */
    public static double AIM_OK_DEG = 5;

    public static double TURRET_KP = 0.02;        // potencia por grado de error
    public static double TURRET_KD = 0.0015;      // potencia por grado/segundo
    /** Compensa que el robot gire: la torreta gira al revés al mismo tiempo. */
    public static double TURRET_KF_ROBOT_TURN = 0.0025; // potencia por grado/segundo del robot
    public static double TURRET_MIN_POWER = 0.06; // para vencer la fricción
    public static double TURRET_MAX_POWER = 0.7;
    public static double TURRET_TOLERANCE_DEG = 1.0;
    public static double TRIM_STEP_DEG = 1.0;

    // ================= SHOOTER E INTAKE/INDEX (motores) =================
    public static String SHOOTER_MOTOR_NAME = "shooter";
    /** Un solo motor hace de intake y de index. Cambia el nombre si en el Driver Hub se llama diferente. */
    public static String INTAKE_MOTOR_NAME = "intake";
    /** Potencia al meter piezas con LT. Cambia el signo si gira al revés. */
    public static double INTAKE_POWER = 1.0;
    // ================= PIEZA CON 2 SERVOS (uno de cada lado, se mueven juntos) =================
    // Encuentra estas posiciones con el OpMode "Calibrar servos (servo1 + servo2)".
    public static String SERVO_LEFT_NAME = "servo1";
    public static String SERVO_RIGHT_NAME = "servo2";
    public static double SERVO_POS_A = 0.130;  // BASE: posición al iniciar
    public static double SERVO_POS_B = 0.880;  // ABAJO: posición al presionar A
    /** servo2 está montado en espejo, por eso gira al revés para mover la pieza igual. */
    public static boolean SERVO_RIGHT_REVERSED = true;

    /**
     * Velocidad del shooter, de 0 a 1 (ver ShooterController, al final de este archivo).
     * Se mantiene igual aunque la batería baje. Si gira al revés: ShooterController.REVERSED = true.
     */
    public static double SHOOTER_SPEED = 0.8;
    /** Potencia del mismo motor al lanzar con RT (puede ser distinta a INTAKE_POWER). */
    public static double LAUNCH_POWER = 1.0;

    // ================= DRIVE (igual que FieldCentricTeleOp) =================
    public static double HEADING_KP = 1.2;
    public static double HEADING_KD = 0.08;
    public static double MAX_CORRECTION = 0.6;
    public static double STICK_DEADBAND = 0.05;
    public static double SETTLE_OMEGA = Math.toRadians(30);
    public static double SLOW_MODE_SCALE = 0.35;

    private DcMotorEx turret;
    private ShooterController shooter;
    private Servo servoLeft;
    private Servo servoRight;
    private DcMotor intake;

    @Override
    public void runOpMode() {
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        turret = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter = new ShooterController(hardwareMap, SHOOTER_MOTOR_NAME);

        servoLeft = hardwareMap.get(Servo.class, SERVO_LEFT_NAME);
        servoRight = hardwareMap.get(Servo.class, SERVO_RIGHT_NAME);
        servoRight.setDirection(SERVO_RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        intake = hardwareMap.get(DcMotor.class, INTAKE_MOTOR_NAME);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);
        shooter.stop();

        double startHeading = Math.toRadians(START_HEADING_DEG);
        Pose startPose = new Pose(START_X, START_Y, startHeading);
        localizer.setPose(startPose);
        localizer.update();

        telemetry.addLine("Torreta mirando al frente y robot en START_POSE. Presiona START.");
        telemetry.update();

        waitForStart();

        localizer.setPose(startPose);
        localizer.update();

        // "Adelante" del piloto = hacia donde mira el robot al empezar
        double driverForwardHeading = startHeading;
        double targetHeading = startHeading;
        boolean holding = true;
        boolean waitingToSettle = false;

        boolean autoAim = true;
        boolean lastY = false, lastLB = false, lastRB = false, lastRB1 = false;
        boolean shooterOn = false;
        boolean wasLaunching = false;
        boolean servosAtB = false, lastAButton = false;
        setPiece(SERVO_POS_A);
        double trimDeg = 0;

        double lastTurretDeg = turretDegrees();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            localizer.update();
            Pose pose = localizer.pose();
            double heading = pose.heading();
            double omega = localizer.velocity().omega; // rad/s del robot

            // ---------- Botones ----------
            if (gamepad1.options || gamepad1.back) {
                localizer.setPose(new Pose(pose.x(), pose.y(), driverForwardHeading));
                localizer.update();
                pose = localizer.pose();
                heading = driverForwardHeading;
                targetHeading = heading;
                holding = true;
                waitingToSettle = false;
            }
            if (gamepad1.y && !lastY) autoAim = !autoAim;
            if (gamepad2.left_bumper && !lastLB) trimDeg += TRIM_STEP_DEG;
            if (gamepad2.right_bumper && !lastRB) trimDeg -= TRIM_STEP_DEG;
            lastY = gamepad1.y;
            lastLB = gamepad2.left_bumper;
            lastRB = gamepad2.right_bumper;
            if (gamepad1.right_bumper && !lastRB1) shooterOn = !shooterOn;
            lastRB1 = gamepad1.right_bumper;
            if (gamepad1.a && !lastAButton) {
                servosAtB = !servosAtB;
                setPiece(servosAtB ? SERVO_POS_B : SERVO_POS_A);
            }
            lastAButton = gamepad1.a;

            // ================= DRIVE FIELD-CENTRIC + HEADING HOLD =================
            boolean manualTurret = !autoAim;

            double driverForward = -gamepad1.left_stick_y;
            double driverLeft = -gamepad1.left_stick_x;
            double turnInput = -gamepad1.right_stick_x;

            double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
            driverForward *= scale;
            driverLeft *= scale;
            turnInput *= scale;

            if (gamepad1.dpad_up)    { targetHeading = driverForwardHeading;               holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_left)  { targetHeading = driverForwardHeading + Math.PI / 2; holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_down)  { targetHeading = driverForwardHeading + Math.PI;     holding = true; waitingToSettle = false; }
            if (gamepad1.dpad_right) { targetHeading = driverForwardHeading - Math.PI / 2; holding = true; waitingToSettle = false; }

            double turn;
            if (Math.abs(turnInput) > STICK_DEADBAND) {
                turn = turnInput;
                holding = false;
                waitingToSettle = true;
            } else if (waitingToSettle) {
                turn = 0;
                if (Math.abs(omega) < SETTLE_OMEGA) {
                    targetHeading = heading;
                    holding = true;
                    waitingToSettle = false;
                }
            } else if (holding) {
                double error = Angle.normalizeSigned(targetHeading - heading);
                turn = Range.clip(HEADING_KP * error - HEADING_KD * omega, -MAX_CORRECTION, MAX_CORRECTION);
                if (Math.abs(error) < Math.toRadians(0.5)) turn = 0;
            } else {
                turn = 0;
            }

            // Ángulo del robot relativo al "adelante" del piloto
            double relHeading = heading - driverForwardHeading;
            double cos = Math.cos(relHeading);
            double sin = Math.sin(relHeading);
            double robotForward = driverForward * cos + driverLeft * sin;
            double robotLeft = -driverForward * sin + driverLeft * cos;

            drivetrain.drive(new DrivePowers(robotForward, robotLeft, turn), true);

            // ================= TORRETA =================
            double turretDeg = turretDegrees();
            double turretVel = (turretDeg - lastTurretDeg) / dt; // grados/s
            lastTurretDeg = turretDeg;

            double dx = TARGET_X - pose.x();
            double dy = TARGET_Y - pose.y();
            double fieldAngleToTarget = Math.atan2(dy, dx);
            double distance = Math.hypot(dx, dy);

            // Ángulo que debe tener la torreta respecto al frente del robot
            double wantedRel = Math.toDegrees(Angle.normalizeSigned(fieldAngleToTarget - heading))
                    + trimDeg - TURRET_ZERO_OFFSET_DEG;
            double turretTarget = chooseTurretTarget(wantedRel, turretDeg);
            boolean unwinding = Math.abs(turretTarget - turretDeg) > 180;

            double turretPower;
            double turretError = turretTarget - turretDeg;
            if (autoAim) {
                double omegaDeg = Math.toDegrees(omega);
                turretPower = TURRET_KP * turretError
                        - TURRET_KD * turretVel
                        - TURRET_KF_ROBOT_TURN * omegaDeg; // si el robot gira a la izquierda, la torreta gira a la derecha
                if (Math.abs(turretError) < TURRET_TOLERANCE_DEG && Math.abs(omegaDeg) < 5) {
                    turretPower = 0;
                } else if (Math.abs(turretPower) < TURRET_MIN_POWER) {
                    turretPower = Math.signum(turretPower) * TURRET_MIN_POWER;
                }
            } else if (manualTurret) {
                turretPower = -gamepad2.left_stick_x * 0.4;
            } else {
                turretPower = 0;
            }

            // Nunca pasar los límites
            if (turretDeg >= TURRET_MAX_DEG && turretPower > 0) turretPower = 0;
            if (turretDeg <= TURRET_MIN_DEG && turretPower < 0) turretPower = 0;

            turretPower = Range.clip(turretPower, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            turret.setPower(TURRET_REVERSED ? -turretPower : turretPower);

            // ================= SHOOTER E INTAKE/INDEX =================
            shooter.setTarget(shooterOn ? SHOOTER_SPEED : 0);
            shooter.update(dt);
            boolean aimed = !autoAim || Math.abs(turretError) < AIM_OK_DEG;
            // Un solo motor para intake e index. Prioridad: al revés > lanzar > meter piezas
            boolean launching = gamepad1.right_trigger > 0.5 && shooter.isReady() && aimed;
            if (launching && !wasLaunching) shooter.onShot(); // el modelo sabe que perdió velocidad
            wasLaunching = launching;

            if (gamepad1.b || gamepad1.x) {
                intake.setPower(-INTAKE_POWER);
            } else if (launching) {
                intake.setPower(LAUNCH_POWER);
            } else if (gamepad1.left_trigger > 0.5) {
                intake.setPower(INTAKE_POWER);
            } else {
                intake.setPower(0);
            }

            // ================= TELEMETRÍA =================
            telemetry.addData("Robot X / Y (in)", "%.1f / %.1f", pose.x(), pose.y());
            telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("Distancia al objetivo (in)", "%.1f", distance);
            telemetry.addData("Auto-apuntado", autoAim ? "ON" : "OFF");
            telemetry.addData("Torreta actual (deg)", "%.1f", turretDeg);
            telemetry.addData("Torreta objetivo (deg)", "%.1f", turretTarget);
            telemetry.addData("Error torreta (deg)", "%.1f", turretError);
            telemetry.addData("Torreta", unwinding ? "REGRESANDO (dando la vuelta)" : (aimed ? "APUNTANDO" : "moviéndose"));
            telemetry.addData("Ajuste fino (deg)", "%.1f", trimDeg);
            telemetry.addData("Shooter", !shooterOn ? "OFF" : (shooter.isReady() ? "LISTO" : "acelerando..."));
            telemetry.addData("Shooter vel. estimada / objetivo", "%.2f / %.2f", shooter.getEstimatedSpeed(), shooter.getTarget());
            telemetry.addData("Shooter potencia / batería", "%.2f / %.1f V", shooter.getPower(), shooter.getVoltage());
            telemetry.addData("Pieza servos", servosAtB ? "ABAJO (0.880)" : "BASE (0.130)");
            telemetry.update();
        }

        drivetrain.stop();
        turret.setPower(0);
        shooter.stop();
        intake.setPower(0);
    }

    /** Mueve los dos servos juntos a la misma posición (el de la derecha ya está en espejo). */
    private void setPiece(double position) {
        servoLeft.setPosition(position);
        servoRight.setPosition(position);
    }

    /** Ángulo actual de la torreta en grados (positivo = antihorario visto desde arriba). */
    private double turretDegrees() {
        double deg = turret.getCurrentPosition() / TICKS_PER_DEGREE;
        return TURRET_REVERSED ? -deg : deg;
    }

    /**
     * Escoge a qué ángulo mandar la torreta, respetando que el cable solo da una vuelta.
     *
     * 1. Busca la forma de llegar al objetivo más cercana a donde está la torreta ahora
     *    (el mismo ángulo puede ser a, a+360 o a-360).
     * 2. Si queda dentro de los límites, va ahí.
     * 3. Si se pasa del límite por poco (menos de UNWIND_MARGIN_DEG), se queda en el límite.
     * 4. Si se pasa más, se regresa dando la vuelta por el otro lado (+/-360) y apunta de nuevo.
     */
    static double chooseTurretTarget(double angleDeg, double currentDeg) {
        // Paso 1: la forma más cercana a la posición actual
        double nearest = angleDeg + 360.0 * Math.round((currentDeg - angleDeg) / 360.0);

        // Paso 2: dentro de los límites
        if (nearest >= TURRET_MIN_DEG && nearest <= TURRET_MAX_DEG) return nearest;

        // Paso 3: se pasó poquito, se queda en el límite
        if (nearest > TURRET_MAX_DEG && nearest <= TURRET_MAX_DEG + UNWIND_MARGIN_DEG) return TURRET_MAX_DEG;
        if (nearest < TURRET_MIN_DEG && nearest >= TURRET_MIN_DEG - UNWIND_MARGIN_DEG) return TURRET_MIN_DEG;

        // Paso 4: se pasó mucho, se regresa por el otro lado
        double other = nearest > TURRET_MAX_DEG ? nearest - 360.0 : nearest + 360.0;
        return Range.clip(other, TURRET_MIN_DEG, TURRET_MAX_DEG);
    }

    // =====================================================================
    // SHOOTER SIN ENCODER (antes estaba en ShooterController.java)
    // =====================================================================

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
    public static class ShooterController {

        // ---------- Ajustes ----------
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

        public ShooterController(HardwareMap hardwareMap, String motorName) {
            motor = hardwareMap.get(DcMotor.class, motorName);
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
}
