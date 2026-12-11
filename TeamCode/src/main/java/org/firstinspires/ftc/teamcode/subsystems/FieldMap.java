package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

/**
 * Todo lo de la cancha BIOBUZZ: alianza, posición de inicio, canastas del HIVE,
 * cuadrantes, zonas de tiro y valores por esquina (velocidad del shooter y trim).
 *
 * Coordenadas de Pedro en pulgadas: x = 0 orilla izquierda del mapa, y = 0 orilla de abajo.
 * Cuadrantes: columnas A-F (izquierda a derecha), filas 1-6 (abajo hacia arriba), 24 in cada uno.
 */
public class FieldMap {

    public enum Alliance { AZUL, ROJA }

    // ================= POSICIONES EN LA CANCHA (pulgadas, coordenadas de Pedro 0-144) =================
    // x = 0 en la orilla izquierda del mapa, y = 0 en la orilla de abajo.
    /** Dónde empieza el robot AZUL. VERIFÍCALO en la cancha. */
    public static double BLUE_START_X = 56, BLUE_START_Y = 8, BLUE_START_HEADING_DEG = 90;
    /** Dónde empieza el robot ROJO (la cancha es simétrica girada 180°). VERIFÍCALO. */
    public static double RED_START_X = 88, RED_START_Y = 136, RED_START_HEADING_DEG = 270;

    /*
     * El HIVE de cada alianza tiene 2 CELLS (canastas), una en cada extremo.
     * Si el robot está del lado IZQUIERDO de la cancha (x < 72) apunta a la canasta izquierda;
     * si está del lado DERECHO (x > 72) apunta a la canasta derecha.
     * Valores calculados con el manual BIOBUZZ (sección 9.6), con el mapa orientado como tu imagen
     * (hive azul arriba, rojo abajo):
     *  - El hive está en el centro de la cancha (72, 72).
     *  - Hive azul y rojo separados 25.5 in centro a centro -> y = 72 +/- 12.75.
     *  - Cada CELL está a 15.44 in del pivote, inclinada 30° -> x = 72 +/- 13.4.
     */
    public static double BLUE_LEFT_TARGET_X = 58.6,  BLUE_LEFT_TARGET_Y = 84.75;
    public static double BLUE_RIGHT_TARGET_X = 85.4, BLUE_RIGHT_TARGET_Y = 84.75;
    public static double RED_LEFT_TARGET_X = 58.6,   RED_LEFT_TARGET_Y = 59.25;
    public static double RED_RIGHT_TARGET_X = 85.4,  RED_RIGHT_TARGET_Y = 59.25;

    /** Línea que divide izquierda y derecha (centro de la cancha). */
    public static double FIELD_CENTER_X = 72.0;
    /**
     * Cuántas pulgadas hay que pasar la línea del centro para cambiar de canasta.
     * Evita que la torreta brinque de un lado a otro si el robot está justo en medio.
     */
    public static double SIDE_SWITCH_MARGIN = 6.0;

    // ================= CUADRANTES =================
    /** Tamaño de cada cuadrante (un tile = 24 in). */
    public static double QUADRANT_SIZE = 24.0;

    /**
     * ZONAS DE TIRO: solo se puede lanzar desde las orillas laterales.
     * Cuántas columnas desde cada orilla cuentan como zona de tiro (2 = A-B a la izquierda y E-F a la derecha).
     * Las columnas de en medio (C-D) no pueden lanzar.
     */
    public static int SHOOT_ZONE_COLUMNS = 2;

    /*
     * VALORES POR ESQUINA. Cada número es el valor en una ESQUINA de los cuadros (donde se juntan los tiles).
     * La cancha tiene 7 x 7 esquinas: x = 0, 24, 48, 72, 96, 120, 144 y y = 0, 24, ... 144 (pulgadas).
     * Se escriben como se ve el mapa: la PRIMERA fila es y = 144 (arriba) y la ÚLTIMA es y = 0 (abajo).
     *
     * Dentro de cada cuadro, el valor se calcula mezclando sus 4 esquinas según qué tan cerca
     * está el robot de cada una (interpolación bilineal). Así cambia suave, sin brincos.
     *
     * SPEED: velocidad del shooter (0 a 1) en esa esquina.
     *        Si alguna de las 4 esquinas del cuadro está en 0, se usa SHOOTER_SPEED.
     * TRIM:  grados que se corre la puntería en esa esquina (+ = a la izquierda).
     */
    public static double[][] BLUE_SPEED = {
            // x = 0   24   48   72   96  120  144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 120
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 96
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 72
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 48
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 24
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 0
    };
    public static double[][] BLUE_TRIM = {
            // x = 0   24   48   72   96  120  144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 120
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 96
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 72
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 48
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 24
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 0
    };
    public static double[][] RED_SPEED = {
            // x = 0   24   48   72   96  120  144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 120
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 96
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 72
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 48
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 24
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 0
    };
    public static double[][] RED_TRIM = {
            // x = 0   24   48   72   96  120  144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 144
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 120
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 96
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 72
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 48
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 24
            {   0,   0,   0,   0,   0,   0,   0 }, // y = 0
    };

    // ================= ESTADO =================
    private final Alliance alliance;
    private boolean aimLeftSide;
    private double targetX, targetY;
    private int col, row;

    public FieldMap(Alliance alliance) {
        this.alliance = alliance;
        aimLeftSide = startPose().x() < FIELD_CENTER_X;
    }

    public Alliance getAlliance() { return alliance; }
    public boolean isBlue() { return alliance == Alliance.AZUL; }

    /** Posición de inicio de la alianza. */
    public Pose startPose() {
        boolean blue = isBlue();
        return new Pose(blue ? BLUE_START_X : RED_START_X,
                blue ? BLUE_START_Y : RED_START_Y,
                Math.toRadians(blue ? BLUE_START_HEADING_DEG : RED_START_HEADING_DEG));
    }

    /** Actualiza cuadrante y canasta objetivo con la posición del robot. Llámalo una vez por loop. */
    public void update(Pose pose) {
        col = quadrantIndex(pose.x());
        row = quadrantIndex(pose.y());

        // Lado de la cancha -> canasta del hive (con margen en el centro para no brincar)
        if (pose.x() < FIELD_CENTER_X - SIDE_SWITCH_MARGIN) aimLeftSide = true;
        if (pose.x() > FIELD_CENTER_X + SIDE_SWITCH_MARGIN) aimLeftSide = false;
        if (isBlue()) {
            targetX = aimLeftSide ? BLUE_LEFT_TARGET_X : BLUE_RIGHT_TARGET_X;
            targetY = aimLeftSide ? BLUE_LEFT_TARGET_Y : BLUE_RIGHT_TARGET_Y;
        } else {
            targetX = aimLeftSide ? RED_LEFT_TARGET_X : RED_RIGHT_TARGET_X;
            targetY = aimLeftSide ? RED_LEFT_TARGET_Y : RED_RIGHT_TARGET_Y;
        }
    }

    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }
    public boolean isAimingLeft() { return aimLeftSide; }

    /** Ángulo en la cancha desde el robot hacia la canasta (rad). */
    public double angleToTarget(Pose pose) {
        return Math.atan2(targetY - pose.y(), targetX - pose.x());
    }

    /** Distancia del robot a la canasta (in). */
    public double distanceToTarget(Pose pose) {
        return Math.hypot(targetX - pose.x(), targetY - pose.y());
    }

    public String quadrant() { return quadrantName(col, row); }
    public boolean inShootZone() { return isShootZone(col); }

    /** Velocidad del shooter para esta posición (0 = no hay valor, usa la normal). */
    public double speedAt(Pose pose) {
        return interpolateCorners(isBlue() ? BLUE_SPEED : RED_SPEED, pose.x(), pose.y(), true);
    }

    /** Corrección de puntería para esta posición (grados). */
    public double trimAt(Pose pose) {
        return interpolateCorners(isBlue() ? BLUE_TRIM : RED_TRIM, pose.x(), pose.y(), false);
    }

    /** Columna o fila (0 a 5) según la posición en pulgadas. */
    public static int quadrantIndex(double inches) {
        int i = (int) Math.floor(inches / QUADRANT_SIZE);
        return Math.max(0, Math.min(5, i));
    }

    /** true si la columna (0 = A ... 5 = F) está en una zona de tiro lateral. */
    public static boolean isShootZone(int col) {
        return col < SHOOT_ZONE_COLUMNS || col >= 6 - SHOOT_ZONE_COLUMNS;
    }

    /** Nombre del cuadrante, por ejemplo "C4". */
    public static String quadrantName(int col, int row) {
        return "" + (char) ('A' + col) + (row + 1);
    }

    /**
     * Valor en la posición (x, y) mezclando las 4 esquinas del cuadro donde está el robot.
     * La tabla es 7 x 7 y se escribe con y = 144 arriba.
     * Si zeroMeansUnset es true y alguna de las 4 esquinas está en 0, regresa 0 (= "no hay valor").
     */
    public static double interpolateCorners(double[][] table, double x, double y, boolean zeroMeansUnset) {
        double gx = Math.max(0, Math.min(6, x / QUADRANT_SIZE)); // 0 a 6 en esquinas
        double gy = Math.max(0, Math.min(6, y / QUADRANT_SIZE));
        int c0 = Math.min(5, (int) Math.floor(gx));
        int r0 = Math.min(5, (int) Math.floor(gy));
        double tx = gx - c0, ty = gy - r0;

        double v00 = table[6 - r0][c0];         // abajo-izquierda
        double v10 = table[6 - r0][c0 + 1];     // abajo-derecha
        double v01 = table[6 - (r0 + 1)][c0];   // arriba-izquierda
        double v11 = table[6 - (r0 + 1)][c0 + 1]; // arriba-derecha

        // Peso de cada esquina (más cerca = más peso)
        double w00 = (1 - tx) * (1 - ty), w10 = tx * (1 - ty), w01 = (1 - tx) * ty, w11 = tx * ty;

        // Si una esquina que sí cuenta está en 0, no hay valor completo para este punto
        if (zeroMeansUnset && ((w00 > 0 && v00 == 0) || (w10 > 0 && v10 == 0)
                || (w01 > 0 && v01 == 0) || (w11 > 0 && v11 == 0))) return 0;

        return v00 * w00 + v10 * w10 + v01 * w01 + v11 * w11;
    }
}
