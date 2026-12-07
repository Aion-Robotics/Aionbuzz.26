package org.firstinspires.ftc.teamcode.Repository;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class GyroController {
    public enum TurnStatus {
        RUNNING,
        SUCCESS,
        TIMEOUT,
        IMU_LOST
    }

    public static class TurnOutput {
        public final TurnStatus status;
        public final double angle;
        public final double targetAngle;
        public final double error;
        public final double turnPower;
        public final double angularVelocity;
        public final int stableReadings;

        private TurnOutput(
                TurnStatus status,
                double angle,
                double targetAngle,
                double error,
                double turnPower,
                double angularVelocity,
                int stableReadings
        ) {
            this.status = status;
            this.angle = angle;
            this.targetAngle = targetAngle;
            this.error = error;
            this.turnPower = turnPower;
            this.angularVelocity = angularVelocity;
            this.stableReadings = stableReadings;
        }
    }

    private static final double MIN_TURN_POWER = 0.18;

    // Tolerâncias usadas para confirmar o fim de um giro.
    private static final double TOLERANCIA_GIRO_GRAUS = 1;
    private static final double VELOCIDADE_ANGULAR_MAXIMA = 10.0;
    private static final int LEITURAS_ESTAVEIS_NECESSARIAS = 3;
    private static final double TIMEOUT_PERDA_IMU_S = 0.50;

    private final IMU imu;

    private double continuousAngle;
    private double lastYaw;
    private double headingTarget;
    private boolean headingHoldStarted;

    private boolean turnStarted;
    private boolean turnFinished;
    private double targetAngle;
    private double filteredAngularVelocity;
    private double previousAngle;
    private long previousTimeNanos;
    private long turnTimeoutNanos;
    private int stableReadings;
    private TurnStatus turnStatus = TurnStatus.RUNNING;
    private long inicioPerdaImuNanos;
    private boolean leituraImuValida;
    private boolean ancorarProximaLeituraValida;

    public GyroController(HardwareMap hardwareMap) {
        this(
                hardwareMap,
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );
    }

    public GyroController(
            HardwareMap hardwareMap,
            RevHubOrientationOnRobot.LogoFacingDirection logoDirection,
            RevHubOrientationOnRobot.UsbFacingDirection usbDirection
    ) {
        imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                logoDirection,
                usbDirection
        );

        imu.initialize(new IMU.Parameters(orientation));
        resetYaw();
    }

    public void resetYaw() {
        imu.resetYaw();
        double yaw = readYaw();
        leituraImuValida = ehNumeroValido(yaw);
        lastYaw = leituraImuValida ? yaw : 0.0;
        continuousAngle = 0.0;
        headingTarget = 0.0;
        headingHoldStarted = false;
        ancorarProximaLeituraValida = !leituraImuValida;
        inicioPerdaImuNanos = leituraImuValida
                ? 0L
                : System.nanoTime();
    }

    public double getYaw() {
        double yaw = readYaw();
        if (!ehNumeroValido(yaw)) {
            registrarPerdaImu();
            return lastYaw;
        }
        registrarRecuperacaoImu(yaw);
        return yaw;
    }

    public double getContinuousAngle() {
        double currentYaw = readYaw();

        if (!ehNumeroValido(currentYaw)) {
            registrarPerdaImu();
            return continuousAngle;
        }

        registrarRecuperacaoImu(currentYaw);

        if (ancorarProximaLeituraValida) {
            lastYaw = currentYaw;
            continuousAngle = 0.0;
            ancorarProximaLeituraValida = false;
            return continuousAngle;
        }

        double delta = currentYaw - lastYaw;

        while (delta > 180.0) delta -= 360.0;
        while (delta < -180.0) delta += 360.0;

        double novoAngulo = continuousAngle + delta;
        if (!ehNumeroValido(novoAngulo)) {
            registrarPerdaImu();
            return continuousAngle;
        }

        continuousAngle = novoAngulo;
        lastYaw = currentYaw;
        return continuousAngle;
    }

    public void startHeadingHold() {
        headingTarget = getContinuousAngle();
        headingHoldStarted = true;
    }

    public void setHeadingTarget(double headingDegrees) {
        headingTarget = ehNumeroValido(headingDegrees)
                ? headingDegrees
                : continuousAngle;
        headingHoldStarted = true;
    }

    public double getHeadingTarget() {
        return headingTarget;
    }

    public double getHeadingError() {
        if (!headingHoldStarted) startHeadingHold();
        return headingTarget - getContinuousAngle();
    }

    public double straightCorrection() {
        return headingCorrection(0.032, 0.22);
    }

    public double straightCorrection(double kp, double maxCorrection) {
        return headingCorrection(kp, maxCorrection);
    }

    public double straightCorrection(
            double yaw,
            double kp,
            double maxCorrection
    ) {
        if (!ehNumeroValido(yaw)
                || !ehNumeroValido(kp)
                || !ehNumeroValido(maxCorrection)) {
            return 0.0;
        }
        return Range.clip(
                yaw * kp,
                -Math.abs(maxCorrection),
                Math.abs(maxCorrection)
        );
    }

    public double headingCorrection(double kp, double maxCorrection) {
        double error = getHeadingError();
        if (!ehNumeroValido(error)
                || !ehNumeroValido(kp)
                || !ehNumeroValido(maxCorrection)) {
            return 0.0;
        }
        return Range.clip(
                error * kp,
                -Math.abs(maxCorrection),
                Math.abs(maxCorrection)
        );
    }

    public void startTurn(double degrees) {
        startTurn(degrees, 12.0);
    }

    public void startTurn(double degrees, double timeoutSeconds) {
        double initialAngle = getContinuousAngle();

        if (!ehNumeroValido(initialAngle)) initialAngle = 0.0;
        if (!ehNumeroValido(degrees)) degrees = 0.0;
        if (!ehNumeroValido(timeoutSeconds) || timeoutSeconds < 0.0) {
            timeoutSeconds = 0.0;
        }

        targetAngle = initialAngle + degrees;
        if (!ehNumeroValido(targetAngle)) targetAngle = initialAngle;
        filteredAngularVelocity = 0.0;
        previousAngle = initialAngle;
        previousTimeNanos = System.nanoTime();
        turnTimeoutNanos = System.nanoTime()
                + (long) (timeoutSeconds * 1_000_000_000L);
        stableReadings = 0;
        turnStarted = true;
        turnFinished = false;
        turnStatus = TurnStatus.RUNNING;
    }

    public TurnOutput updateTurn() {
        if (!turnStarted) {
            throw new IllegalStateException(
                    "Chame startTurn() antes de updateTurn()."
            );
        }

        if (turnFinished) {
            return output(0.0, 0.0, 0.0);
        }

        if (System.nanoTime() >= turnTimeoutNanos) {
            turnFinished = true;
            turnStatus = TurnStatus.TIMEOUT;
            return output(0.0, 0.0, 0.0);
        }

        double currentAngle = getContinuousAngle();

        if (!leituraImuValida) {
            stableReadings = 0;

            if (tempoPerdaImu() >= TIMEOUT_PERDA_IMU_S) {
                turnFinished = true;
                turnStatus = TurnStatus.IMU_LOST;
                return output(0.0, currentAngle,
                        targetAngle - currentAngle);
            }

            // Não continuar girando às cegas durante uma perda curta.
            return output(0.0, currentAngle,
                    targetAngle - currentAngle);
        }

        double error = targetAngle - currentAngle;

        long now = System.nanoTime();
        double deltaTime = (now - previousTimeNanos)
                / 1_000_000_000.0;
        if (deltaTime <= 0.0) deltaTime = 0.001;

        double rawAngularVelocity = (currentAngle - previousAngle)
                / deltaTime;
        if (!ehNumeroValido(rawAngularVelocity)) rawAngularVelocity = 0.0;
        filteredAngularVelocity =
                0.8 * filteredAngularVelocity
                        + 0.2 * rawAngularVelocity;
        if (!ehNumeroValido(filteredAngularVelocity)) {
            filteredAngularVelocity = 0.0;
        }

        double kp = 0.022;
        double kd = 0.0;

        double command = Range.clip(
                kp * error - kd * filteredAngularVelocity,
                -0.35,
                0.35
        );

        if (Math.abs(error) <= TOLERANCIA_GIRO_GRAUS
                && Math.abs(filteredAngularVelocity)
                <= VELOCIDADE_ANGULAR_MAXIMA) {
            stableReadings++;

            if (stableReadings >= LEITURAS_ESTAVEIS_NECESSARIAS) {
                turnFinished = true;
                turnStatus = TurnStatus.SUCCESS;
                command = 0.0;
            }
        } else {
            stableReadings = 0;
        }

        if (!turnFinished
                && Math.abs(error) > TOLERANCIA_GIRO_GRAUS
                && Math.abs(command) < MIN_TURN_POWER) {
            command = Math.copySign(MIN_TURN_POWER, command);
        }

        previousAngle = currentAngle;
        previousTimeNanos = now;

        return output(
                command,
                currentAngle,
                error
        );
    }

    public boolean isTurnFinished() {
        return turnFinished;
    }

    public TurnStatus getTurnStatus() {
        return turnStatus;
    }

    private TurnOutput output(
            double command,
            double angle,
            double error
    ) {
        if (!ehNumeroValido(command)) command = 0.0;
        if (!ehNumeroValido(angle)) angle = continuousAngle;
        if (!ehNumeroValido(error)) error = 0.0;
        if (!ehNumeroValido(filteredAngularVelocity)) {
            filteredAngularVelocity = 0.0;
        }
        return new TurnOutput(
                turnStatus,
                angle,
                targetAngle,
                error,
                command,
                filteredAngularVelocity,
                stableReadings
        );
    }

    private double readYaw() {
        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    private boolean ehNumeroValido(double valor) {
        return !Double.isNaN(valor) && !Double.isInfinite(valor);
    }

    private void registrarPerdaImu() {
        leituraImuValida = false;
        if (inicioPerdaImuNanos == 0L) {
            inicioPerdaImuNanos = System.nanoTime();
        }
    }

    private void registrarRecuperacaoImu(double yawValido) {
        leituraImuValida = true;
        inicioPerdaImuNanos = 0L;
    }

    private double tempoPerdaImu() {
        if (inicioPerdaImuNanos == 0L) return 0.0;
        return (System.nanoTime() - inicioPerdaImuNanos)
                / 1_000_000_000.0;
    }
}
