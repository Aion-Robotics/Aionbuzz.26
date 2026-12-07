package org.firstinspires.ftc.teamcode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;

@Autonomous
public class LeaveParkSemGyro extends OpMode {
    private static final double DISTANCIA_LEAVE_PARK_CM = 230.0;
    private static final double DISTANCIA_SEGUNDO_AVANCO_CM = 90.0;
    private static final double POTENCIA_LEAVE_PARK = 0.50;

    private static final double POTENCIA_GIRO_ESQUERDA = 0.35;
    private static final double TEMPO_GIRO_S = 1.0;

    private static final int TOLERANCIA_TICKS = 20;
    private static final int TOLERANCIA_RESET_TICKS = 5;
    private static final int CICLOS_RESET_ESTAVEL = 3;

    private static final double TIMEOUT_MOVIMENTO_S = 25.0;
    private static final double TIMEOUT_RESET_ENCODERS_S = 0.30;

    private DcMotor motorDir;
    private DcMotor motorEsq;

    private Estado estado = Estado.NAO_INICIADO;
    private long inicioEtapaNanos;
    private int alvoDir;
    private int alvoEsq;
    private int ciclosResetEncoders;
    private String motivoFalha = "";

    private enum Estado {
        NAO_INICIADO,
        MOVENDO,
        GIRANDO_SEM_GYRO,
        RESETANDO_ENCODERS,
        MOVENDO_APOS_GIRO,
        FINALIZADO,
        FALHA
    }

    @Override
    public void init() {
        motorDir = hardwareMap.get(
                DcMotor.class,
                TeleopRegionalConfig.MOTOR_DIREITO
        );
        motorEsq = hardwareMap.get(
                DcMotor.class,
                TeleopRegionalConfig.MOTOR_ESQUERDO
        );

        motorDir.setDirection(DcMotorSimple.Direction.FORWARD);
        motorEsq.setDirection(
                TeleopRegionalConfig.DIRECAO_MOTOR_ESQUERDO
        );

        motorDir.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        motorEsq.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        zerarEncoders();
        pararMotores();

        telemetry.addLine("LeavePark sem gyro pronto");
        telemetry.addData(
                "Primeira reta (cm)",
                DISTANCIA_LEAVE_PARK_CM
        );
        telemetry.addData(
                "Segunda reta (cm)",
                DISTANCIA_SEGUNDO_AVANCO_CM
        );
        telemetry.addData(
                "Tempo de giro (s)",
                TEMPO_GIRO_S
        );
        telemetry.update();
    }

    @Override
    public void start() {
        prepararMovimento(DISTANCIA_LEAVE_PARK_CM);
        estado = Estado.MOVENDO;
    }

    @Override
    public void loop() {
        if (estado == Estado.MOVENDO
                || estado == Estado.MOVENDO_APOS_GIRO) {
            atualizarMovimento();
        } else if (estado == Estado.GIRANDO_SEM_GYRO) {
            atualizarGiroSemGyro();
        } else if (estado == Estado.RESETANDO_ENCODERS) {
            atualizarResetEncoders();
        } else {
            pararMotores();
        }

        atualizarTelemetria();
    }

    private void atualizarMovimento() {
        if (chegouAoAlvo(motorDir, alvoDir)
                && chegouAoAlvo(motorEsq, alvoEsq)) {
            if (estado == Estado.MOVENDO) {
                iniciarGiroSemGyro();
            } else {
                finalizarComSucesso();
            }
            return;
        }

        if (tempoDesde(inicioEtapaNanos) >= TIMEOUT_MOVIMENTO_S) {
            falhar("TIMEOUT_DESLOCAMENTO");
            return;
        }

        // Mesmos sinais de avanço utilizados no TeleOp.
        double avanco = POTENCIA_LEAVE_PARK;
        double giro = 0.0;
        aplicarMistura(avanco, giro);
    }

    private void iniciarGiroSemGyro() {
        pararMotores();
        inicioEtapaNanos = System.nanoTime();
        estado = Estado.GIRANDO_SEM_GYRO;
    }

    private void atualizarGiroSemGyro() {
        double tempo = tempoDesde(inicioEtapaNanos);

        if (tempo >= TEMPO_GIRO_S) {
            iniciarResetEncoders();
            return;
        }

        // Giro temporizado para a esquerda.
        // Se o sentido físico estiver invertido, troque ambos os sinais.
        motorEsq.setPower(-POTENCIA_GIRO_ESQUERDA);
        motorDir.setPower(-POTENCIA_GIRO_ESQUERDA);
    }

    private void iniciarResetEncoders() {
        pararMotores();
        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ciclosResetEncoders = 0;
        inicioEtapaNanos = System.nanoTime();
        estado = Estado.RESETANDO_ENCODERS;
    }

    private void atualizarResetEncoders() {
        pararMotores();

        boolean zerados = Math.abs(motorDir.getCurrentPosition())
                <= TOLERANCIA_RESET_TICKS
                && Math.abs(motorEsq.getCurrentPosition())
                <= TOLERANCIA_RESET_TICKS;

        if (zerados) {
            ciclosResetEncoders++;
        } else {
            ciclosResetEncoders = 0;
        }

        if (ciclosResetEncoders >= CICLOS_RESET_ESTAVEL) {
            prepararMovimento(DISTANCIA_SEGUNDO_AVANCO_CM);
            estado = Estado.MOVENDO_APOS_GIRO;
            return;
        }

        if (tempoDesde(inicioEtapaNanos)
                >= TIMEOUT_RESET_ENCODERS_S) {
            falhar("RESET_ENCODERS_NAO_CONFIRMADO");
        }
    }

    private void prepararMovimento(double distanciaCm) {
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        alvoDir = calcularTicks(distanciaCm);
        alvoEsq = calcularTicks(distanciaCm);
        inicioEtapaNanos = System.nanoTime();
    }

    private void aplicarMistura(double avanco, double giro) {
        double esquerda = Range.clip(avanco + giro, -1.0, 1.0);
        double direita = Range.clip(avanco - giro, -1.0, 1.0);
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private boolean chegouAoAlvo(DcMotor motor, int alvo) {
        return Math.abs(motor.getCurrentPosition())
                >= alvo - TOLERANCIA_TICKS;
    }

    private int calcularTicks(double distanciaCm) {
        return (int) Math.round(
                distanciaCm
                        / TeleopRegionalConfig.DRIVE_CIRCUNFERENCIA_RODA_CM
                        * TeleopRegionalConfig.DRIVE_TICKS_POR_VOLTA
        );
    }

    private void finalizarComSucesso() {
        pararMotores();
        estado = Estado.FINALIZADO;
    }

    private void falhar(String motivo) {
        motivoFalha = motivo;
        estado = Estado.FALHA;
        pararMotores();
    }

    private void zerarEncoders() {
        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void pararMotores() {
        motorDir.setPower(0.0);
        motorEsq.setPower(0.0);
    }

    private double tempoDesde(long inicioNanos) {
        return (System.nanoTime() - inicioNanos)
                / 1_000_000_000.0;
    }

    private void atualizarTelemetria() {
        telemetry.addData("Estado", estado);
        telemetry.addData(
                "Encoders",
                "E %d | D %d",
                motorEsq.getCurrentPosition(),
                motorDir.getCurrentPosition()
        );
        telemetry.addData(
                "Alvo ticks",
                "E %d | D %d",
                alvoEsq,
                alvoDir
        );
        telemetry.addData(
                "Potência motores",
                "E %.2f | D %.2f",
                motorEsq.getPower(),
                motorDir.getPower()
        );

        if (estado == Estado.GIRANDO_SEM_GYRO) {
            telemetry.addData(
                    "Tempo giro",
                    "%.2f / %.2f s",
                    tempoDesde(inicioEtapaNanos),
                    TEMPO_GIRO_S
            );
        } else if (estado == Estado.RESETANDO_ENCODERS) {
            telemetry.addData(
                    "Reset",
                    "%d/%d ciclos",
                    ciclosResetEncoders,
                    CICLOS_RESET_ESTAVEL
            );
        } else if (estado == Estado.FALHA) {
            telemetry.addData("Motivo da falha", motivoFalha);
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        pararMotores();
    }
}
