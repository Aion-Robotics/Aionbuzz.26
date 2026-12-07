package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;

@Autonomous
public class LeaveParkEncoder extends OpMode{
    private static final double DISTANCIA_LEAVE_PARK_CM = 230.0;
    private static final double DISTANCIA_SEGUNDO_AVANCO_CM = 90.0;
    private static final double POTENCIA_LEAVE_PARK = 0.50;

    private static final double ANGULO_ALVO_GRAUS = 90.0;
    private static final double KP_GIRO_ENCODER = 0.022;
    private static final double POTENCIA_MINIMA_GIRO = 0.14;
    private static final double POTENCIA_MAXIMA_GIRO = 0.35;
    private static final double TOLERANCIA_GIRO_GRAUS = 2.5;
    private static final int LEITURAS_ESTAVEIS_NECESSARIAS = 3;

    // Valor inicial de calibração. Ajustar após medir o giro real na arena.
    private static final double TICKS_POR_GRAU_GIRO = 18.0;

    private static final int TOLERANCIA_TICKS = 20;
    private static final int TOLERANCIA_RESET_TICKS = 5;
    private static final int CICLOS_RESET_ESTAVEIS = 3;
    private static final double TIMEOUT_MOVIMENTO_S = 25.0;
    private static final double TIMEOUT_GIRO_S = 5.0;
    private static final double TIMEOUT_RESET_S = 0.30;

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private Estado estado = Estado.NAO_INICIADO;
    private long inicioEtapaNanos;
    private int alvoDir;
    private int alvoEsq;
    private int giroInicioDir;
    private int giroInicioEsq;
    private int leiturasEstaveis;
    private int ciclosReset;
    private double anguloEstimado;
    private double erroGiro;
    private double potenciaGiro;
    private String motivoFalha = "";

    private enum Estado {
        NAO_INICIADO,
        MOVENDO,
        GIRANDO_ENCODER,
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
        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zerarEncoders();
        pararMotores();

        telemetry.addLine("LeavePark encoder-turn pronto");
        telemetry.addData("Ticks/grau giro", TICKS_POR_GRAU_GIRO);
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
        } else if (estado == Estado.GIRANDO_ENCODER) {
            atualizarGiroEncoder();
        } else if (estado == Estado.RESETANDO_ENCODERS) {
            atualizarReset();
        } else {
            pararMotores();
        }
        atualizarTelemetria();
    }

    private void atualizarMovimento() {
        if (chegou(motorDir, alvoDir) && chegou(motorEsq, alvoEsq)) {
            if (estado == Estado.MOVENDO) {
                iniciarGiroEncoder();
            } else {
                estado = Estado.FINALIZADO;
                pararMotores();
            }
            return;
        }

        if (tempoDesde(inicioEtapaNanos) >= TIMEOUT_MOVIMENTO_S) {
            falhar("TIMEOUT_DESLOCAMENTO");
            return;
        }

        aplicarMistura(POTENCIA_LEAVE_PARK, 0.0);
    }

    private void iniciarGiroEncoder() {
        pararMotores();
        giroInicioDir = motorDir.getCurrentPosition();
        giroInicioEsq = motorEsq.getCurrentPosition();
        leiturasEstaveis = 0;
        inicioEtapaNanos = System.nanoTime();
        estado = Estado.GIRANDO_ENCODER;
    }

    private void atualizarGiroEncoder() {
        int deltaDir = motorDir.getCurrentPosition() - giroInicioDir;
        int deltaEsq = motorEsq.getCurrentPosition() - giroInicioEsq;

        // A diferença de deslocamento dos lados estima a rotação.
        anguloEstimado = (deltaDir - deltaEsq)
                / TICKS_POR_GRAU_GIRO;
        erroGiro = ANGULO_ALVO_GRAUS - anguloEstimado;

        double comando = Range.clip(
                KP_GIRO_ENCODER * erroGiro,
                -POTENCIA_MAXIMA_GIRO,
                POTENCIA_MAXIMA_GIRO
        );

        if (Math.abs(erroGiro) > TOLERANCIA_GIRO_GRAUS
                && Math.abs(comando) < POTENCIA_MINIMA_GIRO) {
            comando = Math.copySign(POTENCIA_MINIMA_GIRO, comando);
        }
        potenciaGiro = comando;

        if (Math.abs(erroGiro) <= TOLERANCIA_GIRO_GRAUS) {
            leiturasEstaveis++;
        } else {
            leiturasEstaveis = 0;
        }

        if (leiturasEstaveis >= LEITURAS_ESTAVEIS_NECESSARIAS) {
            iniciarResetEncoders();
            return;
        }

        if (tempoDesde(inicioEtapaNanos) >= TIMEOUT_GIRO_S) {
            falhar("TIMEOUT_GIRO_ENCODER");
            return;
        }

        // O sinal é mantido igual ao giro do teste sem gyro.
        aplicarMistura(0.0, comando);
    }

    private void iniciarResetEncoders() {
        pararMotores();
        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ciclosReset = 0;
        inicioEtapaNanos = System.nanoTime();
        estado = Estado.RESETANDO_ENCODERS;
    }

    private void atualizarReset() {
        pararMotores();
        boolean zerados = Math.abs(motorDir.getCurrentPosition())
                <= TOLERANCIA_RESET_TICKS
                && Math.abs(motorEsq.getCurrentPosition())
                <= TOLERANCIA_RESET_TICKS;

        ciclosReset = zerados ? ciclosReset + 1 : 0;

        if (ciclosReset >= CICLOS_RESET_ESTAVEIS) {
            prepararMovimento(DISTANCIA_SEGUNDO_AVANCO_CM);
            estado = Estado.MOVENDO_APOS_GIRO;
            return;
        }

        if (tempoDesde(inicioEtapaNanos) >= TIMEOUT_RESET_S) {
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

    private boolean chegou(DcMotor motor, int alvo) {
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

    private void falhar(String motivo) {
        motivoFalha = motivo;
        estado = Estado.FALHA;
        pararMotores();
    }

    private double tempoDesde(long inicioNanos) {
        return (System.nanoTime() - inicioNanos) / 1_000_000_000.0;
    }

    private void atualizarTelemetria() {
        telemetry.addData("Estado", estado);
        telemetry.addData("Encoders", "E %d | D %d",
                motorEsq.getCurrentPosition(),
                motorDir.getCurrentPosition());
        telemetry.addData("Alvo", "E %d | D %d", alvoEsq, alvoDir);
        telemetry.addData("Potência", "E %.2f | D %.2f",
                motorEsq.getPower(), motorDir.getPower());
        telemetry.addData("Ângulo estimado", "%.2f", anguloEstimado);
        telemetry.addData("Erro giro", "%.2f", erroGiro);
        telemetry.addData("Potência giro", "%.2f", potenciaGiro);
        telemetry.addData("Estáveis", "%d/%d",
                leiturasEstaveis,
                LEITURAS_ESTAVEIS_NECESSARIAS);
        if (estado == Estado.RESETANDO_ENCODERS) {
            telemetry.addData("Reset", "%d/%d",
                    ciclosReset, CICLOS_RESET_ESTAVEIS);
        }
        if (estado == Estado.FALHA) {
            telemetry.addData("Falha", motivoFalha);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        pararMotores();
    }
}
