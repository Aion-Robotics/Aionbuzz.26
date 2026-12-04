package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Repository.GyroController;
import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;

/**
 * Fase 1 do Autônomo BioBuzz: Leave-Park de segurança.
 *
 * Executa apenas um deslocamento para sair da posição inicial e alcançar
 * uma posição segura. Não utiliza AprilTag, shooter, intake ou flor.
 *
 * O OpMode é iterativo de propósito: não usa sleep() nem bloqueia o loop.
 */
@Autonomous(name = "LeavePark")
public class LeavePark extends OpMode {

    // =============================================================
    // Valores iniciais de teste — ajustar na arena física.
    // =============================================================

    /** Aproximadamente um tile da arena BioBuzz. */
    private static final double DISTANCIA_LEAVE_PARK_CM = 60.0;

    /** Potência nominal do deslocamento por encoder. */
    private static final double POTENCIA_LEAVE_PARK = 0.35;

    /**
     * Compensação inicial para o motor direito, que está mais lento no teste.
     * 1.00 = sem compensação; aumentar se o robô continuar curvando.
     */
    private static final double FATOR_MOTOR_DIREITO = 1.05;

    /** Correção de heading durante o deslocamento. */
    private static final double KP_HEADING = 0.018;
    private static final double CORRECAO_HEADING_MAXIMA = 0.12;

    /** Margem para considerar os motores chegados ao alvo. */
    private static final int TOLERANCIA_TICKS = 20;

    /** Proteção contra travamento ou escala incorreta. */
    private static final double TIMEOUT_MOVIMENTO_S = 4.0;

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private GyroController gyro;

    private Estado estado = Estado.NAO_INICIADO;
    private long inicioMovimentoNanos;
    private int alvoDir;
    private int alvoEsq;

    private enum Estado {
        NAO_INICIADO,
        MOVENDO,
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
        motorEsq.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_ESQUERDO);

        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorDir.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        gyro = new GyroController(hardwareMap);
        pararMotores();

        estado = Estado.NAO_INICIADO;

        telemetry.addLine("LeavePark pronto");
        telemetry.addData("Distância inicial (cm)", DISTANCIA_LEAVE_PARK_CM);
        telemetry.addData("Potência inicial", POTENCIA_LEAVE_PARK);
        telemetry.addLine("Pressione PLAY para iniciar");
        telemetry.update();
    }

    @Override
    public void start() {
        gyro.resetYaw();
        gyro.startHeadingHold();

        alvoDir = calcularTicks(DISTANCIA_LEAVE_PARK_CM);
        alvoEsq = calcularTicks(DISTANCIA_LEAVE_PARK_CM);

        // Mantém RUN_USING_ENCODER para aplicar exatamente a mesma
        // convenção de sinais do TeleOp durante o avanço:
        // motorEsq.setPower(-esquerda) e motorDir.setPower(direita).
        motorDir.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        inicioMovimentoNanos = System.nanoTime();
        estado = Estado.MOVENDO;
    }

    @Override
    public void loop() {
        if (estado == Estado.MOVENDO) {
            atualizarMovimento();
        } else {
            pararMotores();
        }

        atualizarTelemetria();
    }

    private void atualizarMovimento() {
        double tempoMovimento = tempoDesde(inicioMovimentoNanos);
        boolean chegouDir = chegouAoAlvo(motorDir, alvoDir);
        boolean chegouEsq = chegouAoAlvo(motorEsq, alvoEsq);

        if (chegouDir && chegouEsq) {
            finalizarComSucesso();
            return;
        }

        if (tempoMovimento >= TIMEOUT_MOVIMENTO_S) {
            estado = Estado.FALHA;
            pararMotores();
            return;
        }

        // Mesma lógica de mistura do TeleOp:
        // avanco = -left_stick_y;
        // giro = -left_stick_x;
        // esquerda = avanco + giro;
        // direita = avanco - giro;
        double avanco = POTENCIA_LEAVE_PARK;
        double giro = gyro.headingCorrection(
                KP_HEADING,
                CORRECAO_HEADING_MAXIMA
        );

        double esquerda = Range.clip(
                avanco + giro,
                -1.0,
                1.0
        );
        double direita = Range.clip(
                (avanco - giro) * FATOR_MOTOR_DIREITO,
                -1.0,
                1.0
        );

        // Polaridade validada no TeleOp: o motor esquerdo recebe a inversão
        // explícita e o direito recebe o comando sem inversão adicional.
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private void finalizarComSucesso() {
        pararMotores();
        motorDir.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        estado = Estado.FINALIZADO;
    }

    private boolean chegouAoAlvo(DcMotor motor, int alvo) {
        return Math.abs(motor.getCurrentPosition())
                >= alvo - TOLERANCIA_TICKS;
    }

    private int calcularTicks(double distanciaCm) {
        double circunferencia =
                TeleopRegionalConfig.DRIVE_CIRCUNFERENCIA_RODA_CM;
        double ticksPorVolta =
                TeleopRegionalConfig.DRIVE_TICKS_POR_VOLTA;

        return (int) Math.round(
                distanciaCm / circunferencia * ticksPorVolta
        );
    }

    private void pararMotores() {
        if (motorDir != null) {
            motorDir.setPower(0.0);
        }
        if (motorEsq != null) {
            motorEsq.setPower(0.0);
        }
    }

    private double tempoDesde(long inicioNanos) {
        return (System.nanoTime() - inicioNanos) / 1_000_000_000.0;
    }

    private void atualizarTelemetria() {
        telemetry.addData("Estado", estado);
        telemetry.addData("Distância alvo (cm)", DISTANCIA_LEAVE_PARK_CM);
        telemetry.addData("Alvo ticks", "E %d | D %d", alvoEsq, alvoDir);
        telemetry.addData(
                "Posição atual",
                "E %d | D %d",
                motorEsq == null ? 0 : motorEsq.getCurrentPosition(),
                motorDir == null ? 0 : motorDir.getCurrentPosition()
        );

        if (gyro != null) {
            telemetry.addData("Heading", "%.2f graus", gyro.getContinuousAngle());
            telemetry.addData("Erro heading", "%.2f graus", gyro.getHeadingError());
        }

        if (estado == Estado.MOVENDO) {
            telemetry.addData(
                    "Tempo",
                    "%.2f / %.2f s",
                    tempoDesde(inicioMovimentoNanos),
                    TIMEOUT_MOVIMENTO_S
            );
        } else if (estado == Estado.FINALIZADO) {
            telemetry.addLine("LeavePark concluído");
        } else if (estado == Estado.FALHA) {
            telemetry.addLine("Falha: timeout do deslocamento");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        pararMotores();

        if (motorDir != null) {
            motorDir.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (motorEsq != null) {
            motorEsq.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}