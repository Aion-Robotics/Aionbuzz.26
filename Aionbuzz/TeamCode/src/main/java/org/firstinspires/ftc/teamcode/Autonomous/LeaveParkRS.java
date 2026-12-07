package org.firstinspires.ftc.teamcode.Autonomous;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Repository.GyroController;
import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;

@Autonomous(name = "Leave Park Curto")
public class LeaveParkRS extends OpMode{
    private static final double DISTANCIA_SAIDA_RED_SCORING_CM = 70.0;

    /** Deslocamento lateral teórico em direção à Loading Zone vermelha. */
    private static final double DISTANCIA_LOADING_ZONE_CM = 97.0;

    /** Potência nominal do deslocamento por encoder. */
    private static final double POTENCIA_LEAVE_PARK = 0.50;

    /** Margem para considerar os motores chegados ao alvo. */
    private static final int TOLERANCIA_TICKS = 20;

    /** Proteção contra travamento ou escala incorreta. */
    private static final double TIMEOUT_MOVIMENTO_S = 25.0;

    /** Saindo do Red Scoring, o giro teórico é 90 graus à direita. */
    private static final double ANGULO_GIRO_DIREITA_GRAUS = -90.0;

    /** Proteção contra travamento durante o giro. */
    private static final double TIMEOUT_GIRO_S = 5.0;

    /** Verificação assíncrona do zero dos encoders após o giro. */
    private static final double TIMEOUT_RESET_ENCODERS_S = 0.30;
    private static final int TOLERANCIA_RESET_TICKS = 5;
    private static final int CICLOS_RESET_ESTAVEL = 3;

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private GyroController gyro;

    private Estado estado = Estado.NAO_INICIADO;
    private long inicioMovimentoNanos;
    private long inicioResetNanos;
    private int alvoDir;
    private int alvoEsq;
    private int ciclosResetEncoders;
    private String motivoFalha = "";
    private double ultimoAnguloGiro;
    private double ultimoErroGiro;
    private double ultimaPotenciaGiro;

    private enum Estado {
        NAO_INICIADO,
        MOVENDO,
        GIRANDO,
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
        motorEsq.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_ESQUERDO);

        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // O TeleOp não usa RUN_USING_ENCODER. Mantemos a mesma resposta
        // de potência e apenas lemos os encoders para medir a distância.
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gyro = new GyroController(hardwareMap);
        pararMotores();

        estado = Estado.NAO_INICIADO;

        telemetry.addLine("LeavePark pronto");
        telemetry.addData(
                "Rota",
                "Red Scoring -> giro direita -> Loading Zone"
        );
        telemetry.addData(
                "Saída Red Scoring (cm)",
                DISTANCIA_SAIDA_RED_SCORING_CM
        );
        telemetry.addData(
                "Deslocamento Loading Zone (cm)",
                DISTANCIA_LOADING_ZONE_CM
        );
        telemetry.addData("Potência inicial", POTENCIA_LEAVE_PARK);
        telemetry.addLine("Pressione PLAY para iniciar");
        telemetry.update();
    }

    @Override
    public void start() {
        gyro.resetYaw();
        gyro.startHeadingHold();

        alvoDir = calcularTicks(DISTANCIA_SAIDA_RED_SCORING_CM);
        alvoEsq = calcularTicks(DISTANCIA_SAIDA_RED_SCORING_CM);

        // Mantém RUN_WITHOUT_ENCODER para aplicar exatamente a mesma
        // resposta de potência e convenção de sinais do TeleOp:
        // motorEsq.setPower(-esquerda) e motorDir.setPower(direita).
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        inicioMovimentoNanos = System.nanoTime();
        estado = Estado.MOVENDO;
    }

    @Override
    public void loop() {
        if (estado == Estado.MOVENDO
                || estado == Estado.MOVENDO_APOS_GIRO) {
            atualizarMovimento();
        } else if (estado == Estado.GIRANDO) {
            atualizarGiro();
        } else if (estado == Estado.RESETANDO_ENCODERS) {
            atualizarResetEncoders();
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
            if (estado == Estado.MOVENDO) {
                iniciarGiroDireita();
            } else {
                finalizarComSucesso();
            }
            return;
        }

        if (tempoMovimento >= TIMEOUT_MOVIMENTO_S) {
            motivoFalha = "TIMEOUT_DESLOCAMENTO";
            estado = Estado.FALHA;
            pararMotores();
            return;
        }

        // Teste limpo: sem compensação de motor e sem correção automática
        // do gyro. Assim, a execução reproduz somente o avanço do TeleOp.
        //
        // Mesma lógica de mistura do TeleOp:
        // avanco = -left_stick_y;
        // giro = -left_stick_x;
        // esquerda = avanco + giro;
        // direita = avanco - giro;
        double avanco = POTENCIA_LEAVE_PARK;
        double giro = 0.0;

        double esquerda = Range.clip(
                avanco + giro,
                -1.0,
                1.0
        );
        double direita = Range.clip(
                avanco - giro,
                -1.0,
                1.0
        );

        // Polaridade validada no TeleOp: o motor esquerdo recebe a inversão
        // explícita e o direito recebe o comando sem inversão adicional.
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private void iniciarGiroDireita() {
        pararMotores();
        gyro.startTurn(
                ANGULO_GIRO_DIREITA_GRAUS,
                TIMEOUT_GIRO_S
        );
        inicioMovimentoNanos = System.nanoTime();
        estado = Estado.GIRANDO;
    }

    private void atualizarGiro() {
        GyroController.TurnOutput resultado = gyro.updateTurn();

        ultimoAnguloGiro = resultado.angle;
        ultimoErroGiro = resultado.error;
        ultimaPotenciaGiro = resultado.turnPower;

        if (resultado.status == GyroController.TurnStatus.SUCCESS) {
            iniciarSegundoAvanco();
            return;
        }

        if (resultado.status == GyroController.TurnStatus.TIMEOUT) {
            motivoFalha = "TIMEOUT_GIRO";
            estado = Estado.FALHA;
            pararMotores();
            return;
        }

        if (resultado.status == GyroController.TurnStatus.IMU_LOST) {
            motivoFalha = "IMU_LOST";
            estado = Estado.FALHA;
            pararMotores();
            return;
        }

        // Mesmo giro diferencial do TeleOp com avanco = 0:
        // esquerda = giro e direita = -giro na mistura lógica.
        double avanco = 0.0;
        double giro = Range.clip(
                resultado.turnPower,
                -1.0,
                1.0
        );

        double esquerda = Range.clip(
                avanco + giro,
                -1.0,
                1.0
        );

        double direita = Range.clip(
                avanco - giro,
                -1.0,
                1.0
        );

        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private void iniciarSegundoAvanco() {
        pararMotores();

        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        ciclosResetEncoders = 0;
        inicioResetNanos = System.nanoTime();
        estado = Estado.RESETANDO_ENCODERS;
    }

    private void atualizarResetEncoders() {
        pararMotores();

        int posicaoDir = Math.abs(motorDir.getCurrentPosition());
        int posicaoEsq = Math.abs(motorEsq.getCurrentPosition());
        boolean ambosZerados = posicaoDir <= TOLERANCIA_RESET_TICKS
                && posicaoEsq <= TOLERANCIA_RESET_TICKS;

        if (ambosZerados) {
            ciclosResetEncoders++;
        } else {
            ciclosResetEncoders = 0;
        }

        if (ciclosResetEncoders >= CICLOS_RESET_ESTAVEL) {
            motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Cria uma nova referência de yaw após o giro e o reset.
            // A segunda reta não usa correção de gyro, mas isso evita
            // carregar drift acumulado para as próximas etapas.
            gyro.resetYaw();
            gyro.startHeadingHold();

            alvoDir = calcularTicks(DISTANCIA_LOADING_ZONE_CM);
            alvoEsq = calcularTicks(DISTANCIA_LOADING_ZONE_CM);
            inicioMovimentoNanos = System.nanoTime();
            estado = Estado.MOVENDO_APOS_GIRO;
            return;
        }

        if (tempoDesde(inicioResetNanos) >= TIMEOUT_RESET_ENCODERS_S) {
            motivoFalha = "RESET_ENCODERS_NAO_CONFIRMADO";
            estado = Estado.FALHA;
            pararMotores();
        }
    }

    private void finalizarComSucesso() {
        pararMotores();
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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
        telemetry.addData(
                "Distância alvo (cm)",
                estado == Estado.MOVENDO_APOS_GIRO
                        ? DISTANCIA_LOADING_ZONE_CM
                        : DISTANCIA_SAIDA_RED_SCORING_CM
        );
        telemetry.addData("Alvo ticks", "E %d | D %d", alvoEsq, alvoDir);
        telemetry.addData(
                "Posição atual",
                "E %d | D %d",
                motorEsq == null ? 0 : motorEsq.getCurrentPosition(),
                motorDir == null ? 0 : motorDir.getCurrentPosition()
        );
        telemetry.addData(
                "Potência motores",
                "E %.2f | D %.2f",
                motorEsq == null ? 0.0 : motorEsq.getPower(),
                motorDir == null ? 0.0 : motorDir.getPower()
        );

        if (gyro != null) {
            telemetry.addData("Heading", "%.2f graus", gyro.getContinuousAngle());
            telemetry.addData("Erro heading", "%.2f graus", gyro.getHeadingError());
        }

        if (estado == Estado.MOVENDO
                || estado == Estado.MOVENDO_APOS_GIRO) {
            telemetry.addData(
                    "Tempo",
                    "%.2f / %.2f s",
                    tempoDesde(inicioMovimentoNanos),
                    TIMEOUT_MOVIMENTO_S
            );
        } else if (estado == Estado.GIRANDO) {
            telemetry.addData(
                    "Giro",
                    "ângulo %.1f | erro %.1f | potência %.2f",
                    ultimoAnguloGiro,
                    ultimoErroGiro,
                    ultimaPotenciaGiro
            );
            telemetry.addData(
                    "Tempo giro",
                    "%.2f / %.2f s",
                    tempoDesde(inicioMovimentoNanos),
                    TIMEOUT_GIRO_S
            );
        } else if (estado == Estado.RESETANDO_ENCODERS) {
            telemetry.addData(
                    "Reset encoders",
                    "E %d | D %d | estáveis %d/%d",
                    motorEsq.getCurrentPosition(),
                    motorDir.getCurrentPosition(),
                    ciclosResetEncoders,
                    CICLOS_RESET_ESTAVEL
            );
            telemetry.addData(
                    "Tempo reset",
                    "%.3f / %.3f s",
                    tempoDesde(inicioResetNanos),
                    TIMEOUT_RESET_ENCODERS_S
            );
        } else if (estado == Estado.FINALIZADO) {
            telemetry.addLine("LeavePark concluído");
        } else if (estado == Estado.FALHA) {
            telemetry.addData("Motivo da falha", motivoFalha);
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        pararMotores();

        if (motorDir != null) {
            motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (motorEsq != null) {
            motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
