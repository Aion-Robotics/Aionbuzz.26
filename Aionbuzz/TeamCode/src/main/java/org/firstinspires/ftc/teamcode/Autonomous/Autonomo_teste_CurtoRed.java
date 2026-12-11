package org.firstinspires.ftc.teamcode.Autonomous;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Repository.GyroController;
import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Locale;

@Autonomous(name = "Autonomo Curto Vermelho")
public class Autonomo_teste_CurtoRed extends OpMode {

    // =============================================================
    // LeavePark: valores preservados da versao validada
    // =============================================================

    private static final double DISTANCIA_LEAVE_PARK_CM = 55.0;
    private static final double DISTANCIA_SEGUNDO_AVANCO_CM = 97.0;
    private static final double POTENCIA_LEAVE_PARK = 0.50;
    private static final int TOLERANCIA_TICKS = 20;
    private static final double TIMEOUT_MOVIMENTO_S = 25.0;
    private static final double ANGULO_GIRO_DIREITA_GRAUS = -90.0;
    private static final double TIMEOUT_GIRO_S = 5.0;
    private static final double TIMEOUT_RESET_ENCODERS_S = 0.30;
    private static final int TOLERANCIA_RESET_TICKS = 5;
    private static final int CICLOS_RESET_ESTAVEL = 3;

    // =============================================================
    // Shooter e alimentacao: valores do Regional
    // =============================================================

    private static final double RPM_B = 3118.35775;
    private static final double ANGULACAO_B = 80.5;
    private static final double TICKS_POR_VOLTA_SHOOTER = 28.0;
    private static final double TOLERANCIA_RPM = 95.0;
    private static final double TEMPO_RPM_ESTAVEL_S = 0.20;
    private static final double TEMPO_ASSENTAMENTO_ANGULACAO_S = 0.75;

    private static final double TEMPO_ABERTURA_TRAVA_S = 0.35;
    private static final double TEMPO_FECHAMENTO_TRAVA_S = 0.25;
    private static final int QUANTIDADE_POLENS = 4;
    private static final double TEMPO_MINIMO_TRANSFER_S = 0.25;
    private static final double TEMPO_MINIMO_TRANSFER_ULTIMO_S = 0.25;
    private static final double TEMPO_MAXIMO_TRANSFER_S = 0.95;
    private static final double QUEDA_RPM_TRANSFER = 45.0;
    private static final double AUMENTO_CORRENTE_TRANSFER_A = 1.5;
    private static final int CICLOS_CONFIRMAR_TRANSFER = 2;
    private static final double TEMPO_MINIMO_ENTRE_DISPAROS_S = 1.5;
    private static final double TEMPO_MINIMO_ANTES_ULTIMO_DISPARO_S = 2.5;
    private static final double TEMPO_MAXIMO_RECUPERACAO_RPM_S = 1.5;
    private static final double TEMPO_MAXIMO_TENTATIVA_TIRO_S = 12.0;

    private static final double POSICAO_TRAVA_FECHADA = 0.96;
    private static final double POSICAO_TRAVA_ABERTA = 0.82;
    private static final double DENTES_SERVO = 19.0;
    private static final double DENTES_CAPUZ = 16.0;
    private static final double RELACAO_ENGRENAGEM = DENTES_SERVO / DENTES_CAPUZ;
    private static final double SENTIDO_ENGRENAGEM = 1.0;
    private static final double ANGULO_CAPUZ_ZERO = 0.0;
    private static final double ANGULO_SERVO_ZERO = 180.0;
    private static final double ANGULO_SERVO_MINIMO = 0.0;
    private static final double ANGULO_SERVO_MAXIMO = 300.0;
    private static final double POSICAO_SERVO_MINIMA = 0.10;
    private static final double POSICAO_SERVO_MAXIMA = 0.99;

    // =============================================================
    // AprilTag: mesmos parametros de range do preset B do Regional
    // =============================================================

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;
    private static final double RANGE_ALVO_B_IN = 50.5;
    private static final double TOLERANCIA_RANGE_IN = 1.0;
    private static final double DEADBAND_RANGE_IN = 0.5;
    private static final double TOLERANCIA_BEARING_GRAUS = 1.0;
    private static final double POTENCIA_MINIMA_AVANCO = 0.30;
    private static final double POTENCIA_MINIMA_RE = 0.35;
    private static final double POTENCIA_MAXIMA_AVANCO = 0.70;
    private static final double POTENCIA_MAXIMA_GIRO = 0.50;
    private static final double KP_AVANCO = 0.030;
    private static final double KP_RE = 0.025;
    private static final double KP_GIRO = 0.057;
    private static final double TEMPO_LIMITE_IDENTIFICACAO_TAG_S = 13.0;
    private static final double TEMPO_TIMEOUT_ALINHAMENTO_S = 8.0;
    private static final double TEMPO_PERDA_TAG_S = 0.75;
    private static final int FRAMES_ALINHADO = 3;
    // IDs oficiais BioBuzz desta aliança: 30, 31, 32, 33, 34, 35, 36, 37.
    // AprilTagClusterDetection é identificado pelo nome do cluster, não por um ID único.
    private static final String ALIANCA_ALVO = "RED";
    private static final int ID_TAG_MINIMO_ALIANCA = 30;
    private static final int ID_TAG_MAXIMO_ALIANCA = 37;
    private static final double ROLL_MAXIMO_CELULA_ESCORAVEL_GRAUS = 90.0;
    private DcMotor motorDir;
    private DcMotor motorEsq;
    private DcMotor motorIntake;
    private DcMotorEx motorShooter;
    private Servo servoAngulacao;
    private Servo servoTrava;
    private GyroController gyro;

    private AprilTagProcessor processor;
    private VisionPortal visionPortal;

    private Estado estado = Estado.NAO_INICIADO;
    private long inicioEstadoNanos;
    private long inicioMovimentoNanos;
    private long inicioResetNanos;
    private long inicioRpmEstavelNanos;
    private long inicioTagPerdidaNanos;
    private long inicioTentativaTiroNanos;

    private int alvoDir;
    private int alvoEsq;
    private int ciclosResetEncoders;
    private int ciclosAlinhado;
    private int ciclosAlimentacao;

    private double rangeAtual = Double.NaN;
    private double bearingAtual = Double.NaN;
    private double velocidadeRealRPM;
    private double erroRPM;
    private double correnteShooter;
    private double rpmAntesTransfer = Double.NaN;
    private double correnteAntesTransfer = Double.NaN;
    private int ciclosConfirmacaoTransfer;
    private double anguloServoCalculado = Double.NaN;
    private double posicaoServoCalculada = Double.NaN;
    private String diagnosticoAngulacao = "Aguardando preset";
    private double ultimoAnguloGiro;
    private double ultimoErroGiro;
    private double ultimaPotenciaGiro;
    private String motivoFalha = "";
    private String nomeClusterAtual = "Nenhuma";
    private boolean rpmEstavel;
    private boolean angulacaoValida;
    private boolean tiroRealizado;
    private boolean tagIdentificadaNoPrazo;

    private enum Estado {
        NAO_INICIADO,
        ALINHANDO,
        AGUARDANDO_SHOOTER,
        ABRINDO_TRAVA,
        ALIMENTANDO,
        PAUSANDO_ENTRE_DISPAROS,
        FECHANDO_TRAVA,
        MOVENDO,
        GIRANDO,
        RESETANDO_ENCODERS,
        MOVENDO_APOS_GIRO,
        FINALIZADO,
        FALHA
    }

    @Override
    public void init() {
        motorDir = hardwareMap.get(DcMotor.class, TeleopRegionalConfig.MOTOR_DIREITO);
        motorEsq = hardwareMap.get(DcMotor.class, TeleopRegionalConfig.MOTOR_ESQUERDO);
        motorIntake = hardwareMap.get(DcMotor.class, TeleopRegionalConfig.MOTOR_INTAKE);
        motorShooter = hardwareMap.get(DcMotorEx.class, TeleopRegionalConfig.MOTOR_SHOOTER);
        servoAngulacao = hardwareMap.get(Servo.class, TeleopRegionalConfig.SERVO_ANGULACAO);
        servoTrava = hardwareMap.get(Servo.class, TeleopRegionalConfig.SERVO_TRAVA);

        motorDir.setDirection(DcMotorSimple.Direction.FORWARD);
        motorEsq.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_ESQUERDO);
        motorIntake.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_INTAKE);
        servoAngulacao.setDirection(Servo.Direction.REVERSE);

        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        motorShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        motorIntake.setPower(0.0);
        motorShooter.setPower(0.0);
        pararDrive();

        gyro = new GyroController(hardwareMap);

        processor = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(processor)
                .build();

        estado = Estado.NAO_INICIADO;
        telemetry.addLine("LeavePark + AprilTag + Shooter pronto");
        telemetry.addLine("Preset B: 3185 RPM | 5 graus | 59.4 in");
        telemetry.addLine("Qualquer cluster em ate 13 s -> alinha, dispara e estaciona");
        telemetry.update();
    }

    @Override
    public void start() {
        gyro.resetYaw();
        gyro.startHeadingHold();
        selecionarPresetB();
        tagIdentificadaNoPrazo = false;
        inicioTentativaTiroNanos = 0L;
        iniciarEstado(Estado.ALINHANDO);
    }

    @Override
    public void loop() {
        atualizarShooter();

        if (tentativaTiroExpirou()) iniciarParkPorTimeoutTiro();

        switch (estado) {
            case ALINHANDO:
                atualizarAlinhamento();
                break;
            case AGUARDANDO_SHOOTER:
                atualizarShooterPronto();
                break;
            case ABRINDO_TRAVA:
                atualizarAberturaTrava();
                break;
            case ALIMENTANDO:
                atualizarAlimentacao();
                break;
            case PAUSANDO_ENTRE_DISPAROS:
                atualizarPausaEntreDisparos();
                break;
            case FECHANDO_TRAVA:
                atualizarFechamentoTrava();
                break;
            case MOVENDO:
            case MOVENDO_APOS_GIRO:
                atualizarMovimento();
                break;
            case GIRANDO:
                atualizarGiro();
                break;
            case RESETANDO_ENCODERS:
                atualizarResetEncoders();
                break;
            default:
                pararDrive();
                break;
        }

        atualizarTelemetria();
    }

    private void selecionarPresetB() {
        angulacaoValida = calcularPosicaoServo(ANGULACAO_B);
        if (angulacaoValida) {
            servoAngulacao.setPosition(posicaoServoCalculada);
        }
        inicioRpmEstavelNanos = 0L;
        rpmEstavel = false;
    }

    private boolean calcularPosicaoServo(double anguloCapuz) {
        angulacaoValida = false;
        anguloServoCalculado = Double.NaN;
        posicaoServoCalculada = Double.NaN;

        if (!Double.isFinite(anguloCapuz)
                || !Double.isFinite(RELACAO_ENGRENAGEM)
                || RELACAO_ENGRENAGEM <= 0.0
                || !Double.isFinite(SENTIDO_ENGRENAGEM)
                || !Double.isFinite(ANGULO_CAPUZ_ZERO)
                || !Double.isFinite(ANGULO_SERVO_MINIMO)
                || !Double.isFinite(ANGULO_SERVO_MAXIMO)
                || ANGULO_SERVO_MAXIMO <= ANGULO_SERVO_MINIMO
                || !Double.isFinite(POSICAO_SERVO_MINIMA)
                || !Double.isFinite(POSICAO_SERVO_MAXIMA)
                || POSICAO_SERVO_MINIMA < 0.0
                || POSICAO_SERVO_MAXIMA > 1.0
                || POSICAO_SERVO_MAXIMA <= POSICAO_SERVO_MINIMA) {
            diagnosticoAngulacao = "Configuracao ou alvo angular invalido";
            return false;
        }

        double variacaoCapuz = anguloCapuz - ANGULO_CAPUZ_ZERO;
        anguloServoCalculado = ANGULO_SERVO_ZERO
                + SENTIDO_ENGRENAGEM * variacaoCapuz / RELACAO_ENGRENAGEM;

        if (!Double.isFinite(anguloServoCalculado)) {
            diagnosticoAngulacao = "Calculo do angulo do servo nao finito";
            return false;
        }

        if (anguloServoCalculado < ANGULO_SERVO_MINIMO
                || anguloServoCalculado > ANGULO_SERVO_MAXIMO) {
            diagnosticoAngulacao = "Alvo fora dos limites angulares do servo";
            return false;
        }

        double proporcao = (anguloServoCalculado - ANGULO_SERVO_MINIMO)
                / (ANGULO_SERVO_MAXIMO - ANGULO_SERVO_MINIMO);
        double posicao = POSICAO_SERVO_MINIMA
                + proporcao * (POSICAO_SERVO_MAXIMA - POSICAO_SERVO_MINIMA);
        if (!Double.isFinite(posicao)) {
            diagnosticoAngulacao = "Posicao normalizada nao finita";
            return false;
        }

        posicaoServoCalculada = Range.clip(
                posicao, POSICAO_SERVO_MINIMA, POSICAO_SERVO_MAXIMA);
        angulacaoValida = true;
        diagnosticoAngulacao = "Alvo valido; comando enviado ao servo";
        return true;
    }

    private void atualizarShooter() {
        if (!shooterDeveFicarLigado()) {
            motorShooter.setVelocity(0.0);
            motorShooter.setPower(0.0);
            velocidadeRealRPM = 0.0;
            erroRPM = 0.0;
            correnteShooter = 0.0;
            rpmEstavel = false;
            return;
        }

        // O comando e reaplicado a cada ciclo para garantir que o capuz
        // permaneça na angulacao do preset B durante toda a preparacao.
        angulacaoValida = calcularPosicaoServo(ANGULACAO_B);
        if (angulacaoValida) {
            servoAngulacao.setPosition(posicaoServoCalculada);
        }

        motorShooter.setVelocity(RPM_B * TICKS_POR_VOLTA_SHOOTER / 60.0);
        velocidadeRealRPM = Math.abs(motorShooter.getVelocity())
                * 60.0 / TICKS_POR_VOLTA_SHOOTER;
        correnteShooter = motorShooter.getCurrent(CurrentUnit.AMPS);
        erroRPM = Math.abs(RPM_B - velocidadeRealRPM);

        if (Double.isFinite(erroRPM) && erroRPM <= TOLERANCIA_RPM) {
            if (inicioRpmEstavelNanos == 0L) {
                inicioRpmEstavelNanos = System.nanoTime();
            }
            rpmEstavel = tempoDesde(inicioRpmEstavelNanos)
                    >= TEMPO_RPM_ESTAVEL_S;
        } else {
            inicioRpmEstavelNanos = 0L;
            rpmEstavel = false;
        }
    }

    private void atualizarAlinhamento() {
        // O prazo de 13 s vale somente para identificar a tag. Depois que
        // ela aparece, o robô ganha o timeout normal de alinhamento.
        if (!tagIdentificadaNoPrazo
                && tempoDesde(inicioEstadoNanos)
                >= TEMPO_LIMITE_IDENTIFICACAO_TAG_S) {
            motivoFalha = "TAG_NAO_IDENTIFICADA_EM_13S";
            iniciarParkSemTiro();
            return;
        }

        if (tagIdentificadaNoPrazo
                && tempoDesde(inicioEstadoNanos)
                >= TEMPO_TIMEOUT_ALINHAMENTO_S) {
            motivoFalha = "TIMEOUT_ALINHAMENTO_SEM_DISPARO";
            iniciarParkSemTiro();
            return;
        }

        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            pararDrive();
            if (inicioTagPerdidaNanos == 0L) inicioTagPerdidaNanos = System.nanoTime();
            if (tempoDesde(inicioTagPerdidaNanos) >= TEMPO_PERDA_TAG_S) {
                ciclosAlinhado = 0;
            }
            return;
        }

        inicioTagPerdidaNanos = 0L;
        if (!tagIdentificadaNoPrazo) {
            // Reinicia o relógio para o alinhamento após a primeira
            // identificação válida dentro dos 13 segundos.
            tagIdentificadaNoPrazo = true;
            inicioEstadoNanos = System.nanoTime();
        }
        rangeAtual = alvo.ftcPose.range;
        bearingAtual = alvo.ftcPose.bearing;

        if (!Double.isFinite(rangeAtual) || !Double.isFinite(bearingAtual)) {
            pararDrive();
            return;
        }

        double erroRange = RANGE_ALVO_B_IN - rangeAtual;
        double erroBearing = bearingAtual;
        boolean rangeOk = Math.abs(erroRange) <= TOLERANCIA_RANGE_IN;
        boolean bearingOk = Math.abs(erroBearing) <= TOLERANCIA_BEARING_GRAUS;

        if (rangeOk && bearingOk) {
            ciclosAlinhado++;
            pararDrive();
            if (ciclosAlinhado >= FRAMES_ALINHADO) {
                inicioTentativaTiroNanos = System.nanoTime();
                iniciarEstado(Estado.AGUARDANDO_SHOOTER);
            }
            return;
        }

        ciclosAlinhado = 0;
        double avanco = calcularAvancoAlinhamento(erroRange);
        double giro = Range.clip(KP_GIRO * erroBearing,
                -POTENCIA_MAXIMA_GIRO, POTENCIA_MAXIMA_GIRO);
        aplicarMistura(avanco, giro);
    }

    private double calcularAvancoAlinhamento(double erroRange) {
        if (Math.abs(erroRange) <= DEADBAND_RANGE_IN) return 0.0;
        boolean recuar = erroRange > 0.0;
        double ganho = recuar ? KP_RE : KP_AVANCO;
        double minimo = recuar ? POTENCIA_MINIMA_RE : POTENCIA_MINIMA_AVANCO;
        double modulo = Math.max(minimo, Math.abs(ganho * erroRange));
        modulo = Range.clip(modulo, 0.0, POTENCIA_MAXIMA_AVANCO);
        return -Math.copySign(modulo, erroRange);
    }

    private AprilTagDetection encontrarMelhorCluster() {
        List<AprilTagDetection> deteccoes = processor.getDetections();
        AprilTagDetection melhor = null;
        double menorRange = Double.POSITIVE_INFINITY;

        for (AprilTagDetection deteccao : deteccoes) {
            if (!(deteccao instanceof AprilTagClusterDetection)
                    || deteccao.ftcPose == null) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) deteccao;
            if (cluster.metadata == null || cluster.metadata.name == null) continue;
            String nomeCluster = cluster.metadata.name.trim().toUpperCase(Locale.US);
            if (!nomeCluster.startsWith(ALIANCA_ALVO)) continue;
            if (!Double.isFinite(deteccao.ftcPose.range)
                    || !Double.isFinite(deteccao.ftcPose.roll)
                    || Math.abs(deteccao.ftcPose.roll)
                    >= ROLL_MAXIMO_CELULA_ESCORAVEL_GRAUS) continue;
            if (deteccao.ftcPose.range < menorRange) {
                menorRange = deteccao.ftcPose.range;
                melhor = deteccao;
                nomeClusterAtual = cluster.metadata == null
                        ? "Cluster sem metadata"
                        : cluster.metadata.name == null
                          ? "Cluster sem nome"
                          : cluster.metadata.name;
            }
        }
        return melhor;
    }

    private void atualizarShooterPronto() {
        pararDrive();
        boolean anguloAssentado = tempoDesde(inicioEstadoNanos)
                >= TEMPO_ASSENTAMENTO_ANGULACAO_S;
        if (rpmEstavel && angulacaoValida && anguloAssentado) {
            servoTrava.setPosition(POSICAO_TRAVA_ABERTA);
            iniciarEstado(Estado.ABRINDO_TRAVA);
        }
    }

    private void atualizarAberturaTrava() {
        pararDrive();
        // Mantem o intake/transfer parado enquanto a trava termina de abrir.
        motorIntake.setPower(0.0);
        if (tempoDesde(inicioEstadoNanos) >= TEMPO_ABERTURA_TRAVA_S) {
            // Registra a condição sem carga antes de liberar um pólens.
            rpmAntesTransfer = velocidadeRealRPM;
            correnteAntesTransfer = correnteShooter;
            ciclosConfirmacaoTransfer = 0;
            motorIntake.setPower(TeleopRegionalConfig.INTAKE_POTENCIA);
            iniciarEstado(Estado.ALIMENTANDO);
        }
    }

    private void atualizarAlimentacao() {
        pararDrive();
        // Igual ao TeleOp: intake liberado somente com a trava aberta.
        motorIntake.setPower(TeleopRegionalConfig.INTAKE_POTENCIA);

        double tempoTransfer = tempoDesde(inicioEstadoNanos);
        boolean quedaRpm = Double.isFinite(rpmAntesTransfer)
                && Double.isFinite(velocidadeRealRPM)
                && rpmAntesTransfer - velocidadeRealRPM >= QUEDA_RPM_TRANSFER;
        boolean aumentoCorrente = Double.isFinite(correnteAntesTransfer)
                && correnteAntesTransfer > 0.1
                && Double.isFinite(correnteShooter)
                && correnteShooter - correnteAntesTransfer
                >= AUMENTO_CORRENTE_TRANSFER_A;
        if (quedaRpm || aumentoCorrente) ciclosConfirmacaoTransfer++;
        else ciclosConfirmacaoTransfer = 0;

        boolean confirmado = ciclosConfirmacaoTransfer >= CICLOS_CONFIRMAR_TRANSFER;
        boolean ultimoTransfer = ciclosAlimentacao >= QUANTIDADE_POLENS - 1;
        double tempoMinimoTransfer = ultimoTransfer
                ? TEMPO_MINIMO_TRANSFER_ULTIMO_S
                : TEMPO_MINIMO_TRANSFER_S;
        boolean minimo = tempoTransfer >= tempoMinimoTransfer;
        boolean maximo = tempoTransfer >= TEMPO_MAXIMO_TRANSFER_S;
        if (minimo && (confirmado || maximo)) {
            motorIntake.setPower(0.0);
            ciclosAlimentacao++;
            tiroRealizado = ciclosAlimentacao >= QUANTIDADE_POLENS;
            rpmAntesTransfer = Double.NaN;
            correnteAntesTransfer = Double.NaN;
            ciclosConfirmacaoTransfer = 0;
            servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
            iniciarEstado(Estado.FECHANDO_TRAVA);
        }
    }

    private boolean tentativaTiroExpirou() {
        if (inicioTentativaTiroNanos == 0L || !estadoDuranteTentativaTiro()) return false;
        return tempoDesde(inicioTentativaTiroNanos) >= TEMPO_MAXIMO_TENTATIVA_TIRO_S;
    }

    private boolean estadoDuranteTentativaTiro() {
        return estado == Estado.AGUARDANDO_SHOOTER
                || estado == Estado.ABRINDO_TRAVA
                || estado == Estado.ALIMENTANDO
                || estado == Estado.PAUSANDO_ENTRE_DISPAROS
                || estado == Estado.FECHANDO_TRAVA;
    }

    private void iniciarParkPorTimeoutTiro() {
        motivoFalha = "TEMPO_TIRO_ESGOTADO_LEAVE_PARK";
        inicioTentativaTiroNanos = 0L;
        ciclosAlimentacao = 0;
        tiroRealizado = false;
        servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        motorIntake.setPower(0.0);
        iniciarLeavePark();
    }

    private void atualizarPausaEntreDisparos() {
        pararDrive();
        motorIntake.setPower(0.0);

        double tempoPausa = tempoDesde(inicioEstadoNanos);
        // Após o terceiro pólens, concede recuperação adicional antes do quarto.
        double pausaMinima = ciclosAlimentacao >= QUANTIDADE_POLENS - 1
                ? TEMPO_MINIMO_ANTES_ULTIMO_DISPARO_S
                : TEMPO_MINIMO_ENTRE_DISPAROS_S;
        boolean intervaloMinimoCumprido = tempoPausa >= pausaMinima;
        boolean rpmRecuperado = rpmEstavel;
        boolean limiteRecuperacaoAtingido = tempoPausa
                >= TEMPO_MAXIMO_RECUPERACAO_RPM_S;

        if (intervaloMinimoCumprido && rpmRecuperado) {
            // Reabre após a pausa reduzida somente quando o shooter voltou ao RPM ideal.
            servoTrava.setPosition(POSICAO_TRAVA_ABERTA);
            iniciarEstado(Estado.ABRINDO_TRAVA);
        }
    }

    private void atualizarFechamentoTrava() {
        pararDrive();
        // Intake bloqueado durante o fechamento, como no TeleOp.
        motorIntake.setPower(0.0);
        if (tempoDesde(inicioEstadoNanos) >= TEMPO_FECHAMENTO_TRAVA_S) {
            if (tiroRealizado) iniciarLeavePark();
            else iniciarEstado(Estado.PAUSANDO_ENTRE_DISPAROS);
        }
    }

    private void iniciarParkSemTiro() {
        servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        motorIntake.setPower(0.0);
        iniciarLeavePark();
    }

    private void iniciarLeavePark() {
        // O tiro terminou (ou foi pulado). O shooter nao deve continuar
        // acelerado durante nenhuma etapa do LeavePark.
        motorShooter.setVelocity(0.0);
        motorShooter.setPower(0.0);
        inicioTentativaTiroNanos = 0L;
        // Mantem o intake ativo durante as retas do LeavePark.
        motorIntake.setPower(TeleopRegionalConfig.INTAKE_POTENCIA);
        servoTrava.setPosition(POSICAO_TRAVA_FECHADA);

        alvoDir = calcularTicks(DISTANCIA_LEAVE_PARK_CM);
        alvoEsq = calcularTicks(DISTANCIA_LEAVE_PARK_CM);
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        inicioMovimentoNanos = System.nanoTime();
        iniciarEstado(Estado.MOVENDO);
    }

    private void atualizarMovimento() {
        // Reaplica a potencia a cada ciclo para manter o intake ativo
        // durante o primeiro e o segundo deslocamento para o park.
        motorIntake.setPower(TeleopRegionalConfig.INTAKE_POTENCIA);

        if (chegouAoAlvo(motorDir, alvoDir)
                && chegouAoAlvo(motorEsq, alvoEsq)) {
            if (estado == Estado.MOVENDO) iniciarGiroDireita();
            else finalizarComSucesso();
            return;
        }

        if (tempoDesde(inicioMovimentoNanos) >= TIMEOUT_MOVIMENTO_S) {
            falhar("TIMEOUT_DESLOCAMENTO");
            return;
        }

        aplicarMistura(POTENCIA_LEAVE_PARK, 0.0);
    }

    private void iniciarGiroDireita() {
        pararDrive();
        gyro.startTurn(ANGULO_GIRO_DIREITA_GRAUS, TIMEOUT_GIRO_S);
        inicioMovimentoNanos = System.nanoTime();
        iniciarEstado(Estado.GIRANDO);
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
            falhar("TIMEOUT_GIRO");
            return;
        }
        if (resultado.status == GyroController.TurnStatus.IMU_LOST) {
            falhar("IMU_LOST");
            return;
        }

        aplicarMistura(0.0, Range.clip(resultado.turnPower, -1.0, 1.0));
    }

    private void iniciarSegundoAvanco() {
        pararDrive();
        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        ciclosResetEncoders = 0;
        inicioResetNanos = System.nanoTime();
        iniciarEstado(Estado.RESETANDO_ENCODERS);
    }

    private void atualizarResetEncoders() {
        pararDrive();
        boolean zerados = Math.abs(motorDir.getCurrentPosition()) <= TOLERANCIA_RESET_TICKS
                && Math.abs(motorEsq.getCurrentPosition()) <= TOLERANCIA_RESET_TICKS;
        ciclosResetEncoders = zerados ? ciclosResetEncoders + 1 : 0;

        if (ciclosResetEncoders >= CICLOS_RESET_ESTAVEL) {
            motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            gyro.resetYaw();
            gyro.startHeadingHold();
            alvoDir = calcularTicks(DISTANCIA_SEGUNDO_AVANCO_CM);
            alvoEsq = calcularTicks(DISTANCIA_SEGUNDO_AVANCO_CM);
            inicioMovimentoNanos = System.nanoTime();
            iniciarEstado(Estado.MOVENDO_APOS_GIRO);
            return;
        }

        if (tempoDesde(inicioResetNanos) >= TIMEOUT_RESET_ENCODERS_S) {
            falhar("RESET_ENCODERS_NAO_CONFIRMADO");
        }
    }

    private void finalizarComSucesso() {
        pararDrive();
        motorIntake.setPower(0.0);
        motorShooter.setVelocity(0.0);
        motorShooter.setPower(0.0);
        estado = Estado.FINALIZADO;
    }

    private void aplicarMistura(double avanco, double giro) {
        if (!Double.isFinite(avanco)) avanco = 0.0;
        if (!Double.isFinite(giro)) giro = 0.0;
        double esquerda = Range.clip(avanco + giro, -1.0, 1.0);
        double direita = Range.clip(avanco - giro, -1.0, 1.0);
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private void pararDrive() {
        if (motorEsq != null) motorEsq.setPower(0.0);
        if (motorDir != null) motorDir.setPower(0.0);
    }

    private boolean chegouAoAlvo(DcMotor motor, int alvo) {
        return Math.abs(motor.getCurrentPosition()) >= alvo - TOLERANCIA_TICKS;
    }

    private int calcularTicks(double distanciaCm) {
        return (int) Math.round(distanciaCm
                / TeleopRegionalConfig.DRIVE_CIRCUNFERENCIA_RODA_CM
                * TeleopRegionalConfig.DRIVE_TICKS_POR_VOLTA);
    }

    private void iniciarEstado(Estado novoEstado) {
        estado = novoEstado;
        inicioEstadoNanos = System.nanoTime();
    }

    private void falhar(String motivo) {
        motivoFalha = motivo;
        estado = Estado.FALHA;
        pararDrive();
        motorIntake.setPower(0.0);
        motorShooter.setVelocity(0.0);
    }

    private boolean shooterDeveFicarLigado() {
        return estado == Estado.ALINHANDO
                || estado == Estado.AGUARDANDO_SHOOTER
                || estado == Estado.ABRINDO_TRAVA
                || estado == Estado.ALIMENTANDO
                || estado == Estado.PAUSANDO_ENTRE_DISPAROS;
    }

    private double tempoDesde(long inicioNanos) {
        return (System.nanoTime() - inicioNanos) / 1_000_000_000.0;
    }

    private void atualizarTelemetria() {
        telemetry.addData("Estado", estado);
        telemetry.addData("Tag identificada no prazo", tagIdentificadaNoPrazo);
        telemetry.addData("Cluster atual", nomeClusterAtual);
        telemetry.addData("Tiro realizado", tiroRealizado);
        telemetry.addData("Shooter alvo/real RPM", "%.0f / %.0f", RPM_B, velocidadeRealRPM);
        telemetry.addData("Erro RPM", "%.0f | estavel=%s", erroRPM, rpmEstavel);
        telemetry.addData("Corrente shooter", "%.2f A", correnteShooter);
        telemetry.addData("Corrente antes transfer", "%.2f A", correnteAntesTransfer);
        telemetry.addData("RPM antes transfer", "%.0f", rpmAntesTransfer);
        telemetry.addData("Confirmacao transfer", "%d/%d",
                ciclosConfirmacaoTransfer, CICLOS_CONFIRMAR_TRANSFER);
        telemetry.addData("Angulacao valida", angulacaoValida);
        telemetry.addData("Range/Bearing", "%.1f in / %.1f graus", rangeAtual, bearingAtual);
        telemetry.addData("Posicoes encoder", "E %d | D %d",
                motorEsq == null ? 0 : motorEsq.getCurrentPosition(),
                motorDir == null ? 0 : motorDir.getCurrentPosition());
        telemetry.addData("Potencias drive", "E %.2f | D %.2f",
                motorEsq == null ? 0.0 : motorEsq.getPower(),
                motorDir == null ? 0.0 : motorDir.getPower());
        telemetry.addData("Potencia intake", motorIntake == null ? 0.0 : motorIntake.getPower());
        if (estado == Estado.FALHA) telemetry.addData("Motivo falha", motivoFalha);
        if (estado == Estado.GIRANDO) {
            telemetry.addData("Giro", "angulo %.1f | erro %.1f | potencia %.2f",
                    ultimoAnguloGiro, ultimoErroGiro, ultimaPotenciaGiro);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        pararDrive();
        if (motorIntake != null) motorIntake.setPower(0.0);
        if (motorShooter != null) {
            motorShooter.setVelocity(0.0);
            motorShooter.setPower(0.0);
        }
        if (servoTrava != null) servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        if (visionPortal != null) visionPortal.close();
    }
}
