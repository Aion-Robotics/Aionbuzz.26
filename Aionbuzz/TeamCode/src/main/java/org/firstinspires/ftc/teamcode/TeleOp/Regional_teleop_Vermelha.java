package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Repository.FlorControler;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "Teleop Regional - Alianca Vermelha")
public class Regional_teleop_Vermelha extends OpMode {

    // =============================================================
    // HARDWARE DO DRIVE, INTAKE, SHOOTER, TRAVA E FLOR
    // =============================================================

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private DcMotor motorIntake;
    private DcMotorEx motorShooter;
    private Servo servoAngulacao;
    private Servo servoTrava;

    private final FlorControler florController = new FlorControler();

    // =============================================================
    // SHOOTER V2 — CONSTANTES ORIGINAIS
    // =============================================================

    // Confirmar no manual/configuracao do motor quantos ticks por volta
    // correspondem ao eixo lido pelo encoder.
    public static final double TICKS_POR_VOLTA = 28.0;
    public static final double TOLERANCIA_RPM = 85.0;
    public static final double TEMPO_ESTAVEL_SEGUNDOS = 0.25;

    // Presets mantidos da classe ShooterV2 original.
    public static final double RPM_B = 3170.35775;
    public static final double ANGULACAO_B = 65;
    public static final double DISTANCIA_B = 110.0;

    public static final double RPM_X = 3118.35775;
    public static final double ANGULACAO_X = 90;
    public static final double DISTANCIA_X = 100.0;

    public double rpmAlvo = 0.0;
    public double anguloAlvo = 0.0;
    public double distanciaAlvo = 0.0;
    public String presetAtual = "Nenhum";
    public boolean presetSelecionado = false;

    // Calibracao do capuz/servo mantida da classe ShooterV2 original.
    private static final double DENTES_SERVO = 19.0;
    private static final double DENTES_CAPUZ = 16.0;
    private static final double RELACAO_ENGRENAGEM =
            DENTES_SERVO / DENTES_CAPUZ;
    private static final double SENTIDO_ENGRENAGEM = 1.0;
    private static final double ANGULO_CAPUZ_ZERO = 0.0;
    private static final double ANGULO_SERVO_ZERO = 165.0;
    private static final double ANGULO_SERVO_MINIMO = 0.0;
    private static final double ANGULO_SERVO_MAXIMO = 300.0;
    private static final double POSICAO_MINIMA = 0.10;
    private static final double POSICAO_MAXIMA = 0.99;

    // Trava física, com valores da classe ShooterV2 original.
    private static final double POSICAO_TRAVA_FECHADA = 0.96;
    private static final double POSICAO_TRAVA_ABERTA = 0.82;

    // =============================================================
    // ESTADOS SHOOTER V2 E INTERTRAVAMENTO DO INTAKE
    // =============================================================

    private double velocidadeRealRPM = 0.0;
    private double erroRPM = 0.0;
    private double anguloServoCalculado = Double.NaN;
    private double posicaoServoCalculada = Double.NaN;
    private boolean velocidadeAtingida = false;
    private boolean anguloValido = false;
    private String diagnosticoAngulacao = "Aguardando preset";
    private long inicioEstabilidadeNs = 0L;

    // Estes tempos pertencem ao intertravamento integrado; não mudam
    // calcularPosicaoServo() nem controlarAngulacao() do ShooterV2.
    private static final long TEMPO_ASSENTAMENTO_ANGULACAO_NS = 550_000_000L;
    private static final long TEMPO_ABERTURA_TRAVA_NS = 350_000_000L;
    private static final long TEMPO_FECHAMENTO_TRAVA_NS = 250_000_000L;
    private long inicioPosicionamentoAngulacaoNs = 0L;
    private long inicioAberturaTravaNs = 0L;
    private long inicioFechamentoTravaNs = 0L;
    private boolean travaAberta = false;
    private boolean travaComandadaAberta = false;
    private boolean alimentacaoSolicitada = false;
    private boolean alimentacaoLiberada = false;
    private boolean intakeInibidoPelaTrava = true;
    private boolean shooterPronto = false;

    // =============================================================
    // ALIGN E5 — VISÃO E ALINHAMENTO APRILTAG
    // =============================================================

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;
    private static final double RANGE_SHOOTER_B_IN = 52.0;
    private static final double RANGE_SHOOTER_X_IN = 50.5;
    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double DEADBAND_RANGE_IN = 1.0;
    private static final double ALFA_FILTRO_RANGE = 0.35;
    private static final double TOLERANCIA_BEARING_GRAUS = 1.0;
    private static final double REATIVACAO_BEARING_GRAUS = 1.20;
    private static final double BEARING_MAXIMO_GRAUS = 8.0;
    private static final int JANELA_MEDIA_BEARING = 5;
    private static final double SINAL_GIRO = 1.0;
    private static final double INTERVALO_CONTROLE_S = 0.08;
    private static final double KP_AVANCO = 0.030;
    private static final double KD_AVANCO = 0.003;
    private static final double KP_RE = 0.025;
    private static final double KD_RE = 0.0027;
    private static final double KP_GIRO = 0.057;
    private static final double KD_GIRO = 0.0025;
    private static final double POTENCIA_MINIMA_AVANCO = 0.30;
    private static final double POTENCIA_MINIMA_RE = 0.35;
    private static final double POTENCIA_MAXIMA_AVANCO = 0.70;
    private static final double POTENCIA_MAXIMA_GIRO = 0.50;
    private static final double POTENCIA_MINIMA_GIRO_CONTINUO = 0.14;
    private static final double POTENCIA_MAXIMA_RETENCAO_GIRO = 0.14;
    private static final double ERRO_GIRO_PERFIL_MEDIO_GRAUS = 4.0;
    private static final double ERRO_GIRO_PERFIL_FINAL_GRAUS = 1.5;
    private static final double POTENCIA_MANUAL = 0.50;
    // O piloto normalmente leva o stick ao maximo para assumir o controle.
    // O valor 0.80 tolera pequena variacao do analógico sem sair antes disso.
    private static final double LIMIAR_SAIDA_ALINHAMENTO = 0.80;
    private static final double RAMPA_POR_S = 5.5;
    private static final double RAMPA_GIRO_SUBIDA_POR_S = 8.0;
    private static final double RAMPA_GIRO_DESCIDA_POR_S = 3.5;
    private static final double TEMPO_TRANSICAO_ALVO_S = 0.25;
    private static final double POTENCIA_INICIAL_TRANSICAO = 0.24;
    private static final double TEMPO_JANELA_GIRO_S = 0.09;
    private static final double TEMPO_TIMEOUT_S = 8.0;
    private static final double TEMPO_PERDA_TOLERADA_S = 0.35;
    private static final int FRAMES_REAQUISICAO = 2;
    private static final int FRAMES_CONFIRMACAO_BEARING = 2;

    private enum EstadoAlinhamento { MANUAL, PROCURANDO_ALVO, CENTRALIZANDO,
        DESLOCANDO, ALINHADO, FALHA }

    // IDs oficiais da aliança vermelha: 30-33 (Red Scoring) e 34-37 (Red Audience).
    private static final String ALIANCA_ALVO = "red";

    private AprilTagProcessor processor;
    private VisionPortal visionPortal;
    private final ElapsedTime cronometroAutomatico = new ElapsedTime();
    private final ElapsedTime cronometroPerda = new ElapsedTime();
    private final ElapsedTime cronometroControle = new ElapsedTime();
    private final ElapsedTime cronometroRampa = new ElapsedTime();
    private final ElapsedTime cronometroTransicao = new ElapsedTime();
    private final ElapsedTime cronometroJanelaGiro = new ElapsedTime();
    private EstadoAlinhamento estadoAlinhamento = EstadoAlinhamento.MANUAL;
    private boolean ultimoA = false, ultimoB = false, ultimoX = false;
    private double rangeAlvoAtual = RANGE_SHOOTER_B_IN;
    private String shooterAtual = "B";
    private double rangeFiltrado = Double.NaN;
    private double comandoAvancoAtual, comandoGiroAtual;
    private double comandoAvancoAlvo, comandoGiroAlvo;
    private double erroRangeAnterior, erroBearingAnterior, bearingFiltrado;
    private boolean bearingValido, transicaoAtiva, bearingConfirmado;
    private boolean retencaoGiroAtiva;
    private int indiceBearing, framesAlvoValido, ciclosBearingDentro;
    private final double[] historicoBearing = new double[JANELA_MEDIA_BEARING];

    // =============================================================
    // INICIALIZAÇÃO
    // =============================================================

    @Override
    public void init() {
        motorDir = hardwareMap.get(
                DcMotor.class, TeleopRegionalConfig.MOTOR_DIREITO);
        motorEsq = hardwareMap.get(
                DcMotor.class, TeleopRegionalConfig.MOTOR_ESQUERDO);
        motorIntake = hardwareMap.get(
                DcMotor.class, TeleopRegionalConfig.MOTOR_INTAKE);

        motorShooter = hardwareMap.get(
                DcMotorEx.class, TeleopRegionalConfig.MOTOR_SHOOTER);
        servoAngulacao = hardwareMap.get(
                Servo.class, TeleopRegionalConfig.SERVO_ANGULACAO);
        servoTrava = hardwareMap.get(
                Servo.class, TeleopRegionalConfig.SERVO_TRAVA);

        servoAngulacao.setDirection(Servo.Direction.REVERSE);
        motorIntake.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_INTAKE);
        motorEsq.setDirection(TeleopRegionalConfig.DIRECAO_MOTOR_ESQUERDO);

        // Configuracao de motor/direcao do Shooter preservada do ShooterV2.

        motorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        motorShooter.setPower(0.0);

        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorIntake.setPower(0.0);

        servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        inicioFechamentoTravaNs = System.nanoTime();
        intakeInibidoPelaTrava = true;

        florController.init(hardwareMap);

        processor = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(processor)
                .build();
        resetarControleAlinhamento();

        telemetry.addLine("TeleOp Regional Aion + AlignE5");
        telemetry.addLine("B/X: inicia alinhamento e shooter simultaneamente");
        telemetry.addLine("Gamepad 1: drive, Intake RB, alimentação RT, flor Y");
        telemetry.addLine("Servo de angulação não recebe comando até selecionar B ou X");
        telemetry.update();
    }

    // =============================================================
    // LOOP PRINCIPAL
    // =============================================================

    @Override
    public void loop() {
        processarBotoesAlinhamento();
        if (estadoAlinhamento == EstadoAlinhamento.MANUAL
                || estadoAlinhamento == EstadoAlinhamento.FALHA) {
            atualizarRangeSeTagVisivel();
        }
        if (estadoAlinhamento == EstadoAlinhamento.MANUAL) {
            controlarDriveTrain();
        } else if (estadoAlinhamento == EstadoAlinhamento.FALHA) {
            pararDrive();
        } else {
            executarAlinhamentoAutomatico();
        }
        florController.update(gamepad1);

        controlarShooter();
        controlarAngulacao();

        boolean anguloAssentado = inicioPosicionamentoAngulacaoNs != 0L
                && System.nanoTime() - inicioPosicionamentoAngulacaoNs
                >= TEMPO_ASSENTAMENTO_ANGULACAO_NS;
        shooterPronto = presetSelecionado
                && rpmAlvo > 0.0
                && velocidadeAtingida
                && anguloValido
                && anguloAssentado;

        controlarTravaEAlimentacao();
        controlarIntake();
        adicionarTelemetria(anguloAssentado);
        telemetry.update();
    }

    // =============================================================
    // CONTROLE ALIGN E5
    // =============================================================

    private void processarBotoesAlinhamento() {
        // Qualquer comando intencional em um dos dois eixos do drivetrain
        // devolve o controle ao piloto antes do controle automatico.
        boolean pilotoComandouDrive =
                Math.abs(gamepad1.left_stick_x) >= LIMIAR_SAIDA_ALINHAMENTO
                        || Math.abs(gamepad1.left_stick_y) >= LIMIAR_SAIDA_ALINHAMENTO;
        if (estadoAlinhamento != EstadoAlinhamento.MANUAL && pilotoComandouDrive) {
            estadoAlinhamento = EstadoAlinhamento.MANUAL;
            resetarControleAlinhamento();
        }

        if (gamepad1.a && !ultimoA && estadoAlinhamento != EstadoAlinhamento.MANUAL) {
            estadoAlinhamento = EstadoAlinhamento.MANUAL;
            resetarControleAlinhamento();
        }

        // O primeiro pressionamento inicia o alinhamento apenas uma vez.
        // A prioridade de X sobre B é mantida quando ambos são pressionados.
        if (gamepad1.x && !ultimoX) {
            inicioPosicionamentoAngulacaoNs = System.nanoTime();
            rangeAlvoAtual = RANGE_SHOOTER_X_IN;
            shooterAtual = "X";
            selecionarPresetX();
            iniciarAlinhamentoAutomatico();
        } else if (gamepad1.b && !ultimoB) {
            inicioPosicionamentoAngulacaoNs = System.nanoTime();
            rangeAlvoAtual = RANGE_SHOOTER_B_IN;
            shooterAtual = "B";
            selecionarPresetB();
            iniciarAlinhamentoAutomatico();
        }

        // Hold-to-run do shooter: soltar B/X para o motor, mas não toca
        // no estado do alinhamento automático já iniciado.
        if (gamepad1.x) {
            if (!presetSelecionado || !"X".equals(presetAtual)) {
                inicioPosicionamentoAngulacaoNs = System.nanoTime();
                selecionarPresetX();
            }
        } else if (gamepad1.b) {
            if (!presetSelecionado || !"B".equals(presetAtual)) {
                inicioPosicionamentoAngulacaoNs = System.nanoTime();
                selecionarPresetB();
            }
        } else {
            rpmAlvo = 0.0;
            inicioEstabilidadeNs = 0L;
            velocidadeAtingida = false;
        }

        ultimoA = gamepad1.a;
        ultimoB = gamepad1.b;
        ultimoX = gamepad1.x;
    }

    private void iniciarAlinhamentoAutomatico() {
        estadoAlinhamento = EstadoAlinhamento.PROCURANDO_ALVO;
        framesAlvoValido = 0;
        comandoAvancoAlvo = 0.0;
        comandoGiroAlvo = 0.0;
        erroRangeAnterior = 0.0;
        erroBearingAnterior = 0.0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        transicaoAtiva = true;
        cronometroAutomatico.reset();
        cronometroPerda.reset();
        cronometroControle.reset();
        cronometroRampa.reset();
        cronometroTransicao.reset();
        resetarLeituraAlinhamento();
        pararDrive();
    }

    private void executarAlinhamentoAutomatico() {
        if (cronometroAutomatico.seconds() >= TEMPO_TIMEOUT_S) {
            estadoAlinhamento = EstadoAlinhamento.FALHA;
            pararDrive();
            return;
        }
        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            tratarPerdaAlinhamento();
            return;
        }
        cronometroPerda.reset();
        framesAlvoValido++;
        if (framesAlvoValido < FRAMES_REAQUISICAO) {
            pararDrive();
            return;
        }
        atualizarLeituraAlinhamento(alvo.ftcPose.range, alvo.ftcPose.bearing);
        if (cronometroControle.seconds() < INTERVALO_CONTROLE_S) {
            aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
            return;
        }
        double erroRange = rangeAlvoAtual - rangeFiltrado;
        double erroBearing = bearingFiltrado;
        boolean rangeOk = Math.abs(erroRange) <= TOLERANCIA_RANGE_IN;
        boolean bearingFora = Math.abs(erroBearing) > BEARING_MAXIMO_GRAUS;
        boolean bearingOk = bearingConfirmado
                && Math.abs(erroBearing) <= REATIVACAO_BEARING_GRAUS;
        comandoGiroAlvo = calcularGiroContinuo(erroBearing);
        comandoAvancoAlvo = rangeOk || bearingFora ? 0.0 : calcularAvanco(erroRange);
        if (bearingFora) {
            estadoAlinhamento = EstadoAlinhamento.CENTRALIZANDO;
        } else if (rangeOk && bearingOk) {
            estadoAlinhamento = EstadoAlinhamento.ALINHADO;
            comandoAvancoAlvo = 0.0;
            comandoGiroAlvo = 0.0;
        } else {
            estadoAlinhamento = EstadoAlinhamento.DESLOCANDO;
        }
        cronometroControle.reset();
        aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
    }

    private void atualizarRangeSeTagVisivel() {
        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) return;
        if (Double.isNaN(rangeFiltrado)) rangeFiltrado = alvo.ftcPose.range;
        else rangeFiltrado += ALFA_FILTRO_RANGE
                * (alvo.ftcPose.range - rangeFiltrado);
    }

    private void atualizarLeituraAlinhamento(double range, double bearing) {
        if (Double.isNaN(rangeFiltrado)) rangeFiltrado = range;
        else rangeFiltrado += ALFA_FILTRO_RANGE * (range - rangeFiltrado);
        if (!bearingValido) {
            for (int i = 0; i < JANELA_MEDIA_BEARING; i++) historicoBearing[i] = bearing;
            bearingValido = true;
        }
        historicoBearing[indiceBearing] = bearing;
        indiceBearing = (indiceBearing + 1) % JANELA_MEDIA_BEARING;
        double soma = 0.0;
        for (double valor : historicoBearing) soma += valor;
        bearingFiltrado = soma / JANELA_MEDIA_BEARING;
    }

    private double calcularAvanco(double erro) {
        if (Math.abs(erro) <= DEADBAND_RANGE_IN) {
            erroRangeAnterior = 0.0;
            return 0.0;
        }
        double dt = Math.max(0.01, cronometroControle.seconds());
        double derivada = (erro - erroRangeAnterior) / dt;
        erroRangeAnterior = erro;
        boolean recuar = erro > 0.0;
        double saida = (recuar ? KP_RE : KP_AVANCO) * erro
                + (recuar ? KD_RE : KD_AVANCO) * derivada;
        double minimo = recuar ? POTENCIA_MINIMA_RE : POTENCIA_MINIMA_AVANCO;
        double modulo = Range.clip(Math.max(minimo, Math.abs(saida)), 0.0, POTENCIA_MAXIMA_AVANCO);
        if (transicaoAtiva) modulo = limitarTransicao(modulo);
        return -Math.copySign(modulo, erro);
    }

    private double calcularGiroContinuo(double erro) {
        double moduloErro = Math.abs(erro);
        if (moduloErro <= TOLERANCIA_BEARING_GRAUS) {
            if (ciclosBearingDentro == 0) {
                cronometroJanelaGiro.reset();
                retencaoGiroAtiva = true;
            }
            ciclosBearingDentro++;
        } else if (moduloErro > REATIVACAO_BEARING_GRAUS) {
            ciclosBearingDentro = 0;
            bearingConfirmado = false;
            retencaoGiroAtiva = false;
        }
        if (retencaoGiroAtiva && cronometroJanelaGiro.seconds() < TEMPO_JANELA_GIRO_S) {
            erroBearingAnterior = erro;
            double progresso = Range.clip(cronometroJanelaGiro.seconds() / TEMPO_JANELA_GIRO_S, 0.0, 1.0);
            double limite = POTENCIA_MAXIMA_RETENCAO_GIRO * (1.0 - progresso);
            return Range.clip(comandoGiroAlvo, -limite, limite);
        }
        if (retencaoGiroAtiva) {
            retencaoGiroAtiva = false;
            if (ciclosBearingDentro >= FRAMES_CONFIRMACAO_BEARING) bearingConfirmado = true;
        }
        if (bearingConfirmado && moduloErro <= REATIVACAO_BEARING_GRAUS) return 0.0;
        double dt = Math.max(0.01, cronometroControle.seconds());
        double derivada = (erro - erroBearingAnterior) / dt;
        erroBearingAnterior = erro;
        double saida = KP_GIRO * erro + KD_GIRO * derivada;
        double minimo = moduloErro > ERRO_GIRO_PERFIL_MEDIO_GRAUS ? 0.24
                : moduloErro > ERRO_GIRO_PERFIL_FINAL_GRAUS ? 0.20 : POTENCIA_MINIMA_GIRO_CONTINUO;
        return SINAL_GIRO * Math.copySign(Range.clip(Math.max(Math.abs(saida), minimo), 0.0, POTENCIA_MAXIMA_GIRO), erro);
    }

    private double limitarTransicao(double modulo) {
        double tempo = cronometroTransicao.seconds();
        if (tempo >= TEMPO_TRANSICAO_ALVO_S) { transicaoAtiva = false; return modulo; }
        double limite = POTENCIA_INICIAL_TRANSICAO
                + (POTENCIA_MAXIMA_AVANCO + -POTENCIA_INICIAL_TRANSICAO)
                * (tempo / TEMPO_TRANSICAO_ALVO_S);
        return Math.min(modulo, limite);
    }

    private void aplicarMisturaSuave(double avanco, double giro) {
        double dt = Math.max(0.01, cronometroRampa.seconds());
        cronometroRampa.reset();
        comandoAvancoAtual = aproximar(comandoAvancoAtual, avanco, RAMPA_POR_S * dt);
        boolean reduzindo = Math.abs(giro) < Math.abs(comandoGiroAtual)
                || (Math.signum(giro) != Math.signum(comandoGiroAtual) && Math.abs(comandoGiroAtual) > 0.001);
        double passo = (reduzindo ? RAMPA_GIRO_DESCIDA_POR_S : RAMPA_GIRO_SUBIDA_POR_S) * dt;
        comandoGiroAtual = aproximar(comandoGiroAtual, giro, passo);
        double esquerda = Range.clip(comandoAvancoAtual + comandoGiroAtual, -1.0, 1.0);
        double direita = Range.clip(comandoAvancoAtual - comandoGiroAtual, -1.0, 1.0);
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private double aproximar(double atual, double alvo, double passo) {
        double diferenca = alvo - atual;
        return Math.abs(diferenca) <= passo ? alvo : atual + Math.copySign(passo, diferenca);
    }

    private void tratarPerdaAlinhamento() {
        pararDrive();
        framesAlvoValido = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        estadoAlinhamento = cronometroPerda.seconds() >= TEMPO_PERDA_TOLERADA_S
                ? EstadoAlinhamento.FALHA : EstadoAlinhamento.PROCURANDO_ALVO;
    }

    /**
     * Aceita somente os clusters oficiais da alianca desta versao.
     * BIOBUZZ usa quatro clusters: Red Scoring, Red Audience,
     * Blue Scoring e Blue Audience.
     */
    private boolean clusterPertenceAAlianca(AprilTagClusterDetection cluster) {
        if (cluster == null || cluster.metadata == null
                || cluster.metadata.name == null) {
            return false;
        }
        return cluster.metadata.name.toLowerCase().contains(ALIANCA_ALVO);
    }

    private AprilTagDetection encontrarMelhorCluster() {
        List<AprilTagDetection> deteccoes = processor.getDetections();
        AprilTagDetection melhor = null;
        double menorRange = Double.POSITIVE_INFINITY;
        for (AprilTagDetection deteccao : deteccoes) {
            if (!(deteccao instanceof AprilTagClusterDetection) || deteccao.ftcPose == null) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) deteccao;
            if (!clusterPertenceAAlianca(cluster)
                    || Math.abs(deteccao.ftcPose.roll) >= 90.0) {
                continue;
            }
            if (deteccao.ftcPose.range < menorRange) {
                menorRange = deteccao.ftcPose.range;
                melhor = deteccao;
            }
        }
        return melhor;
    }

    private void resetarLeituraAlinhamento() {
        rangeFiltrado = Double.NaN;
        bearingFiltrado = 0.0;
        bearingValido = false;
        indiceBearing = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
    }

    private void resetarControleAlinhamento() {
        resetarLeituraAlinhamento();
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        comandoAvancoAlvo = 0.0;
        comandoGiroAlvo = 0.0;
        erroRangeAnterior = 0.0;
        erroBearingAnterior = 0.0;
        framesAlvoValido = 0;
        transicaoAtiva = false;
        pararDrive();
    }

    private void pararDrive() {
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        if (motorEsq != null) motorEsq.setPower(0.0);
        if (motorDir != null) motorDir.setPower(0.0);
    }

    // =============================================================
    // DRIVE TRAIN — EIXOS DO STICK AJUSTADOS PARA A ORIENTAÇÃO DO ROBÔ
    // =============================================================

    private void controlarDriveTrain() {
        double limitePotencia = TeleopRegionalConfig.DRIVE_POTENCIA_NORMAL;
        // Compensa o mapeamento físico girado relatado pelo usuário.
        // Com a mistura diferencial e o motor esquerdo em REVERSE, esta troca
        // restaura frente/trás no eixo Y e curvas no eixo X.
        double stickY = -gamepad1.left_stick_x;
        double stickX = gamepad1.left_stick_y;

        if (gamepad1.left_bumper) {
            limitePotencia = TeleopRegionalConfig.DRIVE_POTENCIA_MAXIMA;
        }

        double movimentoEsquerdo = Range.clip(
                stickY - stickX, -limitePotencia, limitePotencia);
        double movimentoDireito = Range.clip(
                stickY + stickX, -limitePotencia, limitePotencia);

        // Mistura diferencial; sinais preservados da classe DriveTrain enviada.
        motorDir.setPower(-movimentoDireito);
        motorEsq.setPower(-movimentoEsquerdo);
        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // =============================================================
    // CONVERSÕES DE VELOCIDADE — SHOOTER V2 ORIGINAL
    // =============================================================

    private double rpmParaTicksPorSegundo(double rpm) {
        return rpm * TICKS_POR_VOLTA / 60.0;
    }

    private double ticksPorSegundoParaRPM(double ticksPorSegundo) {
        return ticksPorSegundo * 60.0 / TICKS_POR_VOLTA;
    }

    // =============================================================
    // CÁLCULO E VALIDAÇÃO ANGULAR — MÉTODO ORIGINAL SHOOTER V2
    // =============================================================

    private boolean calcularPosicaoServo(double anguloCapuz) {
        anguloValido = false;
        anguloServoCalculado = Double.NaN;
        posicaoServoCalculada = Double.NaN;

        if (!Double.isFinite(anguloCapuz)
                || !Double.isFinite(RELACAO_ENGRENAGEM)
                || RELACAO_ENGRENAGEM <= 0.0
                || !Double.isFinite(ANGULO_SERVO_MINIMO)
                || !Double.isFinite(ANGULO_SERVO_MAXIMO)
                || ANGULO_SERVO_MAXIMO <= ANGULO_SERVO_MINIMO
                || !Double.isFinite(POSICAO_MINIMA)
                || !Double.isFinite(POSICAO_MAXIMA)
                || POSICAO_MINIMA < 0.0
                || POSICAO_MAXIMA > 1.0
                || POSICAO_MAXIMA <= POSICAO_MINIMA) {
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
        double posicao = POSICAO_MINIMA
                + proporcao * (POSICAO_MAXIMA - POSICAO_MINIMA);

        if (!Double.isFinite(posicao)) {
            diagnosticoAngulacao = "Posicao normalizada nao finita";
            return false;
        }

        // A faixa calibrada e preservada; clip evita ultrapassar o intervalo
        // aceito pelo servo se houver pequena imprecisao numerica.
        posicaoServoCalculada = Range.clip(posicao, POSICAO_MINIMA, POSICAO_MAXIMA);
        anguloValido = true;
        diagnosticoAngulacao = "Alvo valido; comando enviado ao servo";
        return true;
    }

    // =============================================================
    // SELEÇÃO DOS PRESETS — MÉTODOS ORIGINAIS SHOOTER V2
    // =============================================================

    private void selecionarPresetB() {
        rpmAlvo = RPM_B;
        anguloAlvo = ANGULACAO_B;
        distanciaAlvo = DISTANCIA_B;
        presetAtual = "B";
        presetSelecionado = true;
    }

    private void selecionarPresetX() {
        rpmAlvo = RPM_X;
        anguloAlvo = ANGULACAO_X;
        distanciaAlvo = DISTANCIA_X;
        presetAtual = "X";
        presetSelecionado = true;
    }

    // =============================================================
    // CONTROLE DO MOTOR — MÉTODO ORIGINAL SHOOTER V2
    // =============================================================

    private void controlarShooter() {
        if (!Double.isFinite(rpmAlvo) || rpmAlvo <= 0.0) {
            motorShooter.setVelocity(0.0);
            velocidadeRealRPM = 0.0;
            erroRPM = 0.0;
            velocidadeAtingida = false;
            inicioEstabilidadeNs = 0L;
            return;
        }

        motorShooter.setVelocity(rpmParaTicksPorSegundo(rpmAlvo));

        double ticksReais = motorShooter.getVelocity();
        velocidadeRealRPM = ticksPorSegundoParaRPM(Math.abs(ticksReais));
        erroRPM = Math.abs(rpmAlvo - velocidadeRealRPM);

        if (erroRPM <= TOLERANCIA_RPM) {
            if (inicioEstabilidadeNs == 0L) {
                inicioEstabilidadeNs = System.nanoTime();
            }

            double tempoEstavel = (System.nanoTime() - inicioEstabilidadeNs)
                    / 1_000_000_000.0;
            velocidadeAtingida = tempoEstavel >= TEMPO_ESTAVEL_SEGUNDOS;
        } else {
            inicioEstabilidadeNs = 0L;
            velocidadeAtingida = false;
        }
    }

    // =============================================================
    // CONTROLE DO CAPUZ — MÉTODO ORIGINAL SHOOTER V2
    // =============================================================

    private void controlarAngulacao() {
        if (!presetSelecionado) {
            diagnosticoAngulacao = "Aguardando selecao de preset";
            return;
        }

        if (calcularPosicaoServo(anguloAlvo)) {
            servoAngulacao.setPosition(posicaoServoCalculada);
        }
        // Se o alvo for invalido, nao envia um comando novo ao servo:
        // preserva a ultima posicao comandada e informa o motivo na telemetria.
    }

    // =============================================================
    // TRAVA E ALIMENTAÇÃO COM O INTAKE UNIFICADO
    // =============================================================

    private void controlarTravaEAlimentacao() {
        alimentacaoSolicitada = gamepad1.right_trigger
                > TeleopRegionalConfig.ALIMENTACAO_LIMIAR_GATILHO;
        boolean podeAbrir = alimentacaoSolicitada && shooterPronto;

        if (podeAbrir) {
            inicioFechamentoTravaNs = 0L;
            intakeInibidoPelaTrava = true;

            if (!travaComandadaAberta) {
                servoTrava.setPosition(POSICAO_TRAVA_ABERTA);
                travaComandadaAberta = true;
                inicioAberturaTravaNs = System.nanoTime();
            }

            travaAberta = true;
            alimentacaoLiberada = System.nanoTime() - inicioAberturaTravaNs
                    >= TEMPO_ABERTURA_TRAVA_NS;
            return;
        }

        alimentacaoLiberada = false;
        inicioAberturaTravaNs = 0L;
        travaAberta = false;

        if (travaComandadaAberta) {
            servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
            travaComandadaAberta = false;
            inicioFechamentoTravaNs = System.nanoTime();
        } else {
            servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        }

        if (inicioFechamentoTravaNs != 0L) {
            intakeInibidoPelaTrava = System.nanoTime() - inicioFechamentoTravaNs
                    < TEMPO_FECHAMENTO_TRAVA_NS;
            if (!intakeInibidoPelaTrava) {
                inicioFechamentoTravaNs = 0L;
            }
        } else {
            intakeInibidoPelaTrava = false;
        }
    }

    private void controlarIntake() {
        // Não permita coleta enquanto o operador solicita alimentação; aguarde
        // o Shooter, a angulação validada e a abertura estimada da trava.
        boolean coletaSolicitada = gamepad1.right_bumper && !alimentacaoSolicitada;
        boolean coletaPermitida = coletaSolicitada && !intakeInibidoPelaTrava;
        boolean motorLigado = coletaPermitida || alimentacaoLiberada;
        boolean reversaoSolicitada = gamepad1.left_trigger
                > TeleopRegionalConfig.ALIMENTACAO_LIMIAR_GATILHO;
        motorIntake.setPower(reversaoSolicitada
                ? -TeleopRegionalConfig.INTAKE_POTENCIA
                : motorLigado ? TeleopRegionalConfig.INTAKE_POTENCIA : 0.0);
    }

    private double getDistanciaAtualCm() {
        double distanciaDireita = (motorDir.getCurrentPosition()
                / TeleopRegionalConfig.DRIVE_TICKS_POR_VOLTA)
                * TeleopRegionalConfig.DRIVE_CIRCUNFERENCIA_RODA_CM;
        double distanciaEsquerda = (motorEsq.getCurrentPosition()
                / TeleopRegionalConfig.DRIVE_TICKS_POR_VOLTA)
                * TeleopRegionalConfig.DRIVE_CIRCUNFERENCIA_RODA_CM;
        return (distanciaDireita + distanciaEsquerda) / 2.0;
    }

    // =============================================================
    // TELEMETRIA
    // =============================================================

    private void adicionarTelemetria(boolean anguloAssentado) {
        telemetry.addData("Preset", presetAtual);
        telemetry.addData("RPM desejado", rpmAlvo);
        telemetry.addData("RPM real (estimado pelo encoder)", velocidadeRealRPM);
        telemetry.addData("Erro RPM", erroRPM);
        telemetry.addData("Velocidade estabilizada", velocidadeAtingida);
        telemetry.addData("Angulo alvo do capuz", presetSelecionado ? anguloAlvo : "--");
        telemetry.addData("Angulo calculado do servo", anguloServoCalculado);
        telemetry.addData("Posicao comandada ao servo", posicaoServoCalculada);
        telemetry.addData("Angulacao valida", anguloValido);
        telemetry.addData("Assentamento angular estimado", anguloAssentado);
        telemetry.addData("Diagnostico angulacao", diagnosticoAngulacao);
        telemetry.addData("Posicao reportada pelo controlador", servoAngulacao.getPosition());
        telemetry.addData("Shooter pronto para alimentar", shooterPronto);
        telemetry.addData("Pedido de alimentação (gatilho)", alimentacaoSolicitada);
        telemetry.addData("Alimentação liberada", alimentacaoLiberada);
        telemetry.addData("Trava aberta", travaAberta);
        telemetry.addData("Intake inibido pela trava", intakeInibidoPelaTrava);
        telemetry.addData("Distancia de referencia", distanciaAlvo);

        telemetry.addData("Gamepad1 analógico esquerdo (X,Y)", "%.2f, %.2f",
                gamepad1.left_stick_x, gamepad1.left_stick_y);
        telemetry.addData("Gamepad1 LB/RB/Y/B/X", "%b / %b / %b / %b / %b",
                gamepad1.left_bumper, gamepad1.right_bumper,
                gamepad1.y, gamepad1.b, gamepad1.x);
        telemetry.addData("Gamepad1 gatilho direito", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Intake potência", "%.2f", motorIntake.getPower());
        telemetry.addData("Distancia drivetrain (cm)", "%.1f", getDistanciaAtualCm());
        telemetry.addData("Flor", florController.isElevated() ? "Elevada" : "Abaixada");
        telemetry.addData("Alinhamento", "%s | shooter %s", estadoAlinhamento, shooterAtual);
        telemetry.addData("Range AprilTag", "%.1f / %.1f in", rangeFiltrado, rangeAlvoAtual);
        telemetry.addData("Bearing AprilTag", "%.1f graus", bearingFiltrado);
        telemetry.addData("Comandos auto", "avanco %.2f | giro %.2f", comandoAvancoAtual, comandoGiroAtual);
    }

    private void fecharTrava() {
        if (servoTrava != null) {
            servoTrava.setPosition(POSICAO_TRAVA_FECHADA);
        }
        travaAberta = false;
        travaComandadaAberta = false;
        alimentacaoLiberada = false;
        inicioAberturaTravaNs = 0L;
        inicioFechamentoTravaNs = 0L;
    }

    @Override
    public void stop() {
        if (motorDir != null) motorDir.setPower(0.0);
        if (motorEsq != null) motorEsq.setPower(0.0);
        if (motorIntake != null) motorIntake.setPower(0.0);
        if (motorShooter != null) {
            motorShooter.setVelocity(0.0);
            motorShooter.setPower(0.0);
        }
        fecharTrava();
        florController.stop();
        if (visionPortal != null) visionPortal.close();
    }
}
