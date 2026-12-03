package org.firstinspires.ftc.teamcode.Vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * AlignE5 - primeira integração de range e bearing.
 *
 * O range controla avanço/ré e o bearing controla o giro. Os dois comandos
 * são misturados em uma base diferencial para permitir retas e curvas.
 * Os encoders ainda não participam do controle nesta primeira versão.
 */
@TeleOp(name = "AlignE5")
public class AlignE5 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    private static final double RANGE_SHOOTER_B_IN = 61.3;
    private static final double RANGE_SHOOTER_X_IN = 54.0;
    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double REATIVACAO_RANGE_IN = 3.0;
    private static final double DEADBAND_RANGE_IN = 1.0;
    private static final double ALFA_FILTRO_RANGE = 0.35;

    private static final double TOLERANCIA_BEARING_GRAUS = 0.80;
    private static final double REATIVACAO_BEARING_GRAUS = 1.20;
    private static final double BEARING_MAXIMO_GRAUS = 8.0;
    private static final int JANELA_MEDIA_BEARING = 5;
    private static final double SINAL_GIRO = 1.0;

    private static final double INTERVALO_CONTROLE_S = 0.08;
    private static final double KP_AVANCO = 0.030;
    private static final double KD_AVANCO = 0.003;
    private static final double KP_RE = 0.024;
    private static final double KD_RE = 0.002;
    private static final double KP_GIRO = 0.050;
    private static final double KD_GIRO = 0.002;

    private static final double POTENCIA_MINIMA_AVANCO = 0.30;
    private static final double POTENCIA_MINIMA_RE = 0.35;
    private static final double POTENCIA_MAXIMA_AVANCO = 0.70;
    private static final double POTENCIA_MAXIMA_GIRO = 0.50;
    private static final double POTENCIA_MINIMA_GIRO_CONTINUO = 0.14;
    private static final double POTENCIA_MAXIMA_RETENCAO_GIRO = 0.14;
    private static final double ERRO_GIRO_PERFIL_MEDIO_GRAUS = 4.0;
    private static final double ERRO_GIRO_PERFIL_FINAL_GRAUS = 1.5;
    private static final double POTENCIA_MANUAL = 0.50;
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

    private enum Estado {
        MANUAL,
        PROCURANDO_ALVO,
        CENTRALIZANDO,
        DESLOCANDO,
        ALINHADO,
        FALHA
    }

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private AprilTagProcessor processor;
    private VisionPortal visionPortal;

    private final ElapsedTime cronometroAutomatico = new ElapsedTime();
    private final ElapsedTime cronometroPerda = new ElapsedTime();
    private final ElapsedTime cronometroControle = new ElapsedTime();
    private final ElapsedTime cronometroRampa = new ElapsedTime();
    private final ElapsedTime cronometroTransicao = new ElapsedTime();
    private final ElapsedTime cronometroJanelaGiro = new ElapsedTime();

    private Estado estado = Estado.MANUAL;
    private boolean ultimoA;
    private boolean ultimoB;
    private boolean ultimoX;

    private double rangeAlvoAtual = RANGE_SHOOTER_B_IN;
    private String shooterAtual = "B";
    private double rangeFiltrado = Double.NaN;
    private double ultimoRange = Double.NaN;
    private double ultimoBearing = Double.NaN;
    private double comandoAvancoAtual;
    private double comandoGiroAtual;
    private double comandoAvancoAlvo;
    private double comandoGiroAlvo;
    private double erroRangeAnterior;
    private double erroBearingAnterior;
    private double bearingFiltrado;
    private boolean bearingValido;
    private int indiceBearing;
    private int framesAlvoValido;
    private boolean transicaoAtiva;
    private int ciclosBearingDentro;
    private boolean bearingConfirmado;
    private boolean retencaoGiroAtiva;

    @Override
    public void init() {
        motorDir = hardwareMap.get(DcMotor.class, "motorDir");
        motorEsq = hardwareMap.get(DcMotor.class, "motorEsq");

        motorEsq.setDirection(DcMotorSimple.Direction.REVERSE);
        motorDir.setDirection(DcMotorSimple.Direction.FORWARD);
        motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        processor = new AprilTagProcessor.Builder().build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(processor)
                .build();

        parar();
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("ALIGN E5 - RANGE + BEARING");
        telemetry.addLine("A = manual | B = 62,2 in | X = 54,0 in");
        telemetry.addLine("B/X trocam diretamente o alvo automático");
        telemetry.update();
    }

    @Override
    public void start() {
        estado = Estado.MANUAL;
        ultimoA = false;
        ultimoB = false;
        ultimoX = false;
        resetarControle();
        parar();
    }

    @Override
    public void loop() {
        telemetry.clear();
        processarBotoes();

        if (estado == Estado.MANUAL) {
            executarManual();
            mostrarPoseManual();
        } else if (estado == Estado.FALHA) {
            parar();
            telemetry.addData("Estado", "FALHA - pressione B ou X");
        } else {
            executarAutomatico();
        }

        telemetry.update();
    }

    private void processarBotoes() {
        if (gamepad1.a && !ultimoA && estado != Estado.MANUAL) {
            voltarParaManual();
        }

        if (gamepad1.b && !ultimoB) {
            rangeAlvoAtual = RANGE_SHOOTER_B_IN;
            shooterAtual = "B";
            iniciarAutomatico();
        }

        if (gamepad1.x && !ultimoX) {
            rangeAlvoAtual = RANGE_SHOOTER_X_IN;
            shooterAtual = "X";
            iniciarAutomatico();
        }

        ultimoA = gamepad1.a;
        ultimoB = gamepad1.b;
        ultimoX = gamepad1.x;
    }

    private void iniciarAutomatico() {
        boolean jaAutomatico = estado != Estado.MANUAL
                && estado != Estado.FALHA;

        estado = Estado.PROCURANDO_ALVO;
        framesAlvoValido = 0;
        comandoAvancoAlvo = 0.0;
        comandoGiroAlvo = 0.0;
        erroRangeAnterior = 0.0;
        erroBearingAnterior = 0.0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        cronometroAutomatico.reset();
        cronometroPerda.reset();
        cronometroControle.reset();
        cronometroRampa.reset();

        if (jaAutomatico) {
            transicaoAtiva = true;
            cronometroTransicao.reset();
        } else {
            transicaoAtiva = false;
            resetarLeitura();
            parar();
        }
    }

    private void executarAutomatico() {
        if (cronometroAutomatico.seconds() >= TEMPO_TIMEOUT_S) {
            estado = Estado.FALHA;
            parar();
            telemetry.addData("Estado", "TIMEOUT");
            return;
        }

        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            tratarPerda();
            return;
        }

        cronometroPerda.reset();
        framesAlvoValido++;
        if (framesAlvoValido < FRAMES_REAQUISICAO) {
            parar();
            telemetry.addData("Estado", "CONFIRMANDO TAG %d/%d",
                    framesAlvoValido, FRAMES_REAQUISICAO);
            return;
        }

        atualizarLeitura(alvo.ftcPose.range, alvo.ftcPose.bearing);

        if (cronometroControle.seconds() < INTERVALO_CONTROLE_S) {
            aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
            adicionarTelemetria();
            return;
        }

        double erroRange = rangeAlvoAtual - rangeFiltrado;
        double erroBearing = bearingFiltrado;
        double moduloRange = Math.abs(erroRange);
        double moduloBearing = Math.abs(erroBearing);

        boolean bearingForaDoLimite = moduloBearing > BEARING_MAXIMO_GRAUS;
        boolean rangeOk = moduloRange <= TOLERANCIA_RANGE_IN;
        boolean bearingOk = bearingConfirmado
                && moduloBearing <= REATIVACAO_BEARING_GRAUS;

        comandoGiroAlvo = calcularGiroContinuo(erroBearing);
        comandoAvancoAlvo = rangeOk || bearingForaDoLimite
                ? 0.0 : calcularAvanco(erroRange);

        if (bearingForaDoLimite) {
            estado = Estado.CENTRALIZANDO;
        } else if (rangeOk && bearingOk) {
            estado = Estado.ALINHADO;
            comandoAvancoAlvo = 0.0;
            comandoGiroAlvo = 0.0;
        } else {
            estado = Estado.DESLOCANDO;
        }

        cronometroControle.reset();
        aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
        adicionarTelemetria();
    }

    private void atualizarLeitura(double rangeBruto, double bearingBruto) {
        if (Double.isNaN(rangeFiltrado)) {
            rangeFiltrado = rangeBruto;
        } else {
            rangeFiltrado += ALFA_FILTRO_RANGE
                    * (rangeBruto - rangeFiltrado);
        }
        ultimoRange = rangeFiltrado;
        ultimoBearing = bearingBruto;

        if (!bearingValido) {
            for (int i = 0; i < JANELA_MEDIA_BEARING; i++) {
                historicoBearing[i] = bearingBruto;
            }
            bearingValido = true;
        }
        historicoBearing[indiceBearing] = bearingBruto;
        indiceBearing = (indiceBearing + 1) % JANELA_MEDIA_BEARING;

        double soma = 0.0;
        for (double valor : historicoBearing) {
            soma += valor;
        }
        bearingFiltrado = soma / JANELA_MEDIA_BEARING;
    }

    private final double[] historicoBearing =
            new double[JANELA_MEDIA_BEARING];

    private double calcularAvanco(double erroRange) {
        double erro = aplicarDeadband(erroRange);
        if (erro == 0.0) {
            erroRangeAnterior = 0.0;
            return 0.0;
        }

        double dt = Math.max(0.01, cronometroControle.seconds());
        double derivada = (erro - erroRangeAnterior) / dt;
        erroRangeAnterior = erro;

        boolean recuar = erro > 0.0;
        double saida = (recuar ? KP_RE : KP_AVANCO) * erro
                + (recuar ? KD_RE : KD_AVANCO) * derivada;
        double minimo = recuar
                ? POTENCIA_MINIMA_RE : POTENCIA_MINIMA_AVANCO;
        double modulo = Range.clip(Math.max(minimo, Math.abs(saida)),
                0.0, POTENCIA_MAXIMA_AVANCO);

        if (transicaoAtiva) {
            modulo = limitarTransicao(modulo);
        }
        return -Math.copySign(modulo, erro);
    }

    private double calcularGiroContinuo(double erroBearing) {
        double moduloErro = Math.abs(erroBearing);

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
        } else if (!bearingConfirmado) {
            ciclosBearingDentro = 0;
        }

        // Retém o último comando durante uma janela curta. A câmera continua
        // sendo lida; somente a decisão de zero não ocorre imediatamente.
        // A retenção também decai até zero para dissipar a energia final.
        if (retencaoGiroAtiva
                && cronometroJanelaGiro.seconds() < TEMPO_JANELA_GIRO_S) {
            erroBearingAnterior = erroBearing;
            double progresso = Range.clip(
                    cronometroJanelaGiro.seconds()
                            / TEMPO_JANELA_GIRO_S,
                    0.0, 1.0);
            double limiteRetencao = POTENCIA_MAXIMA_RETENCAO_GIRO
                    * (1.0 - progresso);
            return Range.clip(comandoGiroAlvo,
                    -limiteRetencao, limiteRetencao);
        }

        if (retencaoGiroAtiva) {
            retencaoGiroAtiva = false;
            if (ciclosBearingDentro >= FRAMES_CONFIRMACAO_BEARING) {
                bearingConfirmado = true;
            }
        }

        // Depois da confirmação, pequenas oscilações até 1,20 grau não
        // reativam o giro. A saída para zero passa pela rampa física.
        if (bearingConfirmado
                && moduloErro <= REATIVACAO_BEARING_GRAUS) {
            erroBearingAnterior = erroBearing;
            return 0.0;
        }

        double dt = Math.max(0.01, cronometroControle.seconds());
        double derivada = (erroBearing - erroBearingAnterior) / dt;
        erroBearingAnterior = erroBearing;

        double saida = KP_GIRO * erroBearing + KD_GIRO * derivada;
        double potenciaMinima;
        if (moduloErro > ERRO_GIRO_PERFIL_MEDIO_GRAUS) {
            potenciaMinima = 0.24;
        } else if (moduloErro > ERRO_GIRO_PERFIL_FINAL_GRAUS) {
            potenciaMinima = 0.20;
        } else {
            potenciaMinima = POTENCIA_MINIMA_GIRO_CONTINUO;
        }

        double modulo = Math.max(Math.abs(saida), potenciaMinima);
        modulo = Range.clip(modulo, 0.0, POTENCIA_MAXIMA_GIRO);
        return SINAL_GIRO * Math.copySign(modulo, erroBearing);
    }

    private double limitarTransicao(double modulo) {
        double tempo = cronometroTransicao.seconds();
        if (tempo >= TEMPO_TRANSICAO_ALVO_S) {
            transicaoAtiva = false;
            return modulo;
        }
        double progresso = tempo / TEMPO_TRANSICAO_ALVO_S;
        double limite = POTENCIA_INICIAL_TRANSICAO
                + (POTENCIA_MAXIMA_AVANCO - POTENCIA_INICIAL_TRANSICAO)
                * progresso;
        return Math.min(modulo, limite);
    }

    private double aplicarDeadband(double erro) {
        if (Math.abs(erro) <= DEADBAND_RANGE_IN) {
            return 0.0;
        }
        return erro - Math.copySign(DEADBAND_RANGE_IN, erro);
    }

    private void aplicarMisturaSuave(double avancoAlvo, double giroAlvo) {
        double dt = Math.max(0.01, cronometroRampa.seconds());
        cronometroRampa.reset();
        double passo = RAMPA_POR_S * dt;

        comandoAvancoAtual = aproximar(comandoAvancoAtual,
                avancoAlvo, passo);
        boolean reduzindoGiro = Math.abs(giroAlvo)
                < Math.abs(comandoGiroAtual)
                || (Math.signum(giroAlvo) != Math.signum(comandoGiroAtual)
                && Math.abs(comandoGiroAtual) > 0.001);
        double taxaGiro = reduzindoGiro
                ? RAMPA_GIRO_DESCIDA_POR_S
                : RAMPA_GIRO_SUBIDA_POR_S;
        double passoGiro = taxaGiro * dt;
        comandoGiroAtual = aproximar(comandoGiroAtual,
                giroAlvo, passoGiro);

        double esquerda = Range.clip(comandoAvancoAtual
                + comandoGiroAtual, -1.0, 1.0);
        double direita = Range.clip(comandoAvancoAtual
                - comandoGiroAtual, -1.0, 1.0);

        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
    }

    private double aproximar(double atual, double alvo, double passo) {
        double diferenca = alvo - atual;
        if (Math.abs(diferenca) <= passo) {
            return alvo;
        }
        return atual + Math.copySign(passo, diferenca);
    }

    private void tratarPerda() {
        parar();
        framesAlvoValido = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        if (cronometroPerda.seconds() >= TEMPO_PERDA_TOLERADA_S) {
            estado = Estado.FALHA;
            telemetry.addData("Estado", "FALHA - AprilTag perdida");
        } else {
            estado = Estado.PROCURANDO_ALVO;
            telemetry.addData("Estado", "AGUARDANDO REAQUISIÇÃO");
        }
    }

    private void executarManual() {
        double avanco = -gamepad1.left_stick_y * POTENCIA_MANUAL;
        double giro = -gamepad1.left_stick_x * POTENCIA_MANUAL;
        double esquerda = Range.clip(avanco + giro, -1.0, 1.0);
        double direita = Range.clip(avanco - giro, -1.0, 1.0);
        motorEsq.setPower(-esquerda);
        motorDir.setPower(direita);
        telemetry.addData("Estado", "MANUAL | %s", shooterAtual);
    }

    private void mostrarPoseManual() {
        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            telemetry.addData("Tag", "SEM DETECÇÃO");
            return;
        }
        telemetry.addData("Range", "%.1f in | alvo %.1f",
                alvo.ftcPose.range, rangeAlvoAtual);
        telemetry.addData("Bearing", "%.1f graus", alvo.ftcPose.bearing);
    }

    private void adicionarTelemetria() {
        telemetry.addData("Estado", "%s | %s", estado, shooterAtual);
        telemetry.addData("Range", "%.1f / %.1f in | erro %.1f",
                rangeFiltrado, rangeAlvoAtual,
                rangeAlvoAtual - rangeFiltrado);
        telemetry.addData("Bearing", "%.1f graus | limite %.1f",
                bearingFiltrado, BEARING_MAXIMO_GRAUS);
        telemetry.addData("Bearing final", "%s | retenção %s | ciclos %d",
                bearingConfirmado ? "CONFIRMADO" : "CONTÍNUO",
                retencaoGiroAtiva ? "ATIVA" : "inativa",
                ciclosBearingDentro);
        telemetry.addData("Comandos", "avanço %.2f | giro %.2f",
                comandoAvancoAtual, comandoGiroAtual);
        telemetry.addData("Mistura", "E %.2f | D %.2f",
                comandoAvancoAtual + comandoGiroAtual,
                comandoAvancoAtual - comandoGiroAtual);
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
            if (cluster.metadata == null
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

    private void resetarLeitura() {
        rangeFiltrado = Double.NaN;
        ultimoRange = Double.NaN;
        ultimoBearing = Double.NaN;
        bearingFiltrado = 0.0;
        bearingValido = false;
        indiceBearing = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
    }

    private void resetarControle() {
        resetarLeitura();
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        comandoAvancoAlvo = 0.0;
        comandoGiroAlvo = 0.0;
        erroRangeAnterior = 0.0;
        erroBearingAnterior = 0.0;
        framesAlvoValido = 0;
        transicaoAtiva = false;
    }

    private void voltarParaManual() {
        estado = Estado.MANUAL;
        resetarControle();
        parar();
    }

    private void parar() {
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        motorEsq.setPower(0.0);
        motorDir.setPower(0.0);
    }

    @Override
    public void stop() {
        parar();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}