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
 * AlignE4: deslocamento contínuo por range, sem pulsos de parada.
 *
 * O range filtrado atualiza o controle em intervalos definidos, enquanto os
 * motores continuam em movimento. A rampa limita a variação da potência.
 * O bearing continua sendo apenas uma condição de segurança nesta etapa.
 */
@TeleOp(name = "AlignE4")
public class AlignE4 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    private static final double RANGE_SHOOTER_B_IN = 62.2;
    private static final double RANGE_SHOOTER_X_IN = 54.0;
    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double REATIVACAO_RANGE_IN = 3.0;
    private static final double DEADBAND_RANGE_IN = 1.0;
    private static final double ALFA_FILTRO_RANGE = 0.35;

    // O PID é atualizado intermitentemente, mas o comando permanece aplicado.
    private static final double INTERVALO_ATUALIZACAO_CONTROLE_S = 0.08;
    private static final double KP_AVANCO = 0.030;
    private static final double KD_AVANCO = 0.003;
    private static final double KP_RE = 0.024;
    private static final double KD_RE = 0.002;
    private static final double KI_RANGE = 0.000;
    private static final double LIMITE_INTEGRAL_RANGE = 10.0;

    // Limiares menores perto do alvo evitam que o robô continue empurrando
    // forte demais e fique alternando entre avanço e ré.
    private static final double POTENCIA_MINIMA_AVANCO = 0.30;
    private static final double POTENCIA_MINIMA_RE = 0.35;
    private static final double POTENCIA_MAXIMA_AUTOMATICO = 0.70;
    private static final double RAMPA_MAX_VARIACAO_POR_S = 5.5;
    private static final double TEMPO_TRANSICAO_ALVO_S = 0.25;
    private static final double POTENCIA_INICIAL_TRANSICAO_ALVO = 0.24;

    private static final double BEARING_MAXIMO_DESLOCAMENTO_GRAUS = 8.0;
    private static final double POTENCIA_MANUAL = 0.50;
    private static final double TIMEOUT_TOTAL_S = 8.0;
    private static final double TEMPO_PERDA_TOLERADA_S = 0.35;
    private static final int CICLOS_REAQUISICAO_NECESSARIOS = 2;
    private static final int MAX_REGISTROS_TENTATIVA = 12;

    private enum Estado {
        MANUAL,
        PROCURANDO_ALVO,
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
    private final ElapsedTime cronometroRampa = new ElapsedTime();
    private final ElapsedTime cronometroControle = new ElapsedTime();
    private final ElapsedTime cronometroTransicaoAlvo = new ElapsedTime();

    private Estado estado = Estado.MANUAL;
    private boolean ultimoA;
    private boolean ultimoB;
    private boolean ultimoX;

    private double rangeAlvoAtual = RANGE_SHOOTER_B_IN;
    private String shooterAtual = "B";
    private double ultimoRange = Double.NaN;
    private double ultimoBearing = Double.NaN;
    private double rangeFiltrado = Double.NaN;
    private double comandoAvancoAtual;
    private double comandoAvancoAlvo;
    private double erroAnteriorControle;
    private double integralRange;
    private int ciclosAlvoValido;
    private boolean transicaoAlvoAtiva;

    private double rangeInicialTentativa = Double.NaN;
    private int atualizacoesControleTentativa;
    private long numeroTentativa;
    private boolean tentativaRegistrada;

    private final double[] historicoRangeInicial =
            new double[MAX_REGISTROS_TENTATIVA];
    private final double[] historicoRangeFinal =
            new double[MAX_REGISTROS_TENTATIVA];
    private final int[] historicoAtualizacoes =
            new int[MAX_REGISTROS_TENTATIVA];
    private final String[] historicoShooter =
            new String[MAX_REGISTROS_TENTATIVA];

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
        telemetry.addLine("ALIGN E4 - MOVIMENTO CONTÍNUO");
        telemetry.addLine("A = manual | B = Shooter B / 62,2 in");
        telemetry.addLine("X = Shooter X / 54,0 in");
        telemetry.addLine("Stick esquerdo = direção manual");
        telemetry.addLine("B/X = selecionar diretamente o alinhamento");
        telemetry.update();
    }

    @Override
    public void start() {
        estado = Estado.MANUAL;
        ultimoA = false;
        ultimoB = false;
        ultimoX = false;
        numeroTentativa = 0;
        limparHistorico();
        resetarMedicoes();
        transicaoAlvoAtiva = false;
        parar();
    }

    @Override
    public void loop() {
        telemetry.clear();
        processarBotoes();

        if (estado == Estado.MANUAL) {
            executarControleManual();
            mostrarPoseAprilTagManual();
        } else if (estado == Estado.FALHA) {
            parar();
            executarTelemetriaBase("FALHA - pressione B ou X");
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
            selecionarShooterB();
            iniciarAutomatico();
        }

        if (gamepad1.x && !ultimoX) {
            selecionarShooterX();
            iniciarAutomatico();
        }

        ultimoA = gamepad1.a;
        ultimoB = gamepad1.b;
        ultimoX = gamepad1.x;
    }

    private void selecionarShooterB() {
        rangeAlvoAtual = RANGE_SHOOTER_B_IN;
        shooterAtual = "B";
    }

    private void selecionarShooterX() {
        rangeAlvoAtual = RANGE_SHOOTER_X_IN;
        shooterAtual = "X";
    }

    private void iniciarAutomatico() {
        boolean jaEstavaAutomatico = estado != Estado.MANUAL
                && estado != Estado.FALHA;

        // Ao trocar B <-> X durante o automático, fecha o registro anterior,
        // mas não zera a potência atual: a rampa faz a transição suavemente.
        if (jaEstavaAutomatico) {
            registrarTentativa(ultimoRange);
            transicaoAlvoAtiva = true;
            cronometroTransicaoAlvo.reset();
        } else {
            transicaoAlvoAtiva = false;
        }

        estado = Estado.PROCURANDO_ALVO;
        if (!jaEstavaAutomatico) {
            resetarMedicoes();
            parar();
        } else {
            comandoAvancoAlvo = 0.0;
            erroAnteriorControle = 0.0;
            integralRange = 0.0;
            ciclosAlvoValido = 0;
        }

        numeroTentativa++;
        rangeInicialTentativa = Double.NaN;
        if (jaEstavaAutomatico && !Double.isNaN(ultimoRange)) {
            rangeInicialTentativa = ultimoRange;
        }
        atualizacoesControleTentativa = 0;
        tentativaRegistrada = false;
        cronometroAutomatico.reset();
        cronometroPerda.reset();
        cronometroRampa.reset();
        cronometroControle.reset();
    }

    private void resetarMedicoes() {
        ultimoRange = Double.NaN;
        ultimoBearing = Double.NaN;
        rangeFiltrado = Double.NaN;
        comandoAvancoAtual = 0.0;
        comandoAvancoAlvo = 0.0;
        erroAnteriorControle = 0.0;
        integralRange = 0.0;
        ciclosAlvoValido = 0;
    }

    private void voltarParaManual() {
        registrarTentativa(ultimoRange);
        estado = Estado.MANUAL;
        parar();
    }

    private void executarAutomatico() {
        if (cronometroAutomatico.seconds() >= TIMEOUT_TOTAL_S) {
            estado = Estado.FALHA;
            parar();
            registrarTentativa(ultimoRange);
            telemetry.addData("Estado", "TIMEOUT");
            return;
        }

        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            tratarPerdaTemporaria();
            return;
        }

        cronometroPerda.reset();
        double rangeBruto = alvo.ftcPose.range;
        if (Double.isNaN(rangeInicialTentativa)) {
            rangeInicialTentativa = rangeBruto;
        }

        ciclosAlvoValido++;
        if (ciclosAlvoValido < CICLOS_REAQUISICAO_NECESSARIOS) {
            parar();
            telemetry.addData("Estado", "CONFIRMANDO REAQUISIÇÃO");
            telemetry.addData("Frames válidos", "%d/%d",
                    ciclosAlvoValido, CICLOS_REAQUISICAO_NECESSARIOS);
            return;
        }

        atualizarLeitura(rangeBruto, alvo.ftcPose.bearing);

        if (Math.abs(ultimoBearing)
                > BEARING_MAXIMO_DESLOCAMENTO_GRAUS) {
            parar();
            estado = Estado.PROCURANDO_ALVO;
            comandoAvancoAlvo = 0.0;
            telemetry.addData("Estado", "AGUARDANDO CENTRALIZAÇÃO");
            adicionarTelemetria(rangeBruto);
            telemetry.addLine("Base parada: centralize a Hive manualmente");
            return;
        }

        double erroRange = rangeAlvoAtual - rangeFiltrado;
        double moduloErro = Math.abs(erroRange);

        if (estado == Estado.ALINHADO
                && moduloErro <= REATIVACAO_RANGE_IN) {
            parar();
            adicionarTelemetria(rangeBruto);
            telemetry.addData("Estado", "ALINHADO - histerese");
            return;
        }

        if (moduloErro <= TOLERANCIA_RANGE_IN) {
            estado = Estado.ALINHADO;
            comandoAvancoAlvo = 0.0;
            aplicarDeslocamentoSuave(0.0);
            registrarTentativa(ultimoRange);
            adicionarTelemetria(rangeBruto);
            telemetry.addData("Estado", "ALINHADO");
            return;
        }

        estado = Estado.DESLOCANDO;
        if (cronometroControle.seconds() >= INTERVALO_ATUALIZACAO_CONTROLE_S) {
            comandoAvancoAlvo = calcularComandoContinuo(erroRange);
            cronometroControle.reset();
            atualizacoesControleTentativa++;
        }

        aplicarDeslocamentoSuave(comandoAvancoAlvo);
        adicionarTelemetria(rangeBruto);
    }

    private void atualizarLeitura(double rangeBruto, double bearing) {
        if (Double.isNaN(rangeFiltrado)) {
            rangeFiltrado = rangeBruto;
        } else {
            rangeFiltrado += ALFA_FILTRO_RANGE
                    * (rangeBruto - rangeFiltrado);
        }
        ultimoRange = rangeFiltrado;
        ultimoBearing = bearing;
    }

    private double calcularComandoContinuo(double erroRange) {
        double erroControle = aplicarDeadband(erroRange);
        if (erroControle == 0.0) {
            integralRange = 0.0;
            erroAnteriorControle = 0.0;
            return 0.0;
        }

        double dt = Math.max(0.01, cronometroControle.seconds());
        integralRange += erroControle * dt;
        integralRange = Range.clip(integralRange,
                -LIMITE_INTEGRAL_RANGE, LIMITE_INTEGRAL_RANGE);

        double derivada = (erroControle - erroAnteriorControle) / dt;
        erroAnteriorControle = erroControle;

        boolean precisaRecuar = erroControle > 0.0;
        double kp = precisaRecuar ? KP_RE : KP_AVANCO;
        double kd = precisaRecuar ? KD_RE : KD_AVANCO;
        double saida = kp * erroControle
                + KI_RANGE * integralRange
                + kd * derivada;

        double modulo = Math.abs(saida);
        double potenciaMinima = precisaRecuar
                ? POTENCIA_MINIMA_RE : POTENCIA_MINIMA_AVANCO;
        modulo = Math.max(potenciaMinima, modulo);
        modulo = Math.min(POTENCIA_MAXIMA_AUTOMATICO, modulo);

        // Na troca B <-> X, limita temporariamente o primeiro comando.
        // O limite cresce de forma progressiva até a potência normal, evitando
        // o solavanco causado pela mudança instantânea do erro de range.
        if (transicaoAlvoAtiva) {
            double tempoTransicao = cronometroTransicaoAlvo.seconds();
            if (tempoTransicao >= TEMPO_TRANSICAO_ALVO_S) {
                transicaoAlvoAtiva = false;
            } else {
                double progresso = tempoTransicao / TEMPO_TRANSICAO_ALVO_S;
                double limiteTransicao = POTENCIA_INICIAL_TRANSICAO_ALVO
                        + (POTENCIA_MAXIMA_AUTOMATICO
                        - POTENCIA_INICIAL_TRANSICAO_ALVO) * progresso;
                modulo = Math.min(modulo, limiteTransicao);
            }
        }

        // erro positivo: range abaixo do alvo, então deve recuar.
        // erro negativo: range acima do alvo, então deve avançar.
        return -Math.copySign(modulo, erroControle);
    }

    private double aplicarDeadband(double erroRange) {
        if (Math.abs(erroRange) <= DEADBAND_RANGE_IN) {
            return 0.0;
        }
        return erroRange - Math.copySign(DEADBAND_RANGE_IN, erroRange);
    }

    private void aplicarDeslocamentoSuave(double comandoAlvo) {
        double dt = Math.max(0.01, cronometroRampa.seconds());
        cronometroRampa.reset();
        double variacaoMaxima = RAMPA_MAX_VARIACAO_POR_S * dt;
        double diferenca = comandoAlvo - comandoAvancoAtual;

        if (Math.abs(diferenca) <= variacaoMaxima) {
            comandoAvancoAtual = comandoAlvo;
        } else {
            comandoAvancoAtual += Math.copySign(variacaoMaxima, diferenca);
        }

        aplicarDeslocamentoDireto(comandoAvancoAtual);
    }

    private void aplicarDeslocamentoDireto(double avanco) {
        double fisicaEsq = Range.clip(avanco, -1.0, 1.0);
        double fisicaDir = Range.clip(avanco, -1.0, 1.0);

        // Mistura física validada: motor esquerdo está REVERSE no SDK.
        motorEsq.setPower(-fisicaEsq);
        motorDir.setPower(fisicaDir);
    }

    private void tratarPerdaTemporaria() {
        parar();
        comandoAvancoAlvo = 0.0;
        ciclosAlvoValido = 0;

        double tempoPerda = cronometroPerda.seconds();
        if (tempoPerda >= TEMPO_PERDA_TOLERADA_S) {
            estado = Estado.FALHA;
            registrarTentativa(ultimoRange);
            telemetry.addData("Estado", "FALHA - AprilTag perdida");
            telemetry.addData("Tempo sem alvo", "%.2f s", tempoPerda);
        } else {
            estado = Estado.PROCURANDO_ALVO;
            telemetry.addData("Estado", "AGUARDANDO REAQUISIÇÃO");
            telemetry.addData("Tempo sem alvo", "%.2f / %.2f s",
                    tempoPerda, TEMPO_PERDA_TOLERADA_S);
            telemetry.addLine("Base parada por segurança");
        }
    }

    private void registrarTentativa(double rangeFinal) {
        if (tentativaRegistrada || Double.isNaN(rangeInicialTentativa)) {
            return;
        }

        for (int i = MAX_REGISTROS_TENTATIVA - 1; i > 0; i--) {
            historicoRangeInicial[i] = historicoRangeInicial[i - 1];
            historicoRangeFinal[i] = historicoRangeFinal[i - 1];
            historicoAtualizacoes[i] = historicoAtualizacoes[i - 1];
            historicoShooter[i] = historicoShooter[i - 1];
        }

        historicoRangeInicial[0] = rangeInicialTentativa;
        historicoRangeFinal[0] = rangeFinal;
        historicoAtualizacoes[0] = atualizacoesControleTentativa;
        historicoShooter[0] = shooterAtual;
        tentativaRegistrada = true;
    }

    private void limparHistorico() {
        for (int i = 0; i < MAX_REGISTROS_TENTATIVA; i++) {
            historicoRangeInicial[i] = Double.NaN;
            historicoRangeFinal[i] = Double.NaN;
            historicoAtualizacoes[i] = 0;
            historicoShooter[i] = "";
        }
    }

    private void adicionarTelemetria(double rangeBruto) {
        telemetry.addData("Estado", "%s | %s", estado, shooterAtual);
        telemetry.addData("Alvo", "%.1f in | Range %.1f bruto %.1f",
                rangeAlvoAtual, ultimoRange, rangeBruto);
        telemetry.addData("Erro", "%.1f in | Bearing %.1f graus",
                rangeAlvoAtual - ultimoRange, ultimoBearing);
        telemetry.addData("Comando", "atual %.2f | alvo %.2f",
                comandoAvancoAtual, comandoAvancoAlvo);
        telemetry.addData("Tentativa", "%d | %.1f -> %.1f in",
                numeroTentativa, rangeInicialTentativa, ultimoRange);
        telemetry.addData("Atualizações", "%d | Kp/Kd A %.3f/%.3f R %.3f/%.3f",
                atualizacoesControleTentativa,
                KP_AVANCO, KD_AVANCO, KP_RE, KD_RE);
    }

    private void executarControleManual() {
        double comandoFrente = -gamepad1.left_stick_y;
        double comandoGiro = -gamepad1.left_stick_x;

        double avanco = comandoFrente * POTENCIA_MANUAL;
        double giro = comandoGiro * POTENCIA_MANUAL;

        if (gamepad1.b) {
            avanco = 0.0;
            giro = 0.0;
        }

        double fisicaEsq = Range.clip(avanco + giro, -1.0, 1.0);
        double fisicaDir = Range.clip(avanco - giro, -1.0, 1.0);

        motorEsq.setPower(-fisicaEsq);
        motorDir.setPower(fisicaDir);
        telemetry.addData("Estado", "MANUAL | %s", shooterAtual);
    }

    private void mostrarPoseAprilTagManual() {
        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            telemetry.addData("Tag", "SEM DETECÇÃO");
            return;
        }

        double range = alvo.ftcPose.range;
        double bearing = alvo.ftcPose.bearing;
        ultimoRange = range;
        ultimoBearing = bearing;

        telemetry.addData("Range", "%.1f in | alvo %.1f | erro %.1f",
                range, rangeAlvoAtual, rangeAlvoAtual - range);
        telemetry.addData("Bearing", "%.1f graus", bearing);
    }

    private void executarTelemetriaBase(String textoEstado) {
        telemetry.addData("Modo", estado);
        telemetry.addLine(textoEstado);
        if (!Double.isNaN(ultimoRange)) {
            telemetry.addData("Último range", "%.2f in", ultimoRange);
            telemetry.addData("Último bearing", "%.2f graus", ultimoBearing);
        }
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

    private void parar() {
        comandoAvancoAtual = 0.0;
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