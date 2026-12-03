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

@TeleOp(name = "AlignE4")
public class AlignE4 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // Distâncias calibradas para as duas angulações do shooter.
    private static final double RANGE_SHOOTER_B_IN = 62.2;
    private static final double RANGE_SHOOTER_X_IN = 54.0;
    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double REATIVACAO_RANGE_IN = 3.0;
    private static final double ALFA_FILTRO_RANGE = 0.50;
    private static final double DEADBAND_RANGE_IN = 1.0;

    // Estratégias experimentais: testar uma por vez.
    private static final boolean USAR_PID_RANGE = false;
    private static final double RAMPA_MAX_VARIACAO_POR_S = 4.0;
    private static final double PID_KP_RANGE = 0.030;
    private static final double PID_KI_RANGE = 0.000;
    private static final double PID_KD_RANGE = 0.006;
    private static final double PID_POTENCIA_MINIMA = 0.30;
    private static final double PID_POTENCIA_MAXIMA = 0.50;
    private static final double PULSO_LONGE_S = 0.28;
    private static final double PULSO_MEDIO_S = 0.20;
    private static final double PULSO_PERTO_S = 0.14;
    private static final double RAMPA_FINAL_PULSO_S = 0.12;
    private static final int CICLOS_CONFIRMACAO_PULSO = 1;
    private static final double ALFA_CALIBRACAO_PULSO = 0.25;
    private static final double AJUSTE_CALIBRACAO_PULSO = 0.125;
    private static final double FATOR_PULSO_MINIMO = 0.65;
    private static final double FATOR_PULSO_MAXIMO = 1.35;
    private static final int MAX_REGISTROS_TENTATIVA = 12;

    // Faixas de potência para vencer o atrito sem iniciar com excesso.
    private static final double POTENCIA_RANGE_LONGE = 0.45;
    private static final double POTENCIA_RANGE_MEDIA = 0.35;
    private static final double POTENCIA_RANGE_PERTO = 0.30;

    // A ré manual funciona com 0,50. Usa-se o mesmo valor no ajuste
    // automático próximo para evitar ficar no limiar do atrito.
    private static final double POTENCIA_RE_PERTO = 0.50;

    private static final double ERRO_RANGE_GRANDE_IN = 6.0;
    private static final double ERRO_RANGE_MEDIO_IN = 2.0;
    // Nesta etapa o robô ainda não corrige o bearing automaticamente.
    // Portanto, não deve deslocar se a Hive estiver muito fora do centro.
    private static final double BEARING_MAXIMO_DESLOCAMENTO_GRAUS = 8.0;

    private static final double POTENCIA_MANUAL = 0.50;
    private static final double TIMEOUT_TOTAL_S = 8.0;

    // Segurança: durante perda momentânea, o robô para e aguarda.
    private static final double TEMPO_PERDA_TOLERADA_S = 0.35;
    private static final int CICLOS_ESTAVEIS_NECESSARIOS = 2;
    private static final int CICLOS_REAQUISICAO_NECESSARIOS = 2;

    private enum Estado {
        MANUAL,
        PROCURANDO_ALVO,
        DESLOCANDO,
        AJUSTE_FINAL,
        PLANEJANDO_PULSO,
        EXECUTANDO_PULSO,
        FINALIZANDO_PULSO,
        CONFIRMANDO_RANGE,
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
    private final ElapsedTime cronometroPid = new ElapsedTime();
    private final ElapsedTime cronometroPulso = new ElapsedTime();

    private Estado estado = Estado.MANUAL;
    private boolean ultimoA;
    private boolean ultimoB;
    private boolean ultimoX;
    private double rangeAlvoAtual = RANGE_SHOOTER_B_IN;
    private String shooterAtual = "B";
    private int ciclosEstaveis;
    private double ultimoRange = Double.NaN;
    private double ultimoBearing = Double.NaN;
    private double rangeFiltrado = Double.NaN;
    private double comandoAvancoAtual;
    private double erroAnteriorPid;
    private double integralPid;
    private int ciclosAlvoValido;
    private double comandoPulso;
    private double duracaoPulsoS;
    private int ciclosConfirmacaoPulso;
    private double fatorPulsoAvanco = 1.0;
    private double fatorPulsoRe = 1.0;
    private double rangeInicialTentativa = Double.NaN;
    private double rangeInicioPulso = Double.NaN;
    private double erroInicioPulso = Double.NaN;
    private int pulsosTentativa;
    private long numeroTentativa;
    private boolean tentativaRegistrada;

    private final double[] historicoRangeInicial =
            new double[MAX_REGISTROS_TENTATIVA];
    private final double[] historicoRangeFinal =
            new double[MAX_REGISTROS_TENTATIVA];
    private final int[] historicoPulsos =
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
        telemetry.addLine("ETAPA 4A - DISTANCIA APRILTAG");
        telemetry.addLine("A = manual / parada");
        telemetry.addLine("B = automático Shooter B / 62,2 in");
        telemetry.addLine("X = automático Shooter X / 54,0 in");
        telemetry.addLine("Stick esquerdo = controle manual");
        telemetry.addLine("B novamente durante automático = parada");
        telemetry.addData("Shooter selecionado", "%s - %.1f in",
                shooterAtual, rangeAlvoAtual);
        telemetry.addData("Tolerância / reativação", "%.1f / %.1f in",
                TOLERANCIA_RANGE_IN, REATIVACAO_RANGE_IN);
        telemetry.update();
    }

    @Override
    public void start() {
        estado = Estado.MANUAL;
        ultimoA = false;
        ultimoB = false;
        ultimoX = false;
        ciclosEstaveis = 0;
        ultimoRange = Double.NaN;
        ultimoBearing = Double.NaN;
        rangeFiltrado = Double.NaN;
        comandoAvancoAtual = 0.0;
        erroAnteriorPid = 0.0;
        integralPid = 0.0;
        ciclosAlvoValido = 0;
        comandoPulso = 0.0;
        duracaoPulsoS = 0.0;
        ciclosConfirmacaoPulso = 0;
        fatorPulsoAvanco = 1.0;
        fatorPulsoRe = 1.0;
        numeroTentativa = 0;
        limparHistorico();
        cronometroPulso.reset();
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
            executarTelemetriaBase("FALHA - pressione B");
        } else {
            executarAutomatico();
        }

        telemetry.update();
    }

    private void processarBotoes() {
        if (gamepad1.a && !ultimoA
                && estado != Estado.MANUAL) {
            voltarParaManual();
        }

        if (gamepad1.x && !ultimoX
                && (estado == Estado.MANUAL || estado == Estado.FALHA)) {
            selecionarShooterX();
            if (estado == Estado.MANUAL) {
                iniciarAutomatico();
            } else {
                voltarParaManual();
            }
        }

        if (gamepad1.b && !ultimoB) {
            if (estado == Estado.MANUAL) {
                selecionarShooterB();
                iniciarAutomatico();
            } else if (estado != Estado.FALHA) {
                voltarParaManual();
            }
        }

        ultimoA = gamepad1.a;
        ultimoB = gamepad1.b;
        ultimoX = gamepad1.x;
    }

    private void selecionarShooterX() {
        rangeAlvoAtual = RANGE_SHOOTER_X_IN;
        shooterAtual = "X";
    }

    private void selecionarShooterB() {
        rangeAlvoAtual = RANGE_SHOOTER_B_IN;
        shooterAtual = "B";
    }

    private void iniciarAutomatico() {
        estado = Estado.PROCURANDO_ALVO;
        ciclosEstaveis = 0;
        ultimoRange = Double.NaN;
        ultimoBearing = Double.NaN;
        rangeFiltrado = Double.NaN;
        comandoAvancoAtual = 0.0;
        erroAnteriorPid = 0.0;
        integralPid = 0.0;
        ciclosAlvoValido = 0;
        comandoPulso = 0.0;
        duracaoPulsoS = 0.0;
        ciclosConfirmacaoPulso = 0;
        numeroTentativa++;
        rangeInicialTentativa = Double.NaN;
        rangeInicioPulso = Double.NaN;
        erroInicioPulso = Double.NaN;
        pulsosTentativa = 0;
        tentativaRegistrada = false;
        cronometroAutomatico.reset();
        cronometroPerda.reset();
        cronometroRampa.reset();
        cronometroPid.reset();
        cronometroPulso.reset();
        parar();
    }

    private void voltarParaManual() {
        registrarTentativa(ultimoRange);
        estado = Estado.MANUAL;
        ciclosEstaveis = 0;
        parar();
    }

    private void executarAutomatico() {
        if (cronometroAutomatico.seconds() >= TIMEOUT_TOTAL_S) {
            estado = Estado.FALHA;
            parar();
            registrarTentativa(ultimoRange);
            telemetry.addData("Automático", "TIMEOUT");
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

        if (Double.isNaN(rangeFiltrado)) {
            rangeFiltrado = rangeBruto;
        } else {
            rangeFiltrado += ALFA_FILTRO_RANGE
                    * (rangeBruto - rangeFiltrado);
        }
        ultimoRange = rangeFiltrado;
        ultimoBearing = alvo.ftcPose.bearing;

        if (Math.abs(ultimoBearing)
                > BEARING_MAXIMO_DESLOCAMENTO_GRAUS) {
            parar();
            estado = Estado.PROCURANDO_ALVO;
            telemetry.addData("Estado", "AGUARDANDO CENTRALIZAÇÃO");
            adicionarTelemetriaRange(rangeBruto, 0.0);
            telemetry.addLine("Base parada: centralize a Hive manualmente");
            return;
        }

        double erroRange = rangeAlvoAtual - ultimoRange;
        double moduloErro = Math.abs(erroRange);

        if (estado == Estado.ALINHADO
                && moduloErro <= REATIVACAO_RANGE_IN) {
            parar();
            registrarTentativa(ultimoRange);
            adicionarTelemetriaRange(rangeBruto, 0.0);
            telemetry.addData("Estado", "ALINHADO - histerese");
            return;
        }

        if (estado == Estado.EXECUTANDO_PULSO) {
            if (cronometroPulso.seconds() < duracaoPulsoS) {
                aplicarDeslocamentoSuave(comandoPulso);
                adicionarTelemetriaRange(rangeBruto, comandoPulso);
                return;
            }
            estado = Estado.FINALIZANDO_PULSO;
            cronometroPulso.reset();
        }

        if (estado == Estado.FINALIZANDO_PULSO) {
            aplicarDeslocamentoSuave(0.0);
            if (cronometroPulso.seconds() < RAMPA_FINAL_PULSO_S) {
                adicionarTelemetriaRange(rangeBruto, 0.0);
                return;
            }
            parar();
            estado = Estado.CONFIRMANDO_RANGE;
            ciclosConfirmacaoPulso = 0;
        }

        if (estado == Estado.CONFIRMANDO_RANGE) {
            parar();
            ciclosConfirmacaoPulso++;
            adicionarTelemetriaRange(rangeBruto, 0.0);
            telemetry.addData("Confirmação do pulso", "%d/%d",
                    ciclosConfirmacaoPulso, CICLOS_CONFIRMACAO_PULSO);
            if (ciclosConfirmacaoPulso < CICLOS_CONFIRMACAO_PULSO) {
                return;
            }
            atualizarCalibracaoPulso(ultimoRange);
            estado = Estado.PLANEJANDO_PULSO;
        }

        if (moduloErro <= TOLERANCIA_RANGE_IN) {
            parar();
            estado = Estado.ALINHADO;
            registrarTentativa(ultimoRange);
            adicionarTelemetriaRange(rangeBruto, 0.0);
            telemetry.addData("Estado", "ALINHADO");
            return;
        }

        comandoPulso = calcularAvancoRange(erroRange);
        duracaoPulsoS = calcularDuracaoPulso(moduloErro);
        rangeInicioPulso = ultimoRange;
        erroInicioPulso = erroRange;
        pulsosTentativa++;
        ciclosConfirmacaoPulso = 0;
        cronometroPulso.reset();
        cronometroRampa.reset();
        estado = Estado.EXECUTANDO_PULSO;
        aplicarDeslocamentoSuave(comandoPulso);
        adicionarTelemetriaRange(rangeBruto, comandoPulso);
    }

    private double calcularDuracaoPulso(double moduloErro) {
        double duracaoBase;
        if (moduloErro > 8.0) {
            duracaoBase = PULSO_LONGE_S;
        } else if (moduloErro > 3.0) {
            duracaoBase = PULSO_MEDIO_S;
        } else {
            duracaoBase = PULSO_PERTO_S;
        }

        double fator = comandoPulso > 0.0
                ? fatorPulsoAvanco
                : fatorPulsoRe;
        return Range.clip(duracaoBase * fator,
                PULSO_PERTO_S * FATOR_PULSO_MINIMO,
                PULSO_LONGE_S * FATOR_PULSO_MAXIMO);
    }

    private void atualizarCalibracaoPulso(double rangeFinal) {
        if (Double.isNaN(rangeInicioPulso)
                || Double.isNaN(erroInicioPulso)) {
            return;
        }

        double erroFinal = rangeAlvoAtual - rangeFinal;
        double deslocamento = Math.abs(rangeInicioPulso - rangeFinal);
        if (deslocamento < 0.25) {
            return;
        }

        double fatorAtual = comandoPulso > 0.0
                ? fatorPulsoAvanco
                : fatorPulsoRe;

        // Se cruzou o alvo, o próximo pulso nessa direção deve ser menor.
        if (erroInicioPulso * erroFinal < 0.0) {
            fatorAtual *= 1.0 - ALFA_CALIBRACAO_PULSO;
            // Se ainda está fora da tolerância sem cruzar, aumenta moderadamente.
        } else if (Math.abs(erroFinal) > TOLERANCIA_RANGE_IN) {
            fatorAtual *= 1.0 + AJUSTE_CALIBRACAO_PULSO;
        } else {
            fatorAtual *= 0.98;
        }

        fatorAtual = Range.clip(fatorAtual,
                FATOR_PULSO_MINIMO, FATOR_PULSO_MAXIMO);
        if (comandoPulso > 0.0) {
            fatorPulsoAvanco = fatorAtual;
        } else {
            fatorPulsoRe = fatorAtual;
        }
    }

    private void registrarTentativa(double rangeFinal) {
        if (tentativaRegistrada || Double.isNaN(rangeInicialTentativa)) {
            return;
        }

        if (historicoPulsos[MAX_REGISTROS_TENTATIVA - 1] != 0) {
            for (int i = 1; i < MAX_REGISTROS_TENTATIVA; i++) {
                historicoRangeInicial[i - 1] = historicoRangeInicial[i];
                historicoRangeFinal[i - 1] = historicoRangeFinal[i];
                historicoPulsos[i - 1] = historicoPulsos[i];
                historicoShooter[i - 1] = historicoShooter[i];
            }
        }

        int indice = 0;
        while (indice < MAX_REGISTROS_TENTATIVA
                && historicoPulsos[indice] != 0) {
            indice++;
        }
        indice = Math.min(indice, MAX_REGISTROS_TENTATIVA - 1);
        historicoRangeInicial[indice] = rangeInicialTentativa;
        historicoRangeFinal[indice] = rangeFinal;
        historicoPulsos[indice] = pulsosTentativa;
        historicoShooter[indice] = shooterAtual;
        tentativaRegistrada = true;
    }

    private void limparHistorico() {
        for (int i = 0; i < MAX_REGISTROS_TENTATIVA; i++) {
            historicoRangeInicial[i] = Double.NaN;
            historicoRangeFinal[i] = Double.NaN;
            historicoPulsos[i] = 0;
            historicoShooter[i] = "";
        }
    }

    private void adicionarTelemetriaRange(double rangeBruto,
                                          double comando) {
        telemetry.addData("Estado", "%s | %s", estado, shooterAtual);
        telemetry.addData("Alvo", "%.1f in | Range %.1f bruto %.1f",
                rangeAlvoAtual, ultimoRange, rangeBruto);
        telemetry.addData("Erro", "%.1f in | Bearing %.1f graus",
                rangeAlvoAtual - ultimoRange, ultimoBearing);
        telemetry.addData("Pulso", "%d | cmd %.2f | %.2f s",
                pulsosTentativa, comando, duracaoPulsoS);
        telemetry.addData("Tentativa", "%d | %.1f -> %.1f in",
                numeroTentativa, rangeInicialTentativa, ultimoRange);
        telemetry.addData("Fator A/R", "%.2f / %.2f",
                fatorPulsoAvanco, fatorPulsoRe);
    }

    private void tratarPerdaTemporaria() {
        parar();
        estado = Estado.PROCURANDO_ALVO;
        ciclosAlvoValido = 0;
        rangeFiltrado = Double.NaN;
        erroAnteriorPid = 0.0;
        integralPid = 0.0;

        double tempoPerda = cronometroPerda.seconds();
        if (tempoPerda >= TEMPO_PERDA_TOLERADA_S) {
            estado = Estado.FALHA;
            registrarTentativa(ultimoRange);
            telemetry.addData("Estado", "FALHA - AprilTag perdida");
            telemetry.addData("Tempo sem alvo", "%.2f s", tempoPerda);
        } else {
            telemetry.addData("Estado", "AGUARDANDO REAQUISIÇÃO");
            telemetry.addData("Tempo sem alvo", "%.2f / %.2f s",
                    tempoPerda, TEMPO_PERDA_TOLERADA_S);
            telemetry.addLine("Base parada por segurança");
        }
    }

    private double calcularAvancoRange(double erroRange) {
        double erroControle = aplicarDeadband(erroRange);
        if (erroControle == 0.0) {
            return 0.0;
        }

        if (USAR_PID_RANGE) {
            return calcularAvancoPid(erroControle);
        }

        double moduloErro = Math.abs(erroControle);
        double moduloPotencia;

        if (moduloErro > ERRO_RANGE_GRANDE_IN) {
            moduloPotencia = POTENCIA_RANGE_LONGE;
        } else if (moduloErro > ERRO_RANGE_MEDIO_IN) {
            moduloPotencia = POTENCIA_RANGE_MEDIA;
        } else {
            moduloPotencia = POTENCIA_RANGE_PERTO;
        }

        // erroRange positivo significa que o robô está perto demais e precisa
        // recuar. Usa uma potência específica para evitar empacar no limiar.
        if (erroControle > 0.0 && moduloErro <= ERRO_RANGE_MEDIO_IN) {
            moduloPotencia = POTENCIA_RE_PERTO;
        }

        // Com a base validada, avanco positivo significa avanço físico.
        // Como erroRange = alvo - range:
        // range maior que o alvo -> erro negativo -> avançar positivo.
        // range menor que o alvo -> erro positivo -> recuar negativo.
        return -Math.copySign(moduloPotencia, erroControle);
    }

    private double aplicarDeadband(double erroRange) {
        if (Math.abs(erroRange) <= DEADBAND_RANGE_IN) {
            return 0.0;
        }
        return erroRange - Math.copySign(DEADBAND_RANGE_IN, erroRange);
    }

    private double calcularAvancoPid(double erro) {
        double dt = Math.max(0.01, cronometroPid.seconds());
        cronometroPid.reset();

        integralPid += erro * dt;
        integralPid = Range.clip(integralPid, -10.0, 10.0);
        double derivada = (erro - erroAnteriorPid) / dt;
        erroAnteriorPid = erro;

        double saida = PID_KP_RANGE * erro
                + PID_KI_RANGE * integralPid
                + PID_KD_RANGE * derivada;
        double modulo = Math.abs(saida);
        modulo = Math.max(PID_POTENCIA_MINIMA, modulo);
        modulo = Math.min(PID_POTENCIA_MAXIMA, modulo);
        return -Math.copySign(modulo, saida);
    }

    private void aplicarDeslocamentoSuave(double avancoAlvo) {
        double dt = Math.max(0.01, cronometroRampa.seconds());
        cronometroRampa.reset();
        double variacaoMaxima = RAMPA_MAX_VARIACAO_POR_S * dt;
        double diferenca = avancoAlvo - comandoAvancoAtual;

        if (Math.abs(diferenca) <= variacaoMaxima) {
            comandoAvancoAtual = avancoAlvo;
        } else {
            comandoAvancoAtual += Math.copySign(variacaoMaxima, diferenca);
        }

        aplicarDeslocamentoDireto(comandoAvancoAtual);
    }

    private void aplicarDeslocamentoDireto(double avanco) {
        // Nesta etapa não há giro automático:
        // potência física esquerda = potência física direita = avanco.
        double fisicaEsq = Range.clip(avanco, -1.0, 1.0);
        double fisicaDir = Range.clip(avanco, -1.0, 1.0);

        // O motor esquerdo está REVERSE no SDK.
        motorEsq.setPower(-fisicaEsq);
        motorDir.setPower(fisicaDir);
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
        double erroRange = rangeAlvoAtual - range;

        ultimoRange = range;
        ultimoBearing = bearing;

        telemetry.addData("Range", "%.1f in | alvo %.1f | erro %.1f",
                range, rangeAlvoAtual, erroRange);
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