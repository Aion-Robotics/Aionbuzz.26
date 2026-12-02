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

@TeleOp
public class AlignE4 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // Deve ser calibrado na posição em que o tiro funciona melhor. Alterar para 60,0 com o suporte de câmera
    private static final double RANGE_ALVO_IN = 59.3;
    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double REATIVACAO_RANGE_IN = 3.0;
    private static final double ALFA_FILTRO_RANGE = 0.50;
    private static final double DEADBAND_RANGE_IN = 1.0;

    // Estratégias experimentais: testar uma por vez.
    private static final boolean USAR_PID_RANGE = false;
    private static final double RAMPA_MAX_VARIACAO_POR_S = 2.5;
    private static final double PID_KP_RANGE = 0.030;
    private static final double PID_KI_RANGE = 0.000;
    private static final double PID_KD_RANGE = 0.006;
    private static final double PID_POTENCIA_MINIMA = 0.30;
    private static final double PID_POTENCIA_MAXIMA = 0.50;
    private static final double PULSO_LONGE_S = 0.20;
    private static final double PULSO_MEDIO_S = 0.14;
    private static final double PULSO_PERTO_S = 0.10;
    private static final double RAMPA_FINAL_PULSO_S = 0.20;
    private static final int CICLOS_CONFIRMACAO_PULSO = 2;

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
        telemetry.addLine("A = automático por range");
        telemetry.addLine("Stick esquerdo = controle manual");
        telemetry.addLine("B = parada e retorno ao manual");
        telemetry.addData("Range alvo", "%.1f in", RANGE_ALVO_IN);
        telemetry.addData("Tolerância / reativação", "%.1f / %.1f in",
                TOLERANCIA_RANGE_IN, REATIVACAO_RANGE_IN);
        telemetry.update();
    }

    @Override
    public void start() {
        estado = Estado.MANUAL;
        ultimoA = false;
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
        cronometroPulso.reset();
        parar();
    }

    @Override
    public void loop() {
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
        if (gamepad1.a && !ultimoA) {
            if (estado == Estado.MANUAL || estado == Estado.FALHA) {
                iniciarAutomatico();
            } else {
                voltarParaManual();
            }
        }

        if (gamepad1.b) {
            voltarParaManual();
        }

        ultimoA = gamepad1.a;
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
        cronometroAutomatico.reset();
        cronometroPerda.reset();
        cronometroRampa.reset();
        cronometroPid.reset();
        cronometroPulso.reset();
        parar();
    }

    private void voltarParaManual() {
        estado = Estado.MANUAL;
        ciclosEstaveis = 0;
        parar();
    }

    private void executarAutomatico() {
        if (cronometroAutomatico.seconds() >= TIMEOUT_TOTAL_S) {
            estado = Estado.FALHA;
            parar();
            telemetry.addData("Automático", "TIMEOUT");
            return;
        }

        AprilTagDetection alvo = encontrarMelhorCluster();
        if (alvo == null || alvo.ftcPose == null) {
            tratarPerdaTemporaria();
            return;
        }

        cronometroPerda.reset();
        ciclosAlvoValido++;
        if (ciclosAlvoValido < CICLOS_REAQUISICAO_NECESSARIOS) {
            parar();
            telemetry.addData("Estado", "CONFIRMANDO REAQUISIÇÃO");
            telemetry.addData("Frames válidos", "%d/%d",
                    ciclosAlvoValido, CICLOS_REAQUISICAO_NECESSARIOS);
            return;
        }

        double rangeBruto = alvo.ftcPose.range;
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

        double erroRange = RANGE_ALVO_IN - ultimoRange;
        double moduloErro = Math.abs(erroRange);

        if (estado == Estado.ALINHADO
                && moduloErro <= REATIVACAO_RANGE_IN) {
            parar();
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
            estado = Estado.PLANEJANDO_PULSO;
        }

        if (moduloErro <= TOLERANCIA_RANGE_IN) {
            parar();
            estado = Estado.ALINHADO;
            adicionarTelemetriaRange(rangeBruto, 0.0);
            telemetry.addData("Estado", "ALINHADO");
            return;
        }

        comandoPulso = calcularAvancoRange(erroRange);
        duracaoPulsoS = calcularDuracaoPulso(moduloErro);
        ciclosConfirmacaoPulso = 0;
        cronometroPulso.reset();
        cronometroRampa.reset();
        estado = Estado.EXECUTANDO_PULSO;
        aplicarDeslocamentoSuave(comandoPulso);
        adicionarTelemetriaRange(rangeBruto, comandoPulso);
    }

    private double calcularDuracaoPulso(double moduloErro) {
        if (moduloErro > 8.0) {
            return PULSO_LONGE_S;
        }
        if (moduloErro > 3.0) {
            return PULSO_MEDIO_S;
        }
        return PULSO_PERTO_S;
    }

    private void adicionarTelemetriaRange(double rangeBruto,
                                          double comando) {
        telemetry.addData("Modo", "AUTOMÁTICO - PULSOS");
        telemetry.addData("Estado", estado);
        telemetry.addData("Range", "%.2f in", ultimoRange);
        telemetry.addData("Range bruto", "%.2f in", rangeBruto);
        telemetry.addData("Erro range", "%.2f in", RANGE_ALVO_IN - ultimoRange);
        telemetry.addData("Bearing", "%.2f graus", ultimoBearing);
        telemetry.addData("Comando pulso", "%.2f", comando);
        telemetry.addData("Duração pulso", "%.2f s", duracaoPulsoS);
        telemetry.addData("Tempo automático", "%.2f / %.2f s",
                cronometroAutomatico.seconds(), TIMEOUT_TOTAL_S);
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

        telemetry.addData("Modo", "MANUAL");
        telemetry.addData("Stick frente", "%.2f", comandoFrente);
        telemetry.addData("Stick giro", "%.2f", comandoGiro);
        telemetry.addData("Potência física esquerda", "%.3f", fisicaEsq);
        telemetry.addData("Potência física direita", "%.3f", fisicaDir);
    }

    private void mostrarPoseAprilTagManual() {
        AprilTagDetection alvo = encontrarMelhorCluster();

        if (alvo == null || alvo.ftcPose == null) {
            telemetry.addData("AprilTag manual", "SEM ALVO");
            return;
        }

        double range = alvo.ftcPose.range;
        double bearing = alvo.ftcPose.bearing;
        double erroRange = RANGE_ALVO_IN - range;

        ultimoRange = range;
        ultimoBearing = bearing;

        telemetry.addData("AprilTag manual", "DETECTADA");
        telemetry.addData("Range manual", "%.2f in", range);
        telemetry.addData("Bearing manual", "%.2f graus", bearing);
        telemetry.addData("Range alvo", "%.2f in", RANGE_ALVO_IN);
        telemetry.addData("Erro range", "%.2f in", erroRange);
        telemetry.addLine("Pare na posição segura e anote o Range manual");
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
