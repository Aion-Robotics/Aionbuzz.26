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
public class AlignE3 extends OpMode {

    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // Será alterado somente se o giro físico ocorrer no sentido contrário.
    private static final double SINAL_GIRO = 1.0;
    private static final double KP_GIRO = 0.035;
    // Controle proporcional com amortecimento derivativo filtrado.
    private static final double KI_GIRO = 0.0;
    private static final double KD_GIRO = 0.002;
    // Potência mínima validada para vencer o atrito da base.
    private static final double POTENCIA_ARRANQUE_GIRO = 0.25;
    private static final double POTENCIA_MANUTENCAO_GIRO = 0.20;
    private static final double POTENCIA_MAXIMA_GIRO = 0.30;
    private static final double RAMPA_SUBIDA_GIRO_POR_S = 0.30;
    private static final double RAMPA_DESCIDA_GIRO_POR_S = 0.40;
    private static final double VELOCIDADE_MINIMA_TICKS_S = 10.0;
    private static final double TEMPO_DETECCAO_PARADO_S = 0.15;
    private static final double LIMIAR_STALL_GRAUS = 2.0;
    private static final double ERRO_POTENCIA_MAXIMA_GRAUS = 10.0;
    private static final boolean RECUPERACAO_STALL_ATIVA = false;
    private static final double LIMITE_INTEGRAL_GIRO = 20.0;
    private static final double POTENCIA_MANUAL_TESTE = 0.50;
    // Como a base precisa de pelo menos 0.25 para se mover, uma zona
    // ligeiramente maior evita microcorreções e tremores no alvo.
    private static final double TOLERANCIA_BEARING = 0.80;
    private static final double TOLERANCIA_REATIVACAO = 1.20;
    private static final double TIMEOUT_GIRO_SEGUNDOS = 5.0;
    private static final int CICLOS_ESTAVEIS_NECESSARIOS = 2;
    private static final int JANELA_MEDIA_BEARING = 5;
    private static final double PESO_DERIVADA_ATUAL = 0.20;
    private static final double LIMITE_DERIVADA_GRAUS_S = 30.0;

    // Desativado nesta etapa. O offset só deve ser calibrado depois que
    // o robô comprovar que gira fisicamente no sentido correto.
    private static final double OFFSET_BEARING_GRAUS = 0.0;

    private DcMotor motorDir;
    private DcMotor motorEsq;
    private AprilTagProcessor processor;
    private VisionPortal visionPortal;
    private final ElapsedTime cronometroGiro = new ElapsedTime();
    private final ElapsedTime relogioPID = new ElapsedTime();
    private final ElapsedTime relogioMovimento = new ElapsedTime();

    private boolean giroAtivo;
    private boolean ultimoA;
    private int ciclosBearingEstaveis;
    private boolean bearingSuavizadoValido;
    private double bearingSuavizado;
    private boolean zonaParadaAtiva;
    private boolean erroAngularPequeno;
    private final double[] historicoBearing =
            new double[JANELA_MEDIA_BEARING];
    private int indiceHistoricoBearing;
    private double erroGiroAnterior;
    private double derivadaGiroFiltrada;
    private double integralGiro;
    private double giroAnterior;
    private boolean pidInicializado;
    private double giroAplicadoAnterior;
    private boolean giroAplicadoValido;
    private double tempoBaixaVelocidade;
    private double velocidadeEncoder;
    private int ultimaPosicaoEsq;
    private int ultimaPosicaoDir;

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
        telemetry.addLine("ETAPA 3C - PID GIRO APRILTAG");
        telemetry.addLine("A = ativa/desativa o automático");
        telemetry.addLine("Stick esquerdo = avanço/ré e giro manual");
        telemetry.addLine("B = parada imediata");
        telemetry.addData("Kp", KP_GIRO);
        telemetry.addData("Ki", KI_GIRO);
        telemetry.addData("Kd", KD_GIRO);
        telemetry.addData("Potência arranque giro", POTENCIA_ARRANQUE_GIRO);
        telemetry.addData("Potência manutenção giro", POTENCIA_MANUTENCAO_GIRO);
        telemetry.addData("Potência máxima giro", POTENCIA_MAXIMA_GIRO);
        telemetry.addData("Rampa subida", "%.2f/s",
                RAMPA_SUBIDA_GIRO_POR_S);
        telemetry.addData("Rampa descida", "%.2f/s",
                RAMPA_DESCIDA_GIRO_POR_S);
        telemetry.addData("Velocidade mínima encoder", VELOCIDADE_MINIMA_TICKS_S);
        telemetry.addData("Limiar stall", LIMIAR_STALL_GRAUS);
        telemetry.addData("Recuperação stall", RECUPERACAO_STALL_ATIVA
                ? "ATIVA" : "DESATIVADA - diagnóstico");
        telemetry.addData("Erro potência máxima", ERRO_POTENCIA_MAXIMA_GRAUS);
        telemetry.addData("Janela média bearing", JANELA_MEDIA_BEARING);
        telemetry.addData("Peso derivada atual", PESO_DERIVADA_ATUAL);
        telemetry.addData("Parada / reativação", "%.2f / %.2f graus",
                TOLERANCIA_BEARING, TOLERANCIA_REATIVACAO);
        telemetry.addData("Potência máxima manual", POTENCIA_MANUAL_TESTE);
        telemetry.addData("Offset bearing", OFFSET_BEARING_GRAUS);
        telemetry.update();
    }

    @Override
    public void start() {
        giroAtivo = false;
        ultimoA = false;
        ciclosBearingEstaveis = 0;
        bearingSuavizadoValido = false;
        bearingSuavizado = 0.0;
        indiceHistoricoBearing = 0;
        zonaParadaAtiva = false;
        erroAngularPequeno = false;
        resetarPID();
        resetarControleFisico();
        cronometroGiro.reset();
        relogioPID.reset();
        parar();
    }

    @Override
    public void loop() {
        processarBotao();

        if (giroAtivo && cronometroGiro.seconds() >= TIMEOUT_GIRO_SEGUNDOS) {
            giroAtivo = false;
            bearingSuavizadoValido = false;
            zonaParadaAtiva = false;
            erroAngularPequeno = false;
            resetarPID();
            resetarControleFisico();
            parar();
        }

        AprilTagDetection alvo = encontrarMelhorCluster();

        if (!giroAtivo) {
            executarControleManual();
        } else if (alvo == null || alvo.ftcPose == null) {
            bearingSuavizadoValido = false;
            zonaParadaAtiva = false;
            erroAngularPequeno = false;
            resetarPID();
            resetarControleFisico();
            parar();
            telemetry.addData("Modo", "SEM ALVO - PARADO");
        } else {
            double bearingBruto = alvo.ftcPose.bearing;
            double bearingCorrigido = corrigirBearing(bearingBruto);
            bearingSuavizado = suavizarBearing(bearingCorrigido);
            double deltaTime = relogioPID.seconds();
            relogioPID.reset();

            double moduloBearing = Math.abs(bearingSuavizado);
            erroAngularPequeno = moduloBearing
                    <= LIMIAR_STALL_GRAUS;
            double giro;
            if (zonaParadaAtiva
                    && moduloBearing < TOLERANCIA_REATIVACAO) {
                giro = 0.0;
                ciclosBearingEstaveis++;
                resetarPID();
                resetarControleFisico();
                parar();
                telemetry.addLine("Histerese: zona de parada");
            } else if (!zonaParadaAtiva
                    && moduloBearing <= TOLERANCIA_BEARING) {
                zonaParadaAtiva = true;
                ciclosBearingEstaveis++;
                giro = 0.0;
                resetarPID();
                resetarControleFisico();
                parar();
                telemetry.addLine("Histerese: entrou na zona de parada");
            } else {
                zonaParadaAtiva = false;
                ciclosBearingEstaveis = 0;
                double giroPID = calcularGiroPID(
                        bearingSuavizado, deltaTime);
                double potenciaPerfil = calcularPotenciaPerfil(
                        moduloBearing);
                double potenciaSolicitada = Math.max(
                        Math.abs(giroPID), potenciaPerfil);
                giro = Math.copySign(
                        potenciaSolicitada, bearingSuavizado)
                        * SINAL_GIRO;
                giro = aplicarGiroComRampa(
                        giro, deltaTime, erroAngularPequeno);
                telemetry.addData("Potência perfil", "%.3f",
                        potenciaPerfil);
            }

            if (zonaParadaAtiva) {
                telemetry.addData("Dentro da tolerância", "%d/%d",
                        ciclosBearingEstaveis,
                        CICLOS_ESTAVEIS_NECESSARIOS);
                if (ciclosBearingEstaveis >= CICLOS_ESTAVEIS_NECESSARIOS) {
                    giroAtivo = false;
                    bearingSuavizadoValido = false;
                    zonaParadaAtiva = false;
                    telemetry.addLine("Alinhamento angular concluído");
                }
            }

            telemetry.addData("Modo", "GIRO PID AUTOMÁTICO");
            telemetry.addData("Bearing bruto", "%.2f graus", bearingBruto);
            telemetry.addData("Offset bearing", "%.2f graus",
                    OFFSET_BEARING_GRAUS);
            telemetry.addData("Bearing corrigido", "%.2f graus",
                    bearingCorrigido);
            telemetry.addData("Bearing suavizado", "%.2f graus",
                    bearingSuavizado);
            telemetry.addData("Range", "%.2f in", alvo.ftcPose.range);
            telemetry.addData("Giro aplicado", "%.3f", giro);
            telemetry.addData("Regime", erroAngularPequeno
                    ? "STALL PERMITIDO - aproximação final"
                    : "PERFIL CONTÍNUO - sem stall");
            telemetry.addData("Erro PID", "%.3f", bearingSuavizado);
            telemetry.addData("Ciclos estáveis", "%d/%d",
                    ciclosBearingEstaveis,
                    CICLOS_ESTAVEIS_NECESSARIOS);
            telemetry.addData("Comando lógico esquerda", "%.3f", -giro);
            telemetry.addData("Comando lógico direita", "%.3f", -giro);
            telemetry.addData("Potência física esquerda", "%.3f", giro);
            telemetry.addData("Potência física direita", "%.3f", -giro);
        }

        telemetry.addData("Giro ativo", giroAtivo);
        telemetry.addData("Tempo de giro", "%.2f / %.2f s",
                cronometroGiro.seconds(), TIMEOUT_GIRO_SEGUNDOS);
        telemetry.addData("Teste manual", "stick esquerdo ativo quando automático desligado");
        telemetry.update();
    }

    private void processarBotao() {
        if (gamepad1.a && !ultimoA) {
            giroAtivo = !giroAtivo;
            if (giroAtivo) {
                ciclosBearingEstaveis = 0;
                bearingSuavizadoValido = false;
                zonaParadaAtiva = false;
                resetarPID();
                cronometroGiro.reset();
            } else {
                ciclosBearingEstaveis = 0;
                bearingSuavizadoValido = false;
                zonaParadaAtiva = false;
                resetarPID();
                resetarControleFisico();
                parar();
            }
        }
        if (gamepad1.b) {
            giroAtivo = false;
            ciclosBearingEstaveis = 0;
            bearingSuavizadoValido = false;
            zonaParadaAtiva = false;
            resetarPID();
            resetarControleFisico();
            parar();
        }
        ultimoA = gamepad1.a;
    }

    private void executarControleManual() {
        double comandoFrente = -gamepad1.left_stick_y;
        double comandoGiro = -gamepad1.left_stick_x;

        if (gamepad1.b) {
            comandoFrente = 0.0;
            comandoGiro = 0.0;
        }

        double avanco = comandoFrente * POTENCIA_MANUAL_TESTE;
        double giro = comandoGiro * POTENCIA_MANUAL_TESTE;

        double potenciaFisicaEsq = Range.clip(
                avanco + giro, -1.0, 1.0);
        double potenciaFisicaDir = Range.clip(
                avanco - giro, -1.0, 1.0);

        // O motor esquerdo está REVERSE no SDK: inverter somente
        // o comando lógico desse lado.
        motorEsq.setPower(-potenciaFisicaEsq);
        motorDir.setPower(potenciaFisicaDir);

        telemetry.addData("Modo", "MANUAL");
        telemetry.addData("Stick frente", "%.2f", comandoFrente);
        telemetry.addData("Stick giro", "%.2f", comandoGiro);
        telemetry.addData("Potência física esquerda", "%.3f",
                potenciaFisicaEsq);
        telemetry.addData("Potência física direita", "%.3f",
                potenciaFisicaDir);
        telemetry.addData("Comando lógico esquerda", "%.3f",
                -potenciaFisicaEsq);
        telemetry.addData("Comando lógico direita", "%.3f",
                potenciaFisicaDir);
    }

    private double corrigirBearing(double bearingBruto) {
        return bearingBruto + OFFSET_BEARING_GRAUS;
    }

    private double suavizarBearing(double bearingAtual) {
        if (!bearingSuavizadoValido) {
            for (int i = 0; i < historicoBearing.length; i++) {
                historicoBearing[i] = bearingAtual;
            }
            indiceHistoricoBearing = 0;
            bearingSuavizadoValido = true;
        }

        historicoBearing[indiceHistoricoBearing] = bearingAtual;
        indiceHistoricoBearing = (indiceHistoricoBearing + 1)
                % historicoBearing.length;

        double soma = 0.0;
        for (double amostra : historicoBearing) {
            soma += amostra;
        }
        bearingSuavizado = soma / historicoBearing.length;
        return bearingSuavizado;
    }

    private double calcularPotenciaPerfil(double moduloErro) {
        double fator = Range.clip(
                (moduloErro - TOLERANCIA_BEARING)
                        / (ERRO_POTENCIA_MAXIMA_GRAUS
                        - TOLERANCIA_BEARING),
                0.0,
                1.0);

        return POTENCIA_MANUTENCAO_GIRO
                + fator * (POTENCIA_MAXIMA_GIRO
                - POTENCIA_MANUTENCAO_GIRO);
    }

    private double calcularGiroPID(double bearing, double deltaTime) {
        double erro = bearing;

        deltaTime = Range.clip(deltaTime, 0.01, 0.10);

        integralGiro += erro * deltaTime;
        integralGiro = Range.clip(
                integralGiro,
                -LIMITE_INTEGRAL_GIRO,
                LIMITE_INTEGRAL_GIRO);

        double derivada = 0.0;
        if (pidInicializado) {
            double derivadaBruta = (erro - erroGiroAnterior)
                    / deltaTime;
            derivadaBruta = Range.clip(
                    derivadaBruta,
                    -LIMITE_DERIVADA_GRAUS_S,
                    LIMITE_DERIVADA_GRAUS_S);
            derivadaGiroFiltrada = (1.0 - PESO_DERIVADA_ATUAL)
                    * derivadaGiroFiltrada
                    + PESO_DERIVADA_ATUAL * derivadaBruta;
            derivada = derivadaGiroFiltrada;
        }

        double saida = KP_GIRO * erro
                + KI_GIRO * integralGiro
                + KD_GIRO * derivada;

        erroGiroAnterior = erro;
        pidInicializado = true;

        saida = Range.clip(
                saida,
                -POTENCIA_MAXIMA_GIRO,
                POTENCIA_MAXIMA_GIRO);

        return saida * SINAL_GIRO;
    }

    private double aplicarGiroComRampa(double giroSolicitado,
                                       double deltaTime,
                                       boolean erroPequeno) {
        if (Math.abs(giroSolicitado) < 0.001) {
            resetarControleFisico();
            parar();
            return 0.0;
        }

        boolean mesmaDirecao = giroAplicadoValido
                && Math.signum(giroAplicadoAnterior)
                == Math.signum(giroSolicitado);
        boolean paradoFisicamente = RECUPERACAO_STALL_ATIVA
                && erroPequeno
                && detectarParadaFisica(deltaTime);

        double moduloSolicitado = Math.abs(giroSolicitado);
        double moduloAlvo;
        if (!mesmaDirecao || paradoFisicamente) {
            // Nova arrancada ou retomada após stall.
            moduloAlvo = Math.max(
                    moduloSolicitado, POTENCIA_ARRANQUE_GIRO);
        } else {
            // O robô já está se movendo: permite potência menor.
            moduloAlvo = Math.max(
                    moduloSolicitado, POTENCIA_MANUTENCAO_GIRO);
        }

        moduloAlvo = Range.clip(
                moduloAlvo, 0.0, POTENCIA_MAXIMA_GIRO);
        double alvo = Math.copySign(moduloAlvo, giroSolicitado);

        double aplicado;
        if (!giroAplicadoValido || !mesmaDirecao || paradoFisicamente) {
            aplicado = alvo;
        } else {
            aplicado = aproximarGiro(
                    giroAplicadoAnterior,
                    alvo,
                    deltaTime);
        }

        motorEsq.setPower(Range.clip(-aplicado, -1.0, 1.0));
        motorDir.setPower(Range.clip(-aplicado, -1.0, 1.0));
        giroAplicadoAnterior = aplicado;
        giroAplicadoValido = true;
        return aplicado;
    }

    private double aproximarGiro(double atual, double alvo,
                                 double deltaTime) {
        if (Math.signum(atual) != Math.signum(alvo)) {
            return alvo;
        }

        double dt = Range.clip(deltaTime, 0.01, 0.10);
        double diferenca = alvo - atual;
        double taxa = Math.abs(alvo) > Math.abs(atual)
                ? RAMPA_SUBIDA_GIRO_POR_S
                : RAMPA_DESCIDA_GIRO_POR_S;
        double passoMaximo = taxa * dt;

        if (Math.abs(diferenca) <= passoMaximo) {
            return alvo;
        }
        return atual + Math.copySign(passoMaximo, diferenca);
    }

    private boolean detectarParadaFisica(double deltaTime) {
        double dt = Range.clip(deltaTime, 0.01, 0.10);
        double deslocamento = (
                Math.abs(motorEsq.getCurrentPosition()
                        - ultimaPosicaoEsq)
                        + Math.abs(motorDir.getCurrentPosition()
                        - ultimaPosicaoDir)) / 2.0;
        velocidadeEncoder = deslocamento / dt;
        ultimaPosicaoEsq = motorEsq.getCurrentPosition();
        ultimaPosicaoDir = motorDir.getCurrentPosition();

        if (velocidadeEncoder < VELOCIDADE_MINIMA_TICKS_S
                && Math.abs(giroAplicadoAnterior)
                <= POTENCIA_MANUTENCAO_GIRO + 0.03) {
            tempoBaixaVelocidade += dt;
        } else {
            tempoBaixaVelocidade = 0.0;
        }

        return tempoBaixaVelocidade >= TEMPO_DETECCAO_PARADO_S;
    }

    private void resetarControleFisico() {
        giroAplicadoAnterior = 0.0;
        giroAplicadoValido = false;
        tempoBaixaVelocidade = 0.0;
        velocidadeEncoder = 0.0;
        ultimaPosicaoEsq = motorEsq.getCurrentPosition();
        ultimaPosicaoDir = motorDir.getCurrentPosition();
        relogioMovimento.reset();
    }

    private void resetarPID() {
        erroGiroAnterior = 0.0;
        derivadaGiroFiltrada = 0.0;
        integralGiro = 0.0;
        giroAnterior = 0.0;
        pidInicializado = false;
        relogioPID.reset();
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
