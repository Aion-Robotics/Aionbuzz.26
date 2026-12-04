package org.firstinspires.ftc.teamcode.Repository;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class AprilTagPoseAligner {

    public enum State {
        IDLE,
        ACQUIRING,
        MOVING,
        ALIGNED,
        LOST,
        FAILED,
        CANCELLED
    }

    private static final double TOLERANCIA_RANGE_IN = 2.0;
    private static final double DEADBAND_RANGE_IN = 1.0;
    private static final double ALFA_FILTRO_RANGE = 0.35;
    private static final double TOLERANCIA_BEARING_GRAUS = 0.80;
    private static final double REATIVACAO_BEARING_GRAUS = 1.20;
    private static final double BEARING_MAXIMO_GRAUS = 8.0;
    private static final int FRAMES_REAQUISICAO = 2;
    private static final int FRAMES_CONFIRMACAO_BEARING = 2;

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
    private static final double POTENCIA_MINIMA_GIRO = 0.14;
    private static final double POTENCIA_MAXIMA_RETENCAO_GIRO = 0.14;
    private static final double ERRO_GIRO_PERFIL_MEDIO_GRAUS = 4.0;
    private static final double ERRO_GIRO_PERFIL_FINAL_GRAUS = 1.5;
    private static final double RAMPA_AVANCO_POR_S = 5.5;
    private static final double RAMPA_GIRO_SUBIDA_POR_S = 8.0;
    private static final double RAMPA_GIRO_DESCIDA_POR_S = 3.5;
    private static final double TEMPO_JANELA_GIRO_S = 0.09;
    private static final double TEMPO_PERDA_TOLERADA_S = 0.35;
    private static final double TEMPO_TIMEOUT_S = 8.0;

    private static final int JANELA_MEDIA_BEARING = 5;

    private final DcMotor motorDir;
    private final DcMotor motorEsq;
    private final double[] historicoBearing =
            new double[JANELA_MEDIA_BEARING];

    private final ElapsedTime cronometro = new ElapsedTime();
    private final ElapsedTime cronometroPerda = new ElapsedTime();
    private final ElapsedTime cronometroControle = new ElapsedTime();
    private final ElapsedTime cronometroRampa = new ElapsedTime();
    private final ElapsedTime cronometroJanelaGiro = new ElapsedTime();

    private State state = State.IDLE;
    private double rangeAlvo;
    private double rangeFiltrado = Double.NaN;
    private double bearingFiltrado;
    private double comandoAvancoAtual;
    private double comandoGiroAtual;
    private double comandoAvancoAlvo;
    private double comandoGiroAlvo;
    private double erroRangeAnterior;
    private double erroBearingAnterior;
    private int indiceBearing;
    private int framesValidos;
    private int ciclosBearingDentro;
    private boolean bearingValido;
    private boolean bearingConfirmado;
    private boolean retencaoGiroAtiva;

    public AprilTagPoseAligner(DcMotor motorDir, DcMotor motorEsq) {
        this.motorDir = motorDir;
        this.motorEsq = motorEsq;
        this.motorEsq.setDirection(DcMotorSimple.Direction.REVERSE);
        this.motorDir.setDirection(DcMotorSimple.Direction.FORWARD);
        this.motorDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.motorEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        parar();
    }

    public void start(double rangeAlvoIn) {
        rangeAlvo = rangeAlvoIn;
        state = State.ACQUIRING;
        resetarControle();
        cronometro.reset();
        cronometroPerda.reset();
        cronometroControle.reset();
        cronometroRampa.reset();
        parar();
    }

    public void update(AprilTagDetection alvo) {
        if (state == State.IDLE || state == State.ALIGNED
                || state == State.FAILED || state == State.CANCELLED) {
            parar();
            return;
        }

        if (cronometro.seconds() >= TEMPO_TIMEOUT_S) {
            state = State.FAILED;
            parar();
            return;
        }

        if (alvo == null || alvo.ftcPose == null) {
            tratarPerda();
            return;
        }

        cronometroPerda.reset();
        framesValidos++;
        if (framesValidos < FRAMES_REAQUISICAO) {
            parar();
            return;
        }

        atualizarLeitura(alvo.ftcPose.range, alvo.ftcPose.bearing);

        if (cronometroControle.seconds() < INTERVALO_CONTROLE_S) {
            aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
            return;
        }

        double erroRange = rangeAlvo - rangeFiltrado;
        double moduloRange = Math.abs(erroRange);
        double moduloBearing = Math.abs(bearingFiltrado);
        boolean bearingFora = moduloBearing > BEARING_MAXIMO_GRAUS;
        boolean rangeOk = moduloRange <= TOLERANCIA_RANGE_IN;
        boolean bearingOk = bearingConfirmado
                && moduloBearing <= REATIVACAO_BEARING_GRAUS;

        comandoGiroAlvo = calcularGiro(bearingFiltrado);
        comandoAvancoAlvo = rangeOk || bearingFora
                ? 0.0 : calcularAvanco(erroRange);

        if (bearingFora) {
            state = State.MOVING;
        } else if (rangeOk && bearingOk) {
            state = State.ALIGNED;
            comandoAvancoAlvo = 0.0;
            comandoGiroAlvo = 0.0;
        } else {
            state = State.MOVING;
        }

        cronometroControle.reset();
        aplicarMisturaSuave(comandoAvancoAlvo, comandoGiroAlvo);
    }

    public void cancel() {
        state = State.CANCELLED;
        parar();
    }

    public void stop() {
        parar();
    }

    public State getState() {
        return state;
    }

    public boolean isAligned() {
        return state == State.ALIGNED;
    }

    public boolean hasFailed() {
        return state == State.FAILED;
    }

    public boolean isFinished() {
        return state == State.ALIGNED
                || state == State.FAILED
                || state == State.CANCELLED;
    }

    public double getFilteredRange() {
        return rangeFiltrado;
    }

    public double getFilteredBearing() {
        return bearingFiltrado;
    }

    public double getRangeTarget() {
        return rangeAlvo;
    }

    public double getAppliedAdvance() {
        return comandoAvancoAtual;
    }

    public double getAppliedTurn() {
        return comandoGiroAtual;
    }

    private void atualizarLeitura(double range, double bearing) {
        if (Double.isNaN(rangeFiltrado)) {
            rangeFiltrado = range;
        } else {
            rangeFiltrado += ALFA_FILTRO_RANGE * (range - rangeFiltrado);
        }

        if (!bearingValido) {
            for (int i = 0; i < JANELA_MEDIA_BEARING; i++) {
                historicoBearing[i] = bearing;
            }
            bearingValido = true;
        }

        historicoBearing[indiceBearing] = bearing;
        indiceBearing = (indiceBearing + 1) % JANELA_MEDIA_BEARING;

        double soma = 0.0;
        for (double valor : historicoBearing) {
            soma += valor;
        }
        bearingFiltrado = soma / JANELA_MEDIA_BEARING;
    }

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
        return -Math.copySign(modulo, erro);
    }

    private double calcularGiro(double erroBearing) {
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

        if (retencaoGiroAtiva
                && cronometroJanelaGiro.seconds() < TEMPO_JANELA_GIRO_S) {
            erroBearingAnterior = erroBearing;
            double progresso = Range.clip(
                    cronometroJanelaGiro.seconds() / TEMPO_JANELA_GIRO_S,
                    0.0, 1.0);
            double limite = POTENCIA_MAXIMA_RETENCAO_GIRO
                    * (1.0 - progresso);
            return Range.clip(comandoGiroAlvo, -limite, limite);
        }

        if (retencaoGiroAtiva) {
            retencaoGiroAtiva = false;
            if (ciclosBearingDentro >= FRAMES_CONFIRMACAO_BEARING) {
                bearingConfirmado = true;
            }
        }

        if (bearingConfirmado
                && moduloErro <= REATIVACAO_BEARING_GRAUS) {
            erroBearingAnterior = erroBearing;
            return 0.0;
        }

        double dt = Math.max(0.01, cronometroControle.seconds());
        double derivada = (erroBearing - erroBearingAnterior) / dt;
        erroBearingAnterior = erroBearing;
        double saida = KP_GIRO * erroBearing + KD_GIRO * derivada;
        double minimo;
        if (moduloErro > ERRO_GIRO_PERFIL_MEDIO_GRAUS) {
            minimo = 0.24;
        } else if (moduloErro > ERRO_GIRO_PERFIL_FINAL_GRAUS) {
            minimo = 0.20;
        } else {
            minimo = POTENCIA_MINIMA_GIRO;
        }

        double modulo = Range.clip(Math.max(Math.abs(saida), minimo),
                0.0, POTENCIA_MAXIMA_GIRO);
        return Math.copySign(modulo, erroBearing);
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
        comandoAvancoAtual = aproximar(comandoAvancoAtual, avancoAlvo,
                RAMPA_AVANCO_POR_S * dt);

        boolean reduzindo = Math.abs(giroAlvo) < Math.abs(comandoGiroAtual)
                || (Math.signum(giroAlvo) != Math.signum(comandoGiroAtual)
                && Math.abs(comandoGiroAtual) > 0.001);
        double taxaGiro = reduzindo
                ? RAMPA_GIRO_DESCIDA_POR_S : RAMPA_GIRO_SUBIDA_POR_S;
        comandoGiroAtual = aproximar(comandoGiroAtual, giroAlvo,
                taxaGiro * dt);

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
        framesValidos = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        state = cronometroPerda.seconds() >= TEMPO_PERDA_TOLERADA_S
                ? State.FAILED : State.LOST;
    }

    private void resetarControle() {
        rangeFiltrado = Double.NaN;
        bearingFiltrado = 0.0;
        bearingValido = false;
        indiceBearing = 0;
        framesValidos = 0;
        ciclosBearingDentro = 0;
        bearingConfirmado = false;
        retencaoGiroAtiva = false;
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        comandoAvancoAlvo = 0.0;
        comandoGiroAlvo = 0.0;
        erroRangeAnterior = 0.0;
        erroBearingAnterior = 0.0;
    }

    private void parar() {
        comandoAvancoAtual = 0.0;
        comandoGiroAtual = 0.0;
        motorEsq.setPower(0.0);
        motorDir.setPower(0.0);
    }
}