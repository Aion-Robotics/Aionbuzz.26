package org.firstinspires.ftc.teamcode.Testes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Camada reutilizável de hardware do robô.
 * Não é um OpMode: pode ser instanciada por TeleOp ou Autonomous.
 */
public class RobotHardware {
    private final DcMotor motorDir;
    private final DcMotor motorEsq;
    private final DcMotor motorIntake;
    private final Config config;

    /** Inicializa usando os nomes e parâmetros padrão, definidos em Config. */
    public RobotHardware(HardwareMap hardwareMap) {
        this(hardwareMap, Config.defaults());
    }

    /** Inicializa usando uma configuração customizada. */
    public RobotHardware(HardwareMap hardwareMap, Config config) {
        if (hardwareMap == null) {
            throw new IllegalArgumentException("hardwareMap não pode ser null");
        }
        if (config == null) {
            throw new IllegalArgumentException("config não pode ser null");
        }
        this.config = config;

        motorDir = hardwareMap.get(DcMotor.class, config.nomeMotorDireito);
        motorEsq = hardwareMap.get(DcMotor.class, config.nomeMotorEsquerdo);
        motorIntake = hardwareMap.get(DcMotor.class, config.nomeMotorIntake);

        motorDir.setDirection(config.direcaoMotorDireito);
        motorEsq.setDirection(config.direcaoMotorEsquerdo);
        motorIntake.setDirection(config.direcaoMotorIntake);

        motorDir.setZeroPowerBehavior(config.zeroPowerBehavior);
        motorEsq.setZeroPowerBehavior(config.zeroPowerBehavior);
        motorIntake.setZeroPowerBehavior(config.zeroPowerBehavior);

        if (config.resetarEncodersAoInicializar) {
            resetarEncoders();
        } else {
            motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Drive arcade: frente/tras e giro. Mantém a proporção ao limitar a potência. */
    public void dirigir(double frente, double giro) {
        dirigir(frente, giro, config.potenciaMaxima);
    }

    /** Drive arcade com limite de potência escolhido pelo chamador. */
    public void dirigir(double frente, double giro, double limitePotencia) {
        double limite = Range.clip(Math.abs(limitePotencia), 0.0, 1.0);
        double esquerda = frente - giro;
        double direita = frente + giro;
        double escala = Math.max(1.0, Math.max(Math.abs(esquerda), Math.abs(direita)));

        motorEsq.setPower(Range.clip(esquerda / escala, -1.0, 1.0) * limite);
        motorDir.setPower(Range.clip(direita / escala, -1.0, 1.0) * limite);
    }

    /** Define diretamente a potência do intake. */
    public void definirIntake(double potencia) {
        motorIntake.setPower(Range.clip(potencia, -1.0, 1.0));
    }

    public void ligarIntake() {
        definirIntake(1.0);
    }

    public void pararIntake() {
        definirIntake(0.0);
    }

    /** Distância média percorrida pelas rodas, em centímetros, desde o reset. */
    public double getDistanciaCm() {
        double ticksMedios = (motorDir.getCurrentPosition() + motorEsq.getCurrentPosition()) / 2.0;
        double circunferenciaRodaCm = Math.PI * config.diametroRodaCm;
        return (ticksMedios / config.ticksPorVolta) * circunferenciaRodaCm;
    }

    public void resetarEncoders() {
        motorDir.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Zera todos os motores controlados por esta classe. */
    public void pararTudo() {
        motorDir.setPower(0.0);
        motorEsq.setPower(0.0);
        motorIntake.setPower(0.0);
    }

    /** Configuração imutável dos nomes e parâmetros do robô. */
    public static class Config {
        public final String nomeMotorDireito;
        public final String nomeMotorEsquerdo;
        public final String nomeMotorIntake;
        public final DcMotorSimple.Direction direcaoMotorDireito;
        public final DcMotorSimple.Direction direcaoMotorEsquerdo;
        public final DcMotorSimple.Direction direcaoMotorIntake;
        public final double potenciaMaxima;
        public final double ticksPorVolta;
        public final double diametroRodaCm;
        public final DcMotor.ZeroPowerBehavior zeroPowerBehavior;
        public final boolean resetarEncodersAoInicializar;

        public Config(String nomeMotorDireito,
                      String nomeMotorEsquerdo,
                      String nomeMotorIntake,
                      DcMotorSimple.Direction direcaoMotorDireito,
                      DcMotorSimple.Direction direcaoMotorEsquerdo,
                      DcMotorSimple.Direction direcaoMotorIntake,
                      double potenciaMaxima,
                      double ticksPorVolta,
                      double diametroRodaCm,
                      DcMotor.ZeroPowerBehavior zeroPowerBehavior,
                      boolean resetarEncodersAoInicializar) {
            if (nomeMotorDireito == null || nomeMotorEsquerdo == null || nomeMotorIntake == null) {
                throw new IllegalArgumentException("Os nomes dos motores não podem ser null");
            }
            if (ticksPorVolta <= 0 || diametroRodaCm <= 0) {
                throw new IllegalArgumentException("ticksPorVolta e diametroRodaCm devem ser positivos");
            }
            if (potenciaMaxima < 0 || potenciaMaxima > 1) {
                throw new IllegalArgumentException("potenciaMaxima deve estar entre 0 e 1");
            }
            this.nomeMotorDireito = nomeMotorDireito;
            this.nomeMotorEsquerdo = nomeMotorEsquerdo;
            this.nomeMotorIntake = nomeMotorIntake;
            this.direcaoMotorDireito = direcaoMotorDireito;
            this.direcaoMotorEsquerdo = direcaoMotorEsquerdo;
            this.direcaoMotorIntake = direcaoMotorIntake;
            this.potenciaMaxima = potenciaMaxima;
            this.ticksPorVolta = ticksPorVolta;
            this.diametroRodaCm = diametroRodaCm;
            this.zeroPowerBehavior = zeroPowerBehavior;
            this.resetarEncodersAoInicializar = resetarEncodersAoInicializar;
        }

        /** Valores equivalentes aos usados no código original. */
        public static Config defaults() {
            return new Config(
                    "motorDir", "motorEsq", "motorIntake",
                    DcMotorSimple.Direction.REVERSE,
                    DcMotorSimple.Direction.FORWARD,
                    DcMotorSimple.Direction.FORWARD,
                    0.5,
                    537.6,
                    9.6,
                    DcMotor.ZeroPowerBehavior.BRAKE,
                    true
            );
        }
    }
}
