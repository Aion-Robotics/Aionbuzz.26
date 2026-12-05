package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class TeleopRegionalConfig {
    private TeleopRegionalConfig() {
        // Classe utilitária: não instanciar.
    }

    // Nomes que devem corresponder ao Robot Configuration do FTC.
    public static final String MOTOR_DIREITO = "motorDir";
    public static final String MOTOR_ESQUERDO = "motorEsq";
    public static final String MOTOR_INTAKE = "motorIntake";
    public static final String MOTOR_SHOOTER = "motorShooter";
    public static final String SERVO_ANGULACAO = "servoAngulacao";
    public static final String SERVO_TRAVA = "servoTrava";
    public static final String SERVO_FLOR_1 = "servoElevacao1";
    public static final String SERVO_FLOR_2 = "servoElevacao2";

    // Drive de dois lados (rodas normais/diferencial), mantido da configuração.
    public static final double DRIVE_POTENCIA_NORMAL = 0.75;
    public static final double DRIVE_POTENCIA_MAXIMA = 1.0;
    public static final double DRIVE_TICKS_POR_VOLTA = 537.6;
    public static final double DRIVE_CIRCUNFERENCIA_RODA_CM = 9.6 * Math.PI;

    // Intake único: coleta e avanço do artefato; não há servo de Transfer.
    public static final double INTAKE_POTENCIA = 1.0;
    public static final double ALIMENTACAO_LIMIAR_GATILHO = 0.25;

    // Posições fornecidas para a flor de dois servos.
    public static final double FLOR_SERVO_1_ELEVADA = 0.55;
    public static final double FLOR_SERVO_2_ELEVADA = 0.25;
    public static final double FLOR_SERVO_1_ABAIXADA = 0.25;
    public static final double FLOR_SERVO_2_ABAIXADA = 0.55;

    // Sentidos conforme as configurações anteriores; validar em bancada.
    public static final DcMotorSimple.Direction DIRECAO_MOTOR_INTAKE =
            DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction DIRECAO_MOTOR_ESQUERDO =
            DcMotorSimple.Direction.REVERSE;
}