package org.firstinspires.ftc.teamcode.Repository;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
public class IntakeController {

    /**
     * Controlador do mecanismo unificado de Intake e avanço do artefato.
     * O mecanismo é acionado somente pelo motorIntake; não há servo de Transfer.
     */
    public enum Estado {
        PARADO,
        INTAKE,
        REVERSO
    }

    private final DcMotor motorIntake;
    private final double potenciaMaximaIntake;

    private Estado estadoAtual = Estado.PARADO;

    /** Cria o controlador usando o nome padrão e potência máxima de 1.0. */
    public IntakeController(HardwareMap hardwareMap) {
        this(hardwareMap, "motorIntake", 1.0);
    }

    /** Cria o controlador com nome de hardware e potência máxima configuráveis. */
    public IntakeController(
            HardwareMap hardwareMap,
            String nomeMotorIntake,
            double potenciaMaximaIntake
    ) {
        motorIntake = hardwareMap.get(DcMotor.class, nomeMotorIntake);
        this.potenciaMaximaIntake = limitar(Math.abs(potenciaMaximaIntake));

        motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);
        motorIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorIntake.setPower(0.0);
    }

    public void init() {
        parar();
    }

    public void ligarIntake() {
        ligarIntake(0.6);
    }

    public void ligarIntake(double potencia) {
        double potenciaAplicada = limitar(Math.abs(potencia))
                * potenciaMaximaIntake;

        motorIntake.setPower(potenciaAplicada);
        estadoAtual = potenciaAplicada == 0.0
                ? Estado.PARADO
                : Estado.INTAKE;
    }

    /** Alias mantido para chamadas antigas que usavam ligar(). */
    public void ligar() {
        ligarIntake();
    }

    /** Aciona o mecanismo unificado para coletar/avançar o artefato. */
    public void coletar() {
        ligarIntake();
    }

    public void coletar(double potencia) {
        ligarIntake(potencia);
    }

    public void reverter() {
        reverter(1.0);
    }

    public void reverter(double potencia) {
        double potenciaAplicada = -limitar(Math.abs(potencia))
                * potenciaMaximaIntake;

        motorIntake.setPower(potenciaAplicada);
        estadoAtual = potenciaAplicada == 0.0
                ? Estado.PARADO
                : Estado.REVERSO;
    }

    public void parar() {
        motorIntake.setPower(0.0);
        estadoAtual = Estado.PARADO;
    }

    public void stop() {
        parar();
    }

    public Estado getEstado() {
        return estadoAtual;
    }

    public double getPotenciaIntake() {
        return motorIntake.getPower();
    }

    private double limitar(double valor) {
        return Range.clip(valor, -1.0, 1.0);
    }
}