package org.firstinspires.ftc.teamcode.Repository;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.TeleOp.TeleopRegionalConfig;

/**
 * Controla o mecanismo da flor com dois servos independentes.
 * Um toque em Y alterna entre elevada e abaixada.
 */
public class FlorControler {

    private Servo servoElevacao1;
    private Servo servoElevacao2;
    private boolean mecanismoElevado = false;
    private boolean botaoYAnterior = false;

    /** Inicializa os servos e comanda o estado inicial abaixado. */
    public void init(HardwareMap hardwareMap) {
        servoElevacao1 = hardwareMap.get(
                Servo.class, TeleopRegionalConfig.SERVO_FLOR_1);
        servoElevacao2 = hardwareMap.get(
                Servo.class, TeleopRegionalConfig.SERVO_FLOR_2);

        mecanismoElevado = false;
        aplicarPosicaoAtual();
    }

    /** Atualiza a flor; chamar uma vez por ciclo do OpMode. */
    public void update(Gamepad gamepad) {
        boolean yAtual = gamepad.y;

        // Detecta apenas a transição de solto para pressionado.
        if (yAtual && !botaoYAnterior) {
            mecanismoElevado = !mecanismoElevado;
            aplicarPosicaoAtual();
        }

        botaoYAnterior = yAtual;
    }

    private void aplicarPosicaoAtual() {
        if (mecanismoElevado) {
            servoElevacao1.setPosition(
                    TeleopRegionalConfig.FLOR_SERVO_1_ELEVADA);
            servoElevacao2.setPosition(
                    TeleopRegionalConfig.FLOR_SERVO_2_ELEVADA);
        } else {
            servoElevacao1.setPosition(
                    TeleopRegionalConfig.FLOR_SERVO_1_ABAIXADA);
            servoElevacao2.setPosition(
                    TeleopRegionalConfig.FLOR_SERVO_2_ABAIXADA);
        }
    }

    public boolean isElevated() {
        return mecanismoElevado;
    }

    /** Comanda o estado seguro adotado neste robô: flor abaixada. */
    public void stop() {
        if (servoElevacao1 != null && servoElevacao2 != null) {
            mecanismoElevado = false;
            aplicarPosicaoAtual();
        }
    }
}