/**
 * pwm_vr1 - Canal 1: PWM (LEDC) que substitui o potenciômetro VR1 da batedeira.
 * Chamado apenas pela tarefa de controle (50 Hz). Não bloqueia.
 */
#pragma once

#include <stdint.h>

namespace pwm_vr1 {

/** Configura o LEDC e deixa o duty em 0 (estado seguro). Chamar o mais cedo possível. */
void iniciar();

/** Define o alvo (%). É limitado por duty_max e pelo teto absoluto. */
void definir_alvo(float duty, float duty_max);

/** Avança a rampa (sobe limitado, desce imediato) e escreve no LEDC. dt_s = período do ciclo. */
void passo(float dt_s, float duty_max);

/** Duty = 0 imediato (sem rampa). */
void zerar_imediato();

float duty_atual();
float duty_alvo();

/** Tensão estimada no cursor do VR1 para um duty (%). */
float tensao_cursor(float duty);

}  // namespace pwm_vr1
