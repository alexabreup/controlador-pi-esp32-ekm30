#include "pwm_vr1.h"

#include <Arduino.h>

#include "config.h"
#include "logica.h"

namespace pwm_vr1 {

namespace {

struct Estado {
    float atual = 0.0f;  // % realmente aplicado
    float alvo = 0.0f;   // % desejado
};

Estado& estado() {
    static Estado e;
    return e;
}

void escreve(float duty) {
    ledcWrite(cfg::PWM_CANAL, logica::duty_para_contagem(duty, cfg::PWM_BITS));
}

}  // namespace

void iniciar() {
    (void)estado();  // constrói o estado no setup, fora do ciclo de controle
    ledcSetup(cfg::PWM_CANAL, cfg::PWM_FREQ_HZ, cfg::PWM_BITS);
    ledcAttachPin(cfg::PIN_PWM_VR1, cfg::PWM_CANAL);
    zerar_imediato();
}

void definir_alvo(float duty, float duty_max) {
    estado().alvo = logica::limita_duty(duty, duty_max, cfg::DUTY_TETO_ABSOLUTO);
}

void passo(float dt_s, float duty_max) {
    Estado& e = estado();
    const float teto = logica::limita_duty(cfg::DUTY_TETO_ABSOLUTO, duty_max, cfg::DUTY_TETO_ABSOLUTO);
    // Se o limite foi reduzido em operação, o alvo e o duty descem imediatamente
    if (e.alvo > teto) e.alvo = teto;
    e.atual = logica::rampa(e.atual, e.alvo, dt_s, cfg::RAMPA_SUBIDA_PCT_S);
    if (e.atual > teto) e.atual = teto;
    escreve(e.atual);
}

void zerar_imediato() {
    Estado& e = estado();
    e.atual = 0.0f;
    e.alvo = 0.0f;
    escreve(0.0f);
}

float duty_atual() { return estado().atual; }
float duty_alvo() { return estado().alvo; }

float tensao_cursor(float duty) { return logica::tensao_cursor(duty, cfg::V_CURSOR_MAX); }

}  // namespace pwm_vr1
