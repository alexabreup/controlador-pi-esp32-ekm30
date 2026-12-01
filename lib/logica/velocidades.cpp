/**
 * velocidades.cpp - Implementação pura do mapeamento de 13 posições e do Pulse.
 */
#include "velocidades.h"

namespace logica {

float rpm_da_velocidade(uint8_t v, float rpm_max_motor, uint8_t n_vel) {
    if (n_vel == 0 || v == 0) return 0.0f;
    if (v > n_vel) return rpm_max_motor;  // Pulse (posição 13)
    return rpm_max_motor * static_cast<float>(v) / static_cast<float>(n_vel);
}

float v_motor_da_velocidade(uint8_t v, float v_min, float v_max, uint8_t n_vel) {
    if (n_vel == 0 || v == 0 || v_min <= 0.0f) return 0.0f;
    if (v >= n_vel) return v_max;  // velocidade máxima e Pulse: teto da placa
    // v = 1 -> v_min; v = n_vel -> v_max (interpolação linear)
    return v_min + (v_max - v_min) * (static_cast<float>(v) - 1.0f) /
                       (static_cast<float>(n_vel) - 1.0f);
}

PulseEvento pulse_renova(PulseEstado& p, uint32_t agora_ms) {
    if (!p.ativo) {
        p.ativo = true;
        p.renovado_ms = agora_ms;
        p.ativo_ms = 0;
        return PulseEvento::LIGOU;
    }
    p.renovado_ms = agora_ms;
    return PulseEvento::NENHUM;
}

PulseEvento pulse_solta(PulseEstado& p) {
    if (!p.ativo) return PulseEvento::NENHUM;
    p.ativo = false;
    return PulseEvento::CAIU;
}

PulseEvento pulse_passo(PulseEstado& p, uint32_t agora_ms, uint32_t dt_ms, uint32_t renova_ms,
                        uint32_t max_ms) {
    if (!p.ativo) return PulseEvento::NENHUM;
    p.ativo_ms += dt_ms;
    // Seguro contra o overflow de millis(): diferença com sinal
    const int32_t sem_renovacao = static_cast<int32_t>(agora_ms - p.renovado_ms);
    if (sem_renovacao > static_cast<int32_t>(renova_ms) || p.ativo_ms >= max_ms) {
        p.ativo = false;
        return PulseEvento::CAIU;
    }
    return PulseEvento::NENHUM;
}

bool carga_pesada(float duty, float limiar_pct) {
    return duty > limiar_pct;
}

}  // namespace logica
