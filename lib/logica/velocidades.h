/**
 * velocidades.h - Mapeamento das 13 posições do seletor da EKM30 e do Pulse (PURO).
 *
 * 12 velocidades + Pulse (13ª posição, velocidade máxima enquanto ativo).
 * Sem dependência de Arduino; testado em test/test_logica/test_velocidades.cpp.
 */
#pragma once

#include <stdint.h>

namespace logica {

/**
 * Rotação de referência da posição v do seletor.
 * v = 0: 0 rpm; 1..n_vel: rpm_max_motor × v/n_vel; v > n_vel (Pulse): rpm_max_motor.
 */
float rpm_da_velocidade(uint8_t v, float rpm_max_motor, uint8_t n_vel);

/**
 * Tensão equivalente nos terminais do motor (M1/M2) da posição v.
 * Interpolação linear: 0 V no zero, v_min na velocidade 1, v_max na velocidade
 * n_vel e no Pulse. Os limites entram como parâmetros para manter a função pura.
 */
float v_motor_da_velocidade(uint8_t v, float v_min, float v_max, uint8_t n_vel);

/** Estado momentâneo do Pulse (renovação e duração). */
struct PulseEstado {
    uint32_t renovado_ms;  // ms do último comando de renovação
    uint32_t ativo_ms;     // ms acumulados desde que ativou
    bool ativo;            // true = velocidade máxima (posição 13)
};

enum class PulseEvento : uint8_t {
    NENHUM = 0,  // nada mudou
    LIGOU = 1,   // passou de inativo para ativo neste instante
    CAIU = 2,    // desativou (sem renovação, máximo atingido ou comando solto)
};

/** Renova (ou ativa) o Pulse. Chamado a cada comando "pressionado". */
PulseEvento pulse_renova(PulseEstado& p, uint32_t agora_ms);

/** Solta o comando do Pulse: desativa na hora (volta à posição 0). */
PulseEvento pulse_solta(PulseEstado& p);

/**
 * Um passo do Pulse por ciclo de controle. Cai quando passa renova_ms desde a
 * última renovação ou quando ativo_ms atinge max_ms. Devolve o evento do ciclo.
 */
PulseEvento pulse_passo(PulseEstado& p, uint32_t agora_ms, uint32_t dt_ms, uint32_t renova_ms,
                        uint32_t max_ms);

/** Regra de carga pesada: duty acima do limiar conta para o regime 10/20 min. */
bool carga_pesada(float duty, float limiar_pct);

}  // namespace logica
