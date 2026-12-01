#include "logica.h"

#include <math.h>

namespace logica {

namespace {
constexpr float PCT_TOTAL = 100.0f;
constexpr float MIN_POR_S = 60.0f;
constexpr float US_POR_S = 1000000.0f;
constexpr uint32_t MS_POR_S = 1000;
}  // namespace

uint64_t alarme_ticks(uint32_t periodo_us, uint32_t clk_hz, uint32_t divisor) {
    if (divisor == 0) return 0;
    return (static_cast<uint64_t>(periodo_us) * clk_hz) / (static_cast<uint64_t>(divisor) * 1000000ULL);
}

float limita(float v, float minimo, float maximo) {
    if (v < minimo) return minimo;
    if (v > maximo) return maximo;
    return v;
}

float quantiza(float v, float passo) {
    if (passo <= 0.0f) return v;
    return roundf(v / passo) * passo;
}

float limita_duty(float duty, float duty_max, float teto_abs) {
    float teto = duty_max < teto_abs ? duty_max : teto_abs;
    if (teto < 0.0f) teto = 0.0f;
    return limita(duty, 0.0f, teto);
}

float nivel_para_duty(int nivel, float duty_v1, float duty_v2, float duty_max, float teto_abs) {
    float d = 0.0f;
    if (nivel == 1) d = duty_v1;
    else if (nivel == 2) d = duty_v2;
    return limita_duty(d, duty_max, teto_abs);
}

float rampa(float atual, float alvo, float dt_s, float taxa_subida) {
    if (alvo <= atual) return alvo;  // descida imediata
    float passo = taxa_subida * dt_s;
    if (passo < 0.0f) passo = 0.0f;
    float novo = atual + passo;
    return novo > alvo ? alvo : novo;
}

uint32_t duty_para_contagem(float duty, uint8_t bits) {
    const uint32_t maximo = (1UL << bits) - 1UL;
    float d = limita(duty, 0.0f, PCT_TOTAL);
    float c = roundf(d / PCT_TOTAL * static_cast<float>(maximo));
    return static_cast<uint32_t>(c);
}

float tensao_cursor(float duty, float v_max) {
    return v_max * limita(duty, 0.0f, PCT_TOTAL) / PCT_TOTAL;
}

float pulsos_para_hz(uint32_t pulsos, float janela_s) {
    if (janela_s <= 0.0f) return 0.0f;
    return static_cast<float>(pulsos) / janela_s;
}

float hz_para_rpm(float hz, float ppr) {
    if (ppr <= 0.0f) return 0.0f;
    return hz * MIN_POR_S / ppr;
}

float hz_para_periodo_us(float hz) {
    if (hz <= 0.0f) return 0.0f;
    return US_POR_S / hz;
}

bool sem_rotacao(DetectorSemRotacao& d, float duty, float duty_min, float rpm, bool rele_fechado,
                 uint32_t dt_ms, uint32_t limite_ms) {
    if (rele_fechado && duty > duty_min && rpm <= 0.0f) {
        d.acum_ms += dt_ms;
    } else {
        d.acum_ms = 0;
    }
    return d.acum_ms >= limite_ms;
}

bool sobre_rotacao(float rpm, float rpm_max) {
    return rpm > rpm_max;
}

bool regime_passo(Regime& r, bool motor_ligado, uint32_t dt_ms, uint32_t max_ligado_ms,
                  uint32_t bloqueio_ms) {
    if (r.bloqueio_ms > 0) {
        r.bloqueio_ms = (dt_ms >= r.bloqueio_ms) ? 0 : r.bloqueio_ms - dt_ms;
    }
    if (motor_ligado) {
        r.ligado_ms += dt_ms;
        if (r.ligado_ms >= max_ligado_ms) {
            r.ligado_ms = 0;
            r.bloqueio_ms = bloqueio_ms;
            return true;
        }
    }
    return false;
}

bool heartbeat_expirou(uint32_t agora_ms, uint32_t ultimo_ms, uint32_t timeout_ms) {
    return static_cast<uint32_t>(agora_ms - ultimo_ms) >= timeout_ms;
}

bool pisca(uint32_t agora_ms, uint8_t freq_hz) {
    if (freq_hz == 0) return false;
    const uint32_t meio_periodo_ms = MS_POR_S / (2U * freq_hz);
    return ((agora_ms / meio_periodo_ms) % 2U) == 0U;
}

}  // namespace logica
