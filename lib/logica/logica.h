/**
 * logica.h - Funções PURAS (sem hardware, sem Arduino) usadas pelos módulos.
 * Testadas no PC em test/test_logica (env:native).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace logica {

// ---------- Utilidades numéricas ----------

/** Limita v ao intervalo [minimo, maximo]. */
float limita(float v, float minimo, float maximo);

/** Arredonda v ao múltiplo mais próximo de passo (ex.: 0,5 %). */
float quantiza(float v, float passo);

// ---------- Temporizador de controle ----------

/** Valor do alarme de um timer de hardware: periodo_us em ticks de (clk_hz / divisor). */
uint64_t alarme_ticks(uint32_t periodo_us, uint32_t clk_hz, uint32_t divisor);

// ---------- Canal 1: duty ----------

/** Limita o duty a [0, min(duty_max, teto_abs)]. */
float limita_duty(float duty, float duty_max, float teto_abs);

/** Mapa nível (0, 1, 2) -> duty, já limitado. Nível inválido = 0. */
float nivel_para_duty(int nivel, float duty_v1, float duty_v2, float duty_max, float teto_abs);

/** Rampa: sobe no máximo taxa_subida (%/s); desce imediatamente. */
float rampa(float atual, float alvo, float dt_s, float taxa_subida);

/** Duty (%) -> contagem do LEDC para a resolução dada. */
uint32_t duty_para_contagem(float duty, uint8_t bits);

/** Tensão estimada no cursor do VR1. */
float tensao_cursor(float duty, float v_max);

// ---------- Canal 2: rotação ----------

float pulsos_para_hz(uint32_t pulsos, float janela_s);
float hz_para_rpm(float hz, float ppr);
/** Período médio entre pulsos em µs (0 se hz <= 0). */
float hz_para_periodo_us(float hz);

/** Média móvel de N amostras (usa apenas as amostras já recebidas). */
template <size_t N>
class MediaMovel {
public:
    /** Insere uma amostra e devolve a média atual. */
    float adiciona(float v) {
        buf_[idx_] = v;
        idx_ = (idx_ + 1) % N;
        if (n_ < N) n_++;
        return media();
    }
    float media() const {
        if (n_ == 0) return 0.0f;
        float soma = 0.0f;
        for (size_t i = 0; i < n_; i++) soma += buf_[i];
        return soma / static_cast<float>(n_);
    }
    void zera() { n_ = 0; idx_ = 0; }

private:
    float buf_[N] = {};
    size_t idx_ = 0;
    size_t n_ = 0;
};

// ---------- Regras de falha ----------

struct DetectorSemRotacao {
    uint32_t acum_ms = 0;
};

/** true quando (duty > duty_min, rpm = 0, relé fechado) persiste por limite_ms. */
bool sem_rotacao(DetectorSemRotacao& d, float duty, float duty_min, float rpm, bool rele_fechado,
                 uint32_t dt_ms, uint32_t limite_ms);

/** true quando rpm excede o limite. */
bool sobre_rotacao(float rpm, float rpm_max);

/** Regime do fabricante: tempo ligado acumulado e bloqueio restante. */
struct Regime {
    uint32_t ligado_ms = 0;
    uint32_t bloqueio_ms = 0;
};

/**
 * Avança o regime em dt_ms. Devolve true no instante em que o limite de tempo
 * ligado é atingido (então inicia o bloqueio e zera o tempo ligado).
 */
bool regime_passo(Regime& r, bool motor_ligado, uint32_t dt_ms, uint32_t max_ligado_ms,
                  uint32_t bloqueio_ms);

/** Homem-morto: true se passou timeout_ms desde o último heartbeat (seguro contra overflow de millis). */
bool heartbeat_expirou(uint32_t agora_ms, uint32_t ultimo_ms, uint32_t timeout_ms);

// ---------- LEDs ----------

/** Estado instantâneo de um LED piscando a freq_hz (ciclo 50 %). freq 0 = apagado. */
bool pisca(uint32_t agora_ms, uint8_t freq_hz);

}  // namespace logica
