#include "determinismo.h"

#include <math.h>

namespace logica {

bool sobre_corrente(uint32_t i_rms_ma, uint32_t limite_ma) {
    return i_rms_ma > limite_ma;
}

bool sobre_corrente_valida(bool corrente_valida, uint32_t i_rms_ma, uint32_t limite_ma) {
    return corrente_valida && sobre_corrente(i_rms_ma, limite_ma);
}

bool corrente_valida(bool houve_janela, uint32_t agora_us, uint32_t ultimo_fechamento_us, uint32_t validade_ms) {
    if (!houve_janela) return false;
    const uint32_t decorrido_us = agora_us - ultimo_fechamento_us;
    return decorrido_us < validade_ms * 1000U;
}

bool prazos_em_sequencia(uint8_t& contador, bool perdeu_prazo, uint8_t limite) {
    if (!perdeu_prazo) {
        contador = 0;
        return false;
    }
    if (contador < 0xFF) contador++;
    return contador >= limite;
}

bool comunicacao_expirou(uint32_t agora_ms, uint32_t ultimo_cmd_ms, uint32_t prazo_ms) {
    return static_cast<uint32_t>(agora_ms - ultimo_cmd_ms) > prazo_ms;
}

float rms_sem_media(const uint16_t* a, size_t n) {
    if (n == 0) return 0.0f;
    // Soma inteira da média; depois soma dos quadrados dos desvios em double
    uint64_t soma = 0;
    for (size_t i = 0; i < n; i++) soma += a[i];
    // Precisão simples: o ESP32 só tem FPU de float (double seria emulado e lento)
    const float media = static_cast<float>(soma) / static_cast<float>(n);
    float q = 0.0f;
    for (size_t i = 0; i < n; i++) {
        const float d = static_cast<float>(a[i]) - media;
        q += d * d;
    }
    return sqrtf(q / static_cast<float>(n));
}

uint32_t amostras_por_janela(float taxa_hz, float janela_s, uint32_t minimo, uint32_t maximo) {
    if (!(taxa_hz > 0.0f) || !(janela_s > 0.0f)) return minimo;
    const float n = roundf(taxa_hz * janela_s);
    if (n <= static_cast<float>(minimo)) return minimo;
    if (n >= static_cast<float>(maximo)) return maximo;
    return static_cast<uint32_t>(n);
}

float media_amostras(const uint16_t* a, size_t n) {
    if (n == 0) return 0.0f;
    uint64_t soma = 0;
    for (size_t i = 0; i < n; i++) soma += a[i];
    return static_cast<float>(soma) / static_cast<float>(n);
}

float nivel_dc_v(float media_contagens, float v_fundo, float contagens_fundo) {
    if (contagens_fundo <= 0.0f) return 0.0f;
    return media_contagens * v_fundo / contagens_fundo;
}

bool sct_invalido(float media_contagens, float v_fundo, float contagens_fundo, float nominal_v,
                  float tolerancia_v) {
    const float dc = nivel_dc_v(media_contagens, v_fundo, contagens_fundo);
    const float desvio = dc > nominal_v ? dc - nominal_v : nominal_v - dc;
    return desvio > tolerancia_v;
}

float corrente_rms_a(float rms_contagens, float v_fundo, float contagens_fundo, float ganho_a_por_v) {
    if (contagens_fundo <= 0.0f) return 0.0f;
    return rms_contagens * v_fundo / contagens_fundo * ganho_a_por_v;
}

int Determinismo::classe(int32_t jitter_us, int32_t origem_us, int32_t largura_us) {
    if (largura_us <= 0) return 0;
    int32_t c = (jitter_us - origem_us) / largura_us;
    if (jitter_us < origem_us) c = -1;  // evita a truncagem para zero abaixo da origem
    if (c < 0) c = 0;
    if (c >= static_cast<int32_t>(HIST_CLASSES)) c = static_cast<int32_t>(HIST_CLASSES) - 1;
    return static_cast<int>(c);
}

bool Determinismo::registra(uint32_t periodo_us, uint32_t exec_us, uint32_t atraso_us,
                            uint32_t periodo_nominal_us, uint32_t prazo_exec_us,
                            uint32_t prazo_atraso_us, uint32_t janela_ciclos) {
    EstatJanela& j = atual_;
    const bool perdeu = (exec_us > prazo_exec_us) || (atraso_us > prazo_atraso_us);

    if (periodo_us != 0) {  // o primeiro ciclo não tem período anterior
        const int32_t jit = static_cast<int32_t>(periodo_us) - static_cast<int32_t>(periodo_nominal_us);
        const uint32_t jabs = static_cast<uint32_t>(jit < 0 ? -jit : jit);
        if (j.ciclos == 0 || jit < j.jitter_min_us) j.jitter_min_us = jit;
        if (j.ciclos == 0 || jit > j.jitter_max_us) j.jitter_max_us = jit;
        if (jabs > j.jitter_abs_max_us) j.jitter_abs_max_us = jabs;
        j.jitter_soma_us += jit;

        if (!jitter_total_iniciado_ || jit < jitter_min_total_) jitter_min_total_ = jit;
        if (!jitter_total_iniciado_ || jit > jitter_max_total_) jitter_max_total_ = jit;
        jitter_total_iniciado_ = true;

        hist_[classe(jit, hist_origem_us, hist_largura_us)]++;
        j.ciclos++;
    }
    if (exec_us > j.wcet_us) j.wcet_us = exec_us;
    if (atraso_us > j.atraso_max_us) j.atraso_max_us = atraso_us;
    if (perdeu) j.prazos_perdidos++;

    ciclos_total_++;
    if (perdeu) perdidos_total_++;
    if (exec_us > wcet_total_) wcet_total_ = exec_us;

    if (j.ciclos >= janela_ciclos) {
        ultima_.jitter_min_us = j.jitter_min_us;
        ultima_.jitter_max_us = j.jitter_max_us;
        ultima_.jitter_medio_us = j.ciclos > 0 ? static_cast<int32_t>(j.jitter_soma_us / j.ciclos) : 0;
        ultima_.jitter_abs_max_us = j.jitter_abs_max_us;
        ultima_.wcet_us = j.wcet_us;
        ultima_.atraso_max_us = j.atraso_max_us;
        ultima_.prazos_perdidos = j.prazos_perdidos;
        ultima_.ciclos = j.ciclos;
        tem_janela_ = true;
        atual_ = EstatJanela();
    }
    return perdeu;
}

}  // namespace logica
