/**
 * determinismo.h - Regras de falha novas, RMS e estatísticas de jitter (PURO, só inteiros
 * nas estatísticas para poderem rodar na tarefa de controle sem custo).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace logica {

// ---------- Regras de falha ----------

/** Sobrecorrente: true se a corrente RMS (mA) passar do limite (mA). */
bool sobre_corrente(uint32_t i_rms_ma, uint32_t limite_ma);

/** Sobrecorrente só vale com corrente VÁLIDA (medida recente): sem medida válida nunca dispara. */
bool sobre_corrente_valida(bool corrente_valida, uint32_t i_rms_ma, uint32_t limite_ma);

/**
 * Validade da medida de corrente: houve ao menos uma janela de RMS e a última fechou há menos
 * de validade_ms (estritamente). Seguro contra o estouro de 32 bits do relógio em us.
 */
bool corrente_valida(bool houve_janela, uint32_t agora_us, uint32_t ultimo_fechamento_us, uint32_t validade_ms);

/**
 * Prazos perdidos em sequência. Atualiza o contador (zera quando o ciclo é bom) e devolve
 * true quando houver limite ciclos seguidos.
 */
bool prazos_em_sequencia(uint8_t& contador, bool perdeu_prazo, uint8_t limite);

/**
 * Prazo de comunicação com o mestre: true se passaram mais de prazo_ms desde o último
 * CMD válido (seguro contra estouro de millis).
 */
bool comunicacao_expirou(uint32_t agora_ms, uint32_t ultimo_cmd_ms, uint32_t prazo_ms);

/**
 * Plausibilidade do SCT-013: true (SCT inválido) se o nível DC do canal se afastar de
 * nominal_v em mais de tolerancia_v. media_contagens é a média das amostras da janela de RMS.
 * Informativo: não para o motor.
 */
bool sct_invalido(float media_contagens, float v_fundo, float contagens_fundo, float nominal_v,
                  float tolerancia_v);

/**
 * Amostras por janela de RMS: round(taxa_hz * janela_s), limitado a [minimo, maximo].
 * Com taxa de 2000 Hz e janela de 0,1 s (6 ciclos de 60 Hz) dá 200.
 */
uint32_t amostras_por_janela(float taxa_hz, float janela_s, uint32_t minimo, uint32_t maximo);

/** Média das amostras (contagens). 0 se n == 0. */
float media_amostras(const uint16_t* amostras, size_t n);

/** Nível DC (V) do canal a partir da média em contagens. */
float nivel_dc_v(float media_contagens, float v_fundo, float contagens_fundo);

// ---------- Corrente ----------

/** RMS (em contagens do ADC) de n amostras, removendo a média da janela. 0 se n == 0. */
float rms_sem_media(const uint16_t* amostras, size_t n);

/** I (A) = V_rms (V) * ganho (A/V). V_rms = rms_contagens * v_fundo / contagens_fundo. */
float corrente_rms_a(float rms_contagens, float v_fundo, float contagens_fundo, float ganho_a_por_v);

// ---------- Estatísticas de determinismo ----------

constexpr size_t HIST_CLASSES = 64;  // classes do histograma de jitter

struct EstatJanela {
    int32_t jitter_min_us = 0;
    int64_t jitter_soma_us = 0;
    int32_t jitter_max_us = 0;
    uint32_t jitter_abs_max_us = 0;
    uint32_t wcet_us = 0;
    uint32_t atraso_max_us = 0;
    uint32_t prazos_perdidos = 0;
    uint32_t ciclos = 0;
};

/** Resultado publicado de uma janela fechada (a média já calculada). */
struct ResumoJanela {
    int32_t jitter_min_us = 0;
    int32_t jitter_medio_us = 0;
    int32_t jitter_max_us = 0;
    uint32_t jitter_abs_max_us = 0;
    uint32_t wcet_us = 0;
    uint32_t atraso_max_us = 0;
    uint32_t prazos_perdidos = 0;
    uint32_t ciclos = 0;
};

class Determinismo {
public:
    /**
     * Registra um ciclo.
     * @param periodo_us  tempo desde o início do ciclo anterior (0 no primeiro ciclo: não conta jitter)
     * @param exec_us     duração da execução do ciclo
     * @param atraso_us   atraso do início em relação à grade ideal (>= 0)
     * @param periodo_nominal_us  período ideal
     * @param prazo_exec_us       prazo de execução
     * @param prazo_atraso_us     prazo de atraso
     * @param janela_ciclos       ciclos por janela (10 s = 500)
     * @return true se o ciclo perdeu o prazo
     */
    bool registra(uint32_t periodo_us, uint32_t exec_us, uint32_t atraso_us, uint32_t periodo_nominal_us,
                  uint32_t prazo_exec_us, uint32_t prazo_atraso_us, uint32_t janela_ciclos);

    /** Última janela fechada (ou vazia se ainda não fechou nenhuma). */
    const ResumoJanela& ultima() const { return ultima_; }
    bool tem_janela() const { return tem_janela_; }

    /** Acumulado desde a última zerada. */
    uint32_t ciclos_total() const { return ciclos_total_; }
    uint32_t prazos_perdidos_total() const { return perdidos_total_; }
    uint32_t wcet_total_us() const { return wcet_total_; }
    int32_t jitter_min_total_us() const { return jitter_min_total_; }
    int32_t jitter_max_total_us() const { return jitter_max_total_; }

    /** Histograma do desvio de período (classes de largura_us, a partir de origem_us). */
    const uint32_t* histograma() const { return hist_; }
    static int classe(int32_t jitter_us, int32_t origem_us, int32_t largura_us);

    void zera() { *this = Determinismo(); }

    // Parâmetros do histograma (definidos pelo chamador, uma vez)
    int32_t hist_origem_us = -1000;
    int32_t hist_largura_us = 50;

private:
    EstatJanela atual_;
    ResumoJanela ultima_;
    bool tem_janela_ = false;
    uint32_t hist_[HIST_CLASSES] = {};
    uint32_t ciclos_total_ = 0;
    uint32_t perdidos_total_ = 0;
    uint32_t wcet_total_ = 0;
    int32_t jitter_min_total_ = 0;
    int32_t jitter_max_total_ = 0;
    bool jitter_total_iniciado_ = false;
};

}  // namespace logica
