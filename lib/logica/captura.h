/**
 * captura.h - Buffer de períodos da captura de borda e filtro de rotação (PURO).
 *
 * CapturaPeriodo::borda() é chamada DENTRO DA ISR do MCPWM: só aritmética inteira,
 * sem ponto flutuante, sem chamadas externas. No ESP32 fica em IRAM.
 * O filtro (ponto flutuante) roda na tarefa de controle.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(__has_include)
#if __has_include(<esp_attr.h>)
#include <esp_attr.h>
#define LOGICA_IRAM IRAM_ATTR
#endif
#endif
#ifndef LOGICA_IRAM
#define LOGICA_IRAM
#endif

namespace logica {

constexpr size_t CAPTURA_TAM = 8;  // posições do buffer circular

class CapturaPeriodo {
public:
    /**
     * Processa uma borda com timestamp ts (ticks, aritmética módulo 2^32).
     * - lacuna maior que lacuna_max_ticks: sinal parou e voltou; reinicia a referência.
     * - período menor que min_pct % do anterior: ruído, rejeitado (a referência não muda).
     * Devolve true se um período foi aceito e gravado.
     */
    bool borda(uint32_t ts, uint32_t min_pct, uint32_t lacuna_max_ticks) LOGICA_IRAM;

    /** Copia os períodos aceitos, do mais antigo ao mais novo. Devolve quantos (<= CAPTURA_TAM). */
    size_t copia(uint32_t* destino) const;

    uint32_t bordas() const { return bordas_; }
    uint32_t rejeitadas() const { return rejeitadas_; }
    void zera() { *this = CapturaPeriodo(); }

private:
    uint32_t buf_[CAPTURA_TAM] = {};
    uint32_t ref_ = 0;
    uint32_t ultimo_ = 0;
    uint32_t bordas_ = 0;
    uint32_t rejeitadas_ = 0;
    uint8_t escrita_ = 0;
    uint8_t n_ = 0;
    bool tem_ref_ = false;
};

/** Mediana de três valores. */
float mediana3(float a, float b, float c);

/**
 * Período filtrado (ticks): mediana deslizante de 3, seguida da média das 4 últimas medianas.
 * Com menos de 3 amostras, média simples. amostras: do mais antigo ao mais novo.
 */
float periodo_filtrado(const uint32_t* amostras, size_t n);

/** rpm = 60 / (período_s * ppr). 0 se o período ou o ppr forem inválidos. */
float rpm_de_periodo(float periodo_ticks, float clk_hz, float ppr);

/** true se há ao menos um período e a última borda tem menos de timeout_us. */
bool rotacao_valida(uint32_t agora_us, uint32_t ultima_borda_us, uint32_t timeout_us, size_t n_periodos);

}  // namespace logica
