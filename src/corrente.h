/**
 * corrente - Corrente do motor pelo SCT-013 (GPIO34 = ADC1_CH6).
 *
 * No ESP32 (ESP-IDF 4.4) o ADC com DMA só existe pelo I2S0 em modo ADC embutido.
 * O ADC amostra sozinho a ADC_TAXA_BRUTA_HZ (20 kHz); a tarefa de controle, a cada 5 ciclos
 * (100 ms), esvazia o DMA SEM BLOQUEAR, decima por média de 10 (2 kHz efetivos) e fecha o RMS
 * quando há exatamente 200 amostras (6 ciclos de 60 Hz), removendo a média (nível DC de 1,65 V).
 */
#pragma once

#include <stdint.h>

namespace corrente {

struct Medida {
    float i_rms_a;              // A (RMS)
    uint32_t i_rms_ma;          // mA, para o protocolo
    bool valida;                // há janela de RMS e a última fechou há menos de CORRENTE_VALIDADE_MS (300 ms)
    float dc_v;                 // nível DC médio do canal na última janela (esperado 1,65 V)
    bool sct_invalido;          // DC fora de 1,65 V +/- 0,5 V (informativo, não para o motor)
    bool simulada;              // true: corrente e nível DC SINTÉTICOS (SIMULAR_SCT, só BANCO_DE_PROVAS); não é medida do ADC
    float adc_taxa_hz;          // taxa REAL efetiva (após a decimação), média das últimas 4 janelas de 1 s
    float adc_taxa_bruta_hz;    // taxa real bruta do I2S/ADC da última janela de 1 s (nominal 20 kHz)
    uint32_t janela_n;          // amostras da última janela de RMS (N = round(taxa × 0,1), 150 a 250)
    uint32_t janelas;           // RMS calculados desde o início
};

/** Instala o I2S em modo ADC e inicia o DMA. false se o driver falhar. Só no setup. */
bool iniciar();

/** Esvazia o DMA e processa as amostras. Sem bloqueio (timeout 0). Chamar a cada 5 ciclos. */
void processa(uint32_t agora_us);

/** Última medida (cópia segura entre tarefas). */
Medida ler();

}  // namespace corrente
