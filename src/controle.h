/**
 * controle - Tarefa de controle em tempo real (núcleo 1) e medição do determinismo.
 *
 * Um esp_timer periódico de 20 ms acorda a tarefa por notificação. A tarefa chama
 * seguranca::passo() (PI, estados, falhas, PWM, relé, LEDs) e mede, com esp_timer_get_time():
 * período entre ciclos (jitter), tempo de execução (WCET) e prazos perdidos.
 *
 * REGRA: dentro da tarefa de controle não há delay(), alocação dinâmica, Serial, rede
 * nem espera em fila.
 */
#pragma once

#include <stdint.h>

#include "determinismo.h"

namespace controle {

/** Estatísticas publicadas (cópia consistente). */
struct Estatisticas {
    bool tem_janela;                  // já fechou uma janela de 10 s
    logica::ResumoJanela janela;      // última janela fechada
    uint32_t ciclos_total;            // desde a última zerada
    uint32_t prazos_perdidos_total;
    uint32_t wcet_total_us;
    int32_t jitter_min_total_us;
    int32_t jitter_max_total_us;
    uint32_t ciclos_pulados;          // notificações acumuladas (ciclos que não rodaram)
    uint32_t hist[logica::HIST_CLASSES];  // histograma do desvio do período
};

/**
 * Cria a tarefa (núcleo 1, prioridade configMAX_PRIORITIES - 2) e o temporizador de 20 ms.
 * Padrão: timer de hardware do grupo 0, com a ISR (IRAM) alocada pela própria tarefa no núcleo 1.
 * Com DISPARO_ESP_TIMER=1: esp_timer periódico. Só no setup.
 */
bool iniciar();

/** Nome do disparo em uso: \\TIMER_HW\\ ou \\ESP_TIMER\\. */
const char* disparo();

/** Cópia das estatísticas (qualquer tarefa). */
Estatisticas estatisticas();

/** Pede a zeragem das estatísticas (executada pela própria tarefa de controle). */
void zera_estatisticas();

}  // namespace controle
