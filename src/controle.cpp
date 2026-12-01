#include "controle.h"

#include <Arduino.h>
#include <atomic>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#if !DISPARO_ESP_TIMER
#include <driver/timer.h>
#endif

#include "config.h"
#include "logica.h"
#include "seguranca.h"

namespace controle {

namespace {

constexpr int64_t PERIODO_US = cfg::CONTROLE_PERIODO_US;

#if !DISPARO_ESP_TIMER
constexpr timer_group_t GRUPO = TIMER_GROUP_0;
constexpr timer_idx_t TIMER = TIMER_0;
#endif

/**
 * Tarefa de controle que a ISR do timer notifica. Fica em variável de duração estática
 * (sem acessar função em flash) porque a ISR roda em IRAM. Escrita antes de iniciar o timer.
 */
volatile TaskHandle_t s_tarefa_isr = nullptr;

struct Estado {
    TaskHandle_t tarefa = nullptr;
    TaskHandle_t chamador = nullptr;       // quem espera o resultado da inicialização do timer
    volatile bool timer_ok = false;
    esp_timer_handle_t timer = nullptr;    // só no modo DISPARO_ESP_TIMER
    std::atomic<bool> pedido_zera{false};

    // Pertencem à tarefa de controle
    logica::Determinismo det;
    uint8_t prazos_seq = 0;
    bool falha_prazo = false;
    uint32_t ciclos_pulados = 0;
    uint32_t ciclo_n = 0;

    // Publicação para os outros núcleos
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    Estatisticas pub = {};
};

Estado& estado() {
    static Estado e;
    return e;
}

#if DISPARO_ESP_TIMER
/** Callback do esp_timer (roda na tarefa do esp_timer, núcleo 0): só acorda o controle. */
void ao_timer(void*) {
    xTaskNotifyGive(estado().tarefa);
}
#else
/**
 * ISR do timer de hardware (grupo 0, timer 0). Em IRAM e mínima: limpa a interrupção, rearma o
 * alarme, notifica a tarefa de controle e pede a troca de contexto se ela acordou.
 * Roda no núcleo que alocou a interrupção: o 1, porque tarefa_controle (fixada no núcleo 1) a registra.
 */
void IRAM_ATTR isr_timer(void*) {
    timer_group_clr_intr_status_in_isr(GRUPO, TIMER);
    timer_group_enable_alarm_in_isr(GRUPO, TIMER);  // o alarme se desarma a cada disparo
    BaseType_t acordou = pdFALSE;
    vTaskNotifyGiveFromISR(s_tarefa_isr, &acordou);
    if (acordou == pdTRUE) portYIELD_FROM_ISR(acordou);
}

/** Configura o timer e registra a ISR. DEVE ser chamada da tarefa fixada no núcleo 1. */
bool inicia_timer_hw() {
    timer_config_t c = {};
    c.alarm_en = TIMER_ALARM_EN;
    c.counter_en = TIMER_PAUSE;
    c.intr_type = TIMER_INTR_LEVEL;
    c.counter_dir = TIMER_COUNT_UP;
    c.auto_reload = TIMER_AUTORELOAD_EN;
    c.divider = cfg::TIMER_DIVISOR;
    if (timer_init(GRUPO, TIMER, &c) != ESP_OK) return false;
    timer_set_counter_value(GRUPO, TIMER, 0);
    timer_set_alarm_value(GRUPO, TIMER,
                          logica::alarme_ticks(cfg::CONTROLE_PERIODO_US, cfg::TIMER_APB_HZ, cfg::TIMER_DIVISOR));
    timer_enable_intr(GRUPO, TIMER);
    // ESP_INTR_FLAG_IRAM: a ISR continua atendida durante escritas em flash
    if (timer_isr_register(GRUPO, TIMER, isr_timer, nullptr, ESP_INTR_FLAG_IRAM, nullptr) != ESP_OK) return false;
    return timer_start(GRUPO, TIMER) == ESP_OK;
}
#endif

void configura_histograma(logica::Determinismo& d) {
    d.hist_origem_us = cfg::HIST_ORIGEM_US;
    d.hist_largura_us = cfg::HIST_LARGURA_US;
}

void publica(Estado& e) {
    Estatisticas p = {};
    p.tem_janela = e.det.tem_janela();
    p.janela = e.det.ultima();
    p.ciclos_total = e.det.ciclos_total();
    p.prazos_perdidos_total = e.det.prazos_perdidos_total();
    p.wcet_total_us = e.det.wcet_total_us();
    p.jitter_min_total_us = e.det.jitter_min_total_us();
    p.jitter_max_total_us = e.det.jitter_max_total_us();
    p.ciclos_pulados = e.ciclos_pulados;
    for (size_t i = 0; i < logica::HIST_CLASSES; i++) p.hist[i] = e.det.histograma()[i];

    portENTER_CRITICAL(&e.trava);
    e.pub = p;
    portEXIT_CRITICAL(&e.trava);
}

void tarefa_controle(void*) {
    Estado& e = estado();
    esp_task_wdt_add(nullptr);

#if !DISPARO_ESP_TIMER
    // Esta tarefa está fixada no núcleo 1: a interrupção do timer fica alocada aqui.
    s_tarefa_isr = xTaskGetCurrentTaskHandle();  // antes de iniciar o timer (a ISR usa este handle)
    e.timer_ok = inicia_timer_hw();
    xTaskNotifyGive(e.chamador);
    if (!e.timer_ok) {
        for (;;) {  // sem timer não há controle: o watchdog reinicia o ESP32 (estado seguro)
            vTaskDelay(pdMS_TO_TICKS(cfg::CONTROLE_ESPERA_MAX_MS));
        }
    }
#endif

    int64_t t0_us = esp_timer_get_time();  // origem da grade ideal de disparos
    int64_t k = 0;                         // disparos esperados desde t0
    int64_t t_ini_anterior_us = 0;

    for (;;) {
        // Espera o disparo do timer. O timeout só evita ficar mudo se o timer parar.
        const uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(cfg::CONTROLE_ESPERA_MAX_MS));
        esp_task_wdt_reset();
        if (n == 0) continue;

        const int64_t t_ini_us = esp_timer_get_time();
        if (k == 0) t0_us = t_ini_us - PERIODO_US;  // alinha a grade ao primeiro disparo
        k += n;
        const int64_t ideal_us = t0_us + k * PERIODO_US;
        const uint32_t atraso_us = t_ini_us > ideal_us ? static_cast<uint32_t>(t_ini_us - ideal_us) : 0;
        const uint32_t periodo_us = t_ini_anterior_us == 0 ? 0 : static_cast<uint32_t>(t_ini_us - t_ini_anterior_us);
        t_ini_anterior_us = t_ini_us;
        if (n > 1) e.ciclos_pulados += n - 1;

        if (e.pedido_zera.exchange(false)) {
            e.det.zera();
            configura_histograma(e.det);
            e.ciclos_pulados = 0;
            e.prazos_seq = 0;
            e.falha_prazo = false;
        }

        // ---- Ciclo de controle (sem bloqueio) ----
        seguranca::passo(t_ini_us, e.falha_prazo);
        // ------------------------------------------

        const uint32_t exec_us = static_cast<uint32_t>(esp_timer_get_time() - t_ini_us);
        e.ciclo_n++;
        if (e.ciclo_n > cfg::ESTAT_AQUECIMENTO_CICLOS) {
            bool perdeu = e.det.registra(periodo_us, exec_us, atraso_us, cfg::CONTROLE_PERIODO_US,
                                         cfg::PRAZO_EXEC_US, cfg::PRAZO_ATRASO_US, cfg::ESTAT_JANELA_CICLOS);
            perdeu = perdeu || (n > 1);  // ciclo pulado também é prazo perdido
            e.falha_prazo = logica::prazos_em_sequencia(e.prazos_seq, perdeu, cfg::PRAZOS_SEQ_FALHA);
        }
        publica(e);
    }
}

}  // namespace

bool iniciar() {
    Estado& e = estado();
    configura_histograma(e.det);
    e.chamador = xTaskGetCurrentTaskHandle();

    // Prioridade máxima entre as tarefas da aplicação, no núcleo 1
    if (xTaskCreatePinnedToCore(tarefa_controle, "controle", cfg::PILHA_CONTROLE, nullptr,
                                configMAX_PRIORITIES - cfg::PRIO_CONTROLE_MENOS, &e.tarefa,
                                cfg::NUCLEO_APLICACAO) != pdPASS) {
        return false;
    }
#if DISPARO_ESP_TIMER
    esp_timer_create_args_t args = {};
    args.callback = ao_timer;
    args.arg = nullptr;
    args.dispatch_method = ESP_TIMER_TASK;  // ESP_TIMER_ISR não está habilitado neste sdkconfig
    args.name = "controle_20ms";
    if (esp_timer_create(&args, &e.timer) != ESP_OK) return false;
    return esp_timer_start_periodic(e.timer, PERIODO_US) == ESP_OK;
#else
    // A tarefa de controle inicia o timer de hardware (para a ISR ficar no núcleo 1) e avisa o resultado
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(cfg::CONTROLE_ESPERA_MAX_MS * 10));
    return e.timer_ok;
#endif
}

const char* disparo() {
#if DISPARO_ESP_TIMER
    return "ESP_TIMER";
#else
    return "TIMER_HW";
#endif
}

Estatisticas estatisticas() {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    const Estatisticas p = e.pub;
    portEXIT_CRITICAL(&e.trava);
    return p;
}

void zera_estatisticas() {
    estado().pedido_zera.store(true);
}

}  // namespace controle
