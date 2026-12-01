#include "rotacao.h"

#include <Arduino.h>
#include <driver/mcpwm.h>
#include <esp_attr.h>
#include <esp_timer.h>

#include "captura.h"
#include "config.h"

namespace rotacao {

namespace {

constexpr mcpwm_unit_t UNIDADE = MCPWM_UNIT_0;
constexpr mcpwm_capture_channel_id_t CANAL = MCPWM_SELECT_CAP0;
constexpr uint32_t PRESCALE_CAPTURA = 1;       // sem divisão: todas as bordas
constexpr float US_POR_S = 1000000.0f;

/** Dados compartilhados com a ISR. Acesso sempre sob a trava. */
struct DadosIsr {
    logica::CapturaPeriodo captura;
    volatile uint32_t ultima_borda_us = 0;
};

// Estado do módulo (encapsulado): a ISR precisa de acesso estático em DRAM
struct Estado {
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    DadosIsr isr;
    Leitura leitura = {};
    uint32_t bordas_anterior = 0;
    uint32_t ciclos = 0;
};

// Objeto de duração estática construído antes do main (sem guarda de inicialização),
// para a ISR poder usá-lo sem chamar código em flash.
Estado s_estado;

/**
 * ISR de captura (contexto de interrupção, código em IRAM). Mínima: só inteiros.
 * Retorna false: não precisa trocar de tarefa.
 */
bool IRAM_ATTR cb_captura(mcpwm_unit_t, mcpwm_capture_channel_id_t, const cap_event_data_t* ev, void*) {
    Estado& e = s_estado;
    portENTER_CRITICAL_ISR(&e.trava);
    if (e.isr.captura.borda(ev->cap_value, cfg::ROT_RUIDO_MIN_PCT, cfg::ROT_LACUNA_TICKS)) {
        e.isr.ultima_borda_us = static_cast<uint32_t>(esp_timer_get_time());
    }
    portEXIT_CRITICAL_ISR(&e.trava);
    return false;
}

}  // namespace

void iniciar() {
    // Auxilia contra fio solto; o pull-up externo de 10 kΩ continua obrigatório.
    pinMode(cfg::PIN_ROTACAO, INPUT_PULLUP);
    mcpwm_gpio_init(UNIDADE, MCPWM_CAP_0, cfg::PIN_ROTACAO);  // pull-up externo de 10 k a 3,3 V
    pinMode(cfg::PIN_ROTACAO, INPUT_PULLUP);

    mcpwm_capture_config_t c = {};
    c.cap_edge = MCPWM_NEG_EDGE;  // borda de descida (sinal invertido pelo PC817)
    c.cap_prescale = PRESCALE_CAPTURA;
    c.capture_cb = cb_captura;
    c.user_data = nullptr;
    mcpwm_capture_enable_channel(UNIDADE, CANAL, &c);
}

void atualiza(uint32_t agora_us, uint8_t ppr) {
    Estado& e = s_estado;

    // Cópia curta do que a ISR escreve
    logica::CapturaPeriodo cap;
    uint32_t ultima_borda_us;
    portENTER_CRITICAL(&e.trava);
    cap = e.isr.captura;
    ultima_borda_us = e.isr.ultima_borda_us;
    portEXIT_CRITICAL(&e.trava);

    uint32_t periodos[logica::CAPTURA_TAM];
    const size_t n = cap.copia(periodos);

    Leitura l = {};
    l.bordas_total = cap.bordas();
    l.rejeitadas = cap.rejeitadas();
    l.valida = logica::rotacao_valida(agora_us, ultima_borda_us, cfg::ROT_TIMEOUT_US, n);
    if (l.valida) {
        const float ticks = logica::periodo_filtrado(periodos, n);
        l.rpm = logica::rpm_de_periodo(ticks, static_cast<float>(cfg::ROT_CLK_HZ), static_cast<float>(ppr));
        l.periodo_us = ticks * US_POR_S / static_cast<float>(cfg::ROT_CLK_HZ);
        l.hz = l.periodo_us > 0.0f ? US_POR_S / l.periodo_us : 0.0f;
    }

    // Bordas por segundo: diferença do contador a cada 1 s
    e.ciclos++;
    portENTER_CRITICAL(&e.trava);
    l.bordas_por_s = e.leitura.bordas_por_s;
    if (e.ciclos >= cfg::ROT_BORDAS_JANELA_CICLOS) {
        l.bordas_por_s = static_cast<float>(l.bordas_total - e.bordas_anterior);
        e.bordas_anterior = l.bordas_total;
        e.ciclos = 0;
    }
    e.leitura = l;
    portEXIT_CRITICAL(&e.trava);
}

Leitura ler() {
    Estado& e = s_estado;
    portENTER_CRITICAL(&e.trava);
    const Leitura l = e.leitura;
    portEXIT_CRITICAL(&e.trava);
    return l;
}

}  // namespace rotacao
