#include "enlace_uart.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "bomba.h"
#include "config.h"
#include "controle.h"
#include "logica.h"
#include "protocolo.h"
#include "remoto.h"
#include "seguranca.h"

namespace enlace {

namespace {

constexpr uart_port_t PORTA = static_cast<uart_port_t>(cfg::UART_NUM);
constexpr uint8_t RX_TIMEOUT_SIMBOLOS = 2;       // fim de quadro detectado ~22 us após o último byte
constexpr uint8_t RX_LIMIAR_CHEIO = protocolo::TAM_CMD;  // evento assim que 16 bytes chegam
constexpr size_t BLOCO_LEITURA = 64;
constexpr float DUTY_X10 = 10.0f;
constexpr float U16_MAX = 65535.0f;

struct Estado {
    QueueHandle_t fila = nullptr;
    protocolo::Parser parser;
    uint8_t seq_anterior = 0;
    bool tem_seq = false;
    uint8_t bloco[BLOCO_LEITURA] = {};
    uint8_t tel[protocolo::TAM_TEL] = {};
};

Estado& estado() {
    static Estado e;
    return e;
}

uint16_t para_u16(float v) {
    return static_cast<uint16_t>(logica::limita(v + 0.5f, 0.0f, U16_MAX));
}

/** Monta e envia o TEL em resposta ao CMD de número seq. Devolve o instante do fim do envio. */
void responde(Estado& e, uint8_t seq_eco, int64_t t_evento_us) {
    const seguranca::Status st = seguranca::status();
    const controle::Estatisticas es = controle::estatisticas();
    const remoto::Contadores u = remoto::contadores();

    protocolo::Tel t = {};
    t.seq_eco = seq_eco;
    t.t_escravo_ms = millis();
    t.rpm = para_u16(st.rpm);
    t.duty_x10 = para_u16(st.duty_atual * DUTY_X10);
    t.i_rms_ma = protocolo::i_rms_para_tel(st.corr_valida, st.i_rms_ma);  // 0xFFFF = corrente inválida
    t.estado = static_cast<uint8_t>(st.estado);
    t.falhas = st.falhas;
    t.jitter_max_us = es.tem_janela ? protocolo::satura_u16(es.janela.jitter_abs_max_us) : 0;
    t.wcet_us = es.tem_janela ? protocolo::satura_u16(es.janela.wcet_us) : 0;
    t.quadros_perdidos = protocolo::satura_u16(u.cmd_perdidos);
    t.bomba_ms_acum = bomba::ler().acumulado_ms;

    const size_t n = protocolo::empacota_tel(t, e.tel);
    uart_write_bytes(PORTA, e.tel, n);  // 28 bytes (TAM_TEL) cabem no FIFO de 128: não espera

    const int64_t fim_us = esp_timer_get_time();
    remoto::conta_resposta(static_cast<uint32_t>(fim_us - t_evento_us), cfg::UART_PRAZO_TEL_US);
}

/** Trata um CMD que passou no CRC. */
void trata_cmd(Estado& e, int64_t t_evento_us) {
    protocolo::Cmd c = {};
    if (protocolo::desempacota_cmd(e.parser.quadro(), e.parser.tamanho(), c) != protocolo::Resultado::OK) {
        remoto::conta_crc_erro();
        return;
    }
    if (e.tem_seq && c.seq == e.seq_anterior) {  // seq repetida: descarta e conta
        remoto::conta_seq_repetida();
        return;
    }
    if (e.tem_seq) {
        const uint8_t salto = static_cast<uint8_t>(c.seq - e.seq_anterior - 1U);
        if (salto > 0 && salto < cfg::UART_SALTO_SEQ_MAX) remoto::conta_cmd_perdidos(salto);
    }
    e.seq_anterior = c.seq;
    e.tem_seq = true;

    remoto::publica(c, millis());
    responde(e, c.seq, t_evento_us);
}

/** Lê o que o driver tem e alimenta o parser. */
void le_e_processa(Estado& e, size_t disponiveis, int64_t t_evento_us) {
    uint32_t pendentes_lidos = 0;
    while (disponiveis > 0) {
        const size_t pedir = disponiveis < BLOCO_LEITURA ? disponiveis : BLOCO_LEITURA;
        const int lidos = uart_read_bytes(PORTA, e.bloco, pedir, 0);  // timeout 0: só o que já chegou
        if (lidos <= 0) break;
        disponiveis -= static_cast<size_t>(lidos);
        pendentes_lidos += static_cast<uint32_t>(lidos);
        for (int i = 0; i < lidos; i++) {
            switch (e.parser.alimenta(e.bloco[i], static_cast<uint32_t>(t_evento_us))) {
                case protocolo::Parser::Evento::CMD_OK:
                    trata_cmd(e, t_evento_us);
                    break;
                case protocolo::Parser::Evento::CRC_ERRO:
                    remoto::conta_crc_erro();
                    break;
                case protocolo::Parser::Evento::TIPO_ERRO:
                    remoto::conta_tipo_erro();
                    break;
                case protocolo::Parser::Evento::TEL_OK:  // o mestre não manda TEL: ignora
                case protocolo::Parser::Evento::NADA:
                    break;
            }
        }
    }
    // Diagnóstico do enlace: bytes brutos que chegaram e quantos o parser descartou
    if (pendentes_lidos > 0) remoto::conta_bytes(pendentes_lidos, e.parser.bytes_descartados());
}

void tarefa_uart(void*) {
    Estado& e = estado();
    esp_task_wdt_add(nullptr);
    for (;;) {
        uart_event_t ev;
        // Espera por EVENTO do driver. O timeout só serve para alimentar o watchdog.
        if (xQueueReceive(e.fila, &ev, pdMS_TO_TICKS(cfg::UART_ESPERA_EVENTO_MS)) == pdTRUE) {
            const int64_t t_evento_us = esp_timer_get_time();
            switch (ev.type) {
                case UART_DATA:
                    le_e_processa(e, ev.size, t_evento_us);
                    break;
                case UART_FIFO_OVF:
                case UART_BUFFER_FULL:
                    remoto::conta_erro_uart();
                    uart_flush_input(PORTA);
                    xQueueReset(e.fila);
                    e.parser.zera();
                    break;
                case UART_FRAME_ERR:   // erro de quadro: típico de baud rate diferente
                case UART_PARITY_ERR:
                case UART_BREAK:
                    remoto::conta_erro_uart();
                    break;
                default:
                    break;
            }
        }
        esp_task_wdt_reset();
    }
}

}  // namespace

bool iniciar() {
    Estado& e = estado();

    uart_config_t c = {};
    c.baud_rate = static_cast<int>(cfg::UART_BAUD);
    c.data_bits = UART_DATA_8_BITS;
    c.parity = UART_PARITY_DISABLE;
    c.stop_bits = UART_STOP_BITS_1;
    c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    c.source_clk = UART_SCLK_APB;

    if (uart_driver_install(PORTA, cfg::UART_RX_BUFFER, cfg::UART_TX_BUFFER, cfg::UART_FILA_EVENTOS, &e.fila, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(PORTA, &c) != ESP_OK) return false;
    if (uart_set_pin(PORTA, cfg::PIN_UART2_TX, cfg::PIN_UART2_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return false;
    }
    gpio_set_pull_mode(static_cast<gpio_num_t>(cfg::PIN_UART2_RX), GPIO_PULLUP_ONLY);  // linha ociosa em nível alto
    uart_set_rx_timeout(PORTA, RX_TIMEOUT_SIMBOLOS);
    uart_set_rx_full_threshold(PORTA, RX_LIMIAR_CHEIO);

    return xTaskCreatePinnedToCore(tarefa_uart, "uart", cfg::PILHA_UART, nullptr, cfg::PRIO_UART, nullptr,
                                   cfg::NUCLEO_COMUNICACAO) == pdPASS;
}

}  // namespace enlace
