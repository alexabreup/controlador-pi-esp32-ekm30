/**
 * main.cpp - Nó do motor da batedeira Electrolux EKM30 (bancada de testes), tempo real.
 *
 * Núcleo 1 (APP_CPU): SÓ controle.
 *   tarefa controle  prioridade configMAX_PRIORITIES - 2, ciclo de 20 ms disparado pela ISR do
 *                    timer de hardware do grupo 0 (alocada no núcleo 1). Ver controle.cpp.
 * Núcleo 0 (PRO_CPU): tudo que é comunicação.
 *   tarefa uart        por evento: protocolo mestre-escravo com o ESP32-S3 (enlace_uart.cpp)
 *   tarefa telemetria  50 ms: console serial, CSV, WebSocket e gravação na NVS
 *   Wi-Fi, AsyncTCP, esp_timer e as ISRs de captura (MCPWM), ADC (I2S) e UART
 *
 * A interrupção fica no núcleo que a aloca. O setup() roda no núcleo 1, por isso os periféricos com
 * interrupção são instalados por uma tarefa de inicialização fixada no núcleo 0.
 * Nenhum delay() bloqueante fora do setup. O watchdog de tarefa cobre controle, UART e telemetria.
 */
#include <Arduino.h>
#include <esp_task_wdt.h>

#include "bomba.h"
#include "config.h"
#include "console.h"
#include "controle.h"
#include "corrente.h"
#include "enlace_uart.h"
#include "leds.h"
#include "persist.h"
#include "pwm_vr1.h"
#include "rele.h"
#include "rotacao.h"
#include "seguranca.h"
#include "web.h"

namespace {

constexpr uint32_t PILHA_INICIALIZACAO = 8192;  // o Wi-Fi e o LittleFS usam bastante pilha
constexpr UBaseType_t PRIO_INICIALIZACAO = 5;

void tarefa_telemetria(void*) {
    esp_task_wdt_add(nullptr);
    TickType_t ultimo = xTaskGetTickCount();
    for (;;) {
        const uint32_t agora = millis();
        console::passo(agora);
        web::passo(agora);
        // Escrita na NVS fora da tarefa de controle e só com a máquina DESLIGADA e o relé aberto
        persist::gravar_pendentes(seguranca::gravacao_liberada());
        esp_task_wdt_reset();
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(cfg::COMUNICACAO_PERIODO_MS));
    }
}

void cria_tarefa_nucleo0(TaskFunction_t fn, const char* nome, uint32_t pilha, UBaseType_t prio) {
    if (xTaskCreatePinnedToCore(fn, nome, pilha, nullptr, prio, nullptr, cfg::NUCLEO_COMUNICACAO) != pdPASS) {
        Serial.printf("ERRO: nao foi possivel criar a tarefa %s\n", nome);
    }
}

/**
 * Instala, no NÚCLEO 0, os periféricos cujas interrupções não devem cair no núcleo de controle:
 * captura MCPWM, ADC por I2S/DMA, UART2 e o Wi-Fi. Roda uma vez e termina.
 */
void tarefa_inicializacao_nucleo0(void* arg) {
    const TaskHandle_t chamador = static_cast<TaskHandle_t>(arg);
    rotacao::iniciar();
    if (!corrente::iniciar()) Serial.println(F("ERRO: ADC/I2S da corrente nao iniciou"));
    web::iniciar();
    if (!enlace::iniciar()) Serial.println(F("ERRO: UART2 (S3) nao iniciou"));
    xTaskNotifyGive(chamador);
    vTaskDelete(nullptr);
}

}  // namespace

void setup() {
    // 1) Estado seguro primeiro: PWM em 0, relé aberto, bomba desligada, LEDs apagados
    pwm_vr1::iniciar();
    rele::iniciar();
    bomba::iniciar();
    leds::iniciar();

    Serial.begin(cfg::SERIAL_BAUD);

    // 2) Estado dos módulos (construído aqui, antes das tarefas)
    persist::iniciar();
    seguranca::iniciar();
    leds::autoteste();  // 3 x 300 ms (delay permitido no setup)

    // Watchdog de tarefa: em caso de travamento o ESP32 reinicia (relé abre, PWM = 0)
    esp_task_wdt_init(cfg::WDT_TIMEOUT_S, true);

    // 3) Periféricos com interrupção, alocados no núcleo 0. O setup espera (pode bloquear).
    if (xTaskCreatePinnedToCore(tarefa_inicializacao_nucleo0, "init_n0", PILHA_INICIALIZACAO,
                                xTaskGetCurrentTaskHandle(), PRIO_INICIALIZACAO, nullptr,
                                cfg::NUCLEO_COMUNICACAO) != pdPASS ||
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(cfg::INICIALIZACAO_ESPERA_MS)) == 0) {
        Serial.println(F("ERRO: inicializacao do nucleo 0 nao terminou"));
    }
    console::iniciar();

    // 4) Controle no núcleo 1 (a ISR do timer fica lá) e telemetria no núcleo 0
    if (!controle::iniciar()) Serial.println(F("ERRO: tarefa de controle nao iniciou"));
    cria_tarefa_nucleo0(tarefa_telemetria, "telemetria", cfg::PILHA_COMUNICACAO, cfg::PRIO_COMUNICACAO);
}

void loop() {
    // Tudo roda nas tarefas FreeRTOS; a tarefa do Arduino não é mais necessária.
    vTaskDelete(nullptr);
}
