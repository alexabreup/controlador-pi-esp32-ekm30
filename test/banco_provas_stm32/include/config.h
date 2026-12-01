/**
 * config.h - Pinos e parametros do simulador do motor EKM30 em STM32 Blue Pill (STM32F103C8T6).
 *
 * Replica o papel do test/banco_provas_s3: o Blue Pill ocupa o lugar da placa Electrolux, no
 * lado "vivo" (vermelho) da Folha D da placa de interface. Ele so enxerga o que a placa real
 * enxergaria: o cursor W do VR1 e a energizacao comandada pelo rele K1 (GPIO26 do DevKit,
 * ativo em nivel BAIXO - modulo de reles ativo em nivel baixo, commit 11044bb). Gera o sinal
 * OP do sensor do motor no CON1, que chega ao GPIO27 do DevKit pelo Q3 e pelo U3 (invertido).
 *
 * Timeres:
 *   TIM2 (16 bits): PWM do OP em PA0 (TIM2_CH1), alta precisao sem polling; interrupcao de
 *   overflow conta os pulsos gerados (1 por periodo).
 *   TIM3 (16 bits): tick de controle a 1 kHz (planta, rele, boot, janela de bordas/s).
 *
 * Todas as grandezas tem a unidade no comentario.
 */
#pragma once

#include <stdint.h>

// Necessario para os macros de pino da variante do Blue Pill (PA0, PA1, PB0,
// PB5): o core os define como numeros de pino resolvidos pela propria
// variante (PILL_F103Cx), imunes a renumeracao do array digitalPin[].
#include "Arduino.h"

namespace cfg {

constexpr const char* IDENTIDADE = "STM32-SIMULADOR-MOTOR";

// ---------------------------------------------------------------------------
// PINOS (STM32 Blue Pill, nucleo STM32duino, variante PILL_F103Cx). Evitar
// PA13/PA14 (SWD) e PA15/PB3/PB4 (JTAG). Os macros PA0/PA1/PB0/PB5 abaixo
// apontam para os pinos fisicos certos em qualquer API uint32_t do core
// (pinMode, digitalRead, analogRead, attachInterrupt, HardwareTimer::setMode).
// ---------------------------------------------------------------------------
constexpr uint32_t PIN_OP_OUT = PA0;      // PA0 (TIM2_CH1): saida push-pull do OP do CON1 (-> R23 -> base do Q3). ALTO = pulso
constexpr uint32_t PIN_CURSOR_ADC = PA1; // PA1 (ADC1_IN1): cursor W (VR1 furo 2). Direto: W <= C3+ = 3,3 V
constexpr uint32_t PIN_RELE_IN = PB0;     // PB0: leitura do comando do rele K1 (GPIO26 do DevKit). K1 fechado = nivel BAIXO. Pull-up
constexpr uint32_t PIN_PWM_IN = PB5;      // PB5, OPCIONAL: PWM direto do GPIO25 do DevKit (diagnostico, modo PWM_DIRETO)
// Console serial: USART1 em PA9 (TX) e PA10 (RX), via adaptador USB-TTL 3,3 V.

// ---------------------------------------------------------------------------
// ALIMENTACAO DO LADO DA PLACA (fornecida pelo Blue Pill)
// ---------------------------------------------------------------------------
constexpr float C3_MAIS_V = 3.3f;        // V - tensao em C3+ (3V3 do Blue Pill). Na placa real: 5,14 V
constexpr float ADC_VREF_V = 3.3f;       // V - referencia do ADC do STM32
constexpr uint16_t ADC_MAX = 4095;       // contagens - resolucao de 12 bits
constexpr float CURSOR_DIVISOR = 1.0f;   // V_cursor = V_adc x divisor. 1 = PA1 direto no W (W <= C3+)
constexpr uint32_t CURSOR_PERIODO_MS = 5;   // ms - leitura do cursor (o RC do W tem tau = 47 ms)
constexpr uint8_t CURSOR_AMOSTRAS = 16;     // media do ADC por leitura

// ---------------------------------------------------------------------------
// COMPORTAMENTO DA PLACA ELECTROLUX SIMULADA
// ---------------------------------------------------------------------------
constexpr uint32_t BOOT_PLACA_MS = 300;      // ms - boot do microcontrolador da placa ao energizar
constexpr bool EXIGE_ZERO_PADRAO = true;      // a placa exige o botao no zero ao ser energizada (hipotese do projeto)
constexpr float POSICAO_ZERO_MAX = 0.05f;     // fracao - abaixo disso o botao esta "no zero" (5 %)
constexpr uint32_t ZERO_CONFIRMA_MS = 200;    // ms - tempo no zero para destravar apos uma partida fora do zero
constexpr bool RELE_IGNORA_PADRAO = false;    // true: placa sempre energizada (ignora o fio do rele)

// ---------------------------------------------------------------------------
// PLANTA SIMULADA (motor e sensor do CON1)
// ---------------------------------------------------------------------------
constexpr uint32_t TICK_CONTROLE_MS = 1;    // ms - passo da planta e da logica de placa (TIM3, 1 kHz)
constexpr float TAU_S_PADRAO = 1.0f;         // s - constante de tempo da planta
constexpr uint8_t PPR_PADRAO = 1;           // pulsos por volta, PROVISORIO: manual nao informa
constexpr uint8_t PPR_MAX = 64;
constexpr float RPM_MAX_SIMULADO = 6600.0f;  // rpm - maximo do motor no manual, p. 7
constexpr uint32_t PULSO_ALTO_US = 1000;     // us - OP em nivel alto por pulso (1 ms, como no S3)
constexpr float F_OP_MIN_HZ = 1.0f;         // Hz - abaixo disso o OP fica em nivel baixo (motor parado)
constexpr uint32_t OP_ATUALIZA_MS = 20;    // ms - intervalo minimo entre reconfiguracoes do TIM2 EM MARCHA (a rampa
                                           // nao pode reconfigurar a cada tick de 1 ms: ver README, TIM2)
constexpr float OP_ATUALIZA_DELTA_HZ = 0.25f; // Hz - so reconfigura em marcha se a frequencia andou pelo menos isso

// ---------------------------------------------------------------------------
// FAIXAS DO SELETOR E CARGA (PROVISORIO ate medir o botao e a planta real)
// ---------------------------------------------------------------------------
constexpr uint8_t FAIXAS_SELETOR = 12;            // 12 velocidades + a faixa 0 (parada)
constexpr float POSICAO_MORTA_MAX = 0.05f;        // fracao - abaixo disso o botao permanece parado
constexpr float CARGA_MAX_PCT = 100.0f;           // % - limite do comando CARGA:x
constexpr float QUEDA_RPM_CARGA_MAX = 0.30f;      // fracao - queda maxima de RPM em 100 % de carga
constexpr float FATOR_CORRENTE_CARGA_MAX = 0.50f; // fracao - aumento maximo de corrente em 100 % de carga
constexpr float R_MOTOR_SIM_OHM = 7.0f;           // ohm - resistencia provisoria do motor (manual p. 17)
constexpr float V_MOTOR_SIM_MIN_V = 20.0f;        // V - terminal M1/M2 na faixa baixa (manual p. 15)
constexpr float V_MOTOR_SIM_MAX_V = 40.0f;        // V - terminal M1/M2 no topo (manual p. 15)

// ---------------------------------------------------------------------------
// ENTRADA DA POSICAO DO "BOTAO"
//   CURSOR     : posicao = tensao do cursor (PA1) / C3+ (como o potenciometro VR1)
//   PWM_DIRETO : posicao = duty do PWM medido no PB5 / 100 (opcional, diagnostico)
// ---------------------------------------------------------------------------
constexpr bool ENTRADA_PWM_DIRETO_PADRAO = false;  // false: inicia em CURSOR (o padrao do Blue Pill e analogico)

// ---------------------------------------------------------------------------
// MEDIÇÃO DO PWM DIRETO (diagnostico, modo PWM_DIRETO)
// ---------------------------------------------------------------------------
constexpr uint32_t PWM_TIMEOUT_US = 20000;     // us - sem borda por isso: PWM parado (nivel fixo = 0 % ou 100 %)
constexpr uint32_t PWM_PERIODO_MIN_US = 100;   // us - periodo menor que isso e ruido (> 10 kHz)
constexpr uint32_t PWM_PERIODO_MAX_US = 20000; // us - periodo maior que isso nao e o PWM esperado (< 50 Hz)
constexpr float PWM_FILTRO_ALFA = 0.05f;      // filtro exponencial do duty, aplicado a cada 1 ms (tau ~ 20 ms)

// ---------------------------------------------------------------------------
// SERIAL (console do simulador; nao existe barramento UART de mestre no Blue Pill)
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t DAQ_PERIODO_MS = 50;        // ms - DAQ a 20 Hz

// ---------------------------------------------------------------------------
// LIMITES DOS TESTES
// ---------------------------------------------------------------------------
constexpr float TOL_CURSOR_V = 0.1f;   // V - erro maximo do cursor
constexpr float TOL_CON1_PCT = 2.0f;   // % - erro maximo da frequencia gerada no CON1

}  // namespace cfg
