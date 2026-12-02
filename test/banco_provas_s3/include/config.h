/**
 * config.h - Pinos e parâmetros do banco de provas (ESP32-S3 simulando a placa da EKM30).
 *
 * Topologia: o S3 ocupa o lugar da placa Electrolux, no lado "vivo" (vermelho) da Folha D da
 * placa de interface. Ele só enxerga o que a placa real enxergaria:
 *   - o cursor W do VR1 (tensão gerada pelo U2 a partir do PWM do DevKit);
 *   - a energização pelo relé K1 (aqui simulada por uma entrada lógica ligada ao GPIO13 (D13) do DevKit);
 * e gera o sinal OP do sensor do motor no CON1 (que chega ao DevKit pelo Q3 e pelo U3).
 * O S3 alimenta o lado da placa: 3V3 do S3 = C3+ (VR1 furo 1) e +VCC do CON1; GND do S3 = C3- e
 * GND do CON1. NUNCA faça isto com a placa EKM30 real ligada à rede.
 *
 * Todas as grandezas têm a unidade no comentário.
 */
#pragma once

#include <stdint.h>

namespace cfg {

constexpr const char* IDENTIDADE = "S3-SIMULADOR-MOTOR";

// ---------------------------------------------------------------------------
// PINOS (ESP32-S3 DevKitC-1). Evitar 0, 3, 19, 20, 45, 46 e 26 a 37.
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_CURSOR_ADC = 4;    // ADC: cursor W (VR1 furo 2), ligado DIRETO (C3+ = 3,3 V, sem divisor)
constexpr uint8_t PIN_PWM_IN = 5;        // OPCIONAL, diagnóstico: PWM do DevKit (GPIO25) ligado direto. Pull-down interno
constexpr uint8_t PIN_CON1_OP = 6;       // saída push-pull: OP do CON1 (-> R23 -> base do Q3). ALTO = pulso do sensor
constexpr uint8_t PIN_RELE_IN = 7;       // entrada: GPIO13 (D13) do DevKit; K1 fechado = nível baixo. Pull-up
constexpr uint8_t PIN_UART_TX = 17;      // OPCIONAL: UART1 mestre -> RX2 (GPIO16) do DevKit (modo REMOTO)
constexpr uint8_t PIN_UART_RX = 18;      // OPCIONAL: UART1 mestre <- TX2 (GPIO17) do DevKit

// ---------------------------------------------------------------------------
// ALIMENTAÇÃO DO LADO DA PLACA (fornecida pelo S3)
// ---------------------------------------------------------------------------
constexpr float C3_MAIS_V = 3.3f;        // V - tensão em C3+ (3V3 do S3). Na placa real: 5,14 V
constexpr float SIM_REDE_EQ_V = 127.0f;  // escala didática: 3,3 V do banco representa rede 127 V
constexpr float SIM_MOTOR_MIN_V = 20.0f; // faixa aproximada do manual para 127 V
constexpr float SIM_MOTOR_MAX_V = 40.0f;
constexpr float CURSOR_GANHO = 0.953f;   // W / C3+ com duty 100 % (4,9 V / 5,14 V na Folha D)
constexpr float CURSOR_V_MAX = C3_MAIS_V * CURSOR_GANHO;  // V - cursor esperado com duty 100 % (~3,15 V)
constexpr float CURSOR_DIVISOR = 1.0f;   // V_cursor = V_adc x divisor. 1 = GPIO4 direto no W

// ---------------------------------------------------------------------------
// COMPORTAMENTO DA PLACA ELECTROLUX SIMULADA
// ---------------------------------------------------------------------------
// A posição do "botão" é lida de forma ratiométrica, como um potenciômetro: posição = W / C3+.
constexpr uint32_t CURSOR_PERIODO_MS = 5;      // ms - leitura do cursor (o RC do W tem tau = 47 ms)
constexpr uint8_t CURSOR_AMOSTRAS = 16;        // média do ADC por leitura
constexpr uint32_t BOOT_PLACA_MS = 300;        // ms - tempo de "boot" do microcontrolador da placa ao energizar
constexpr bool EXIGE_ZERO_PADRAO = true;       // a placa exige o botão no zero ao ser energizada (hipótese do projeto)
constexpr float POSICAO_ZERO_MAX = 0.05f;      // fração - abaixo disso o botão está "no zero" (5 % = ~0,17 V)
constexpr uint32_t ZERO_CONFIRMA_MS = 200;     // ms - tempo no zero para destravar depois de uma partida fora do zero
constexpr bool RELE_IGNORA_PADRAO = false;     // true: considera a placa sempre energizada (sem fio no GPIO7)

// ---------------------------------------------------------------------------
// PLANTA SIMULADA (motor e sensor do CON1)
// ---------------------------------------------------------------------------
constexpr float K_RPM_POR_PCT_PADRAO = 66.0f;  // rpm de regime por % de posição do botão (100 % = 6600 rpm)
constexpr float TAU_S_PADRAO = 1.0f;           // s - constante de tempo da planta
constexpr uint8_t PPR_PADRAO = 1;              // pulsos por volta, PROVISÓRIO: manual não informa
constexpr uint8_t PPR_MAX = 64;
constexpr uint32_t PLANTA_TICK_US = 250;       // us - passo da planta e do gerador de pulsos (4 por ms: jitter de 0,25 ms)
constexpr uint32_t TICKS_POR_MS = 1000 / PLANTA_TICK_US;  // ticks por milissegundo (lógica de 1 ms roda a cada N ticks)
constexpr uint32_t PULSO_ALTO_TICKS = 4;       // ticks com OP em nível alto por pulso (1 ms)
constexpr float RPM_MAX_SIMULADO = 6600.0f;    // rpm - máximo do motor no manual, p. 7

// ---------------------------------------------------------------------------
// FAIXAS DO SELETOR E CARGA (PROVISÓRIO até medir o botão e a planta real)
// ---------------------------------------------------------------------------
constexpr uint8_t FAIXAS_SELETOR = 13;         // faixa 0 + 12 velocidades; Pulse usa o teto da faixa 12
constexpr float POSICAO_MORTA_MAX = 0.05f;     // fração - abaixo disso o botão permanece parado
constexpr float CARGA_MAX_PCT = 100.0f;        // % - limite do comando CARGA:x
constexpr float QUEDA_RPM_CARGA_MAX = 0.30f;   // fração - queda máxima de RPM em 100 % de carga
constexpr float FATOR_CORRENTE_CARGA_MAX = 0.50f; // fração - aumento máximo de corrente em 100 % de carga
constexpr float R_MOTOR_SIM_OHM = 7.0f;        // ohm - resistência provisória do motor (manual p. 17)
constexpr float V_MOTOR_SIM_MIN_V = 20.0f;     // V - terminal M1/M2 na faixa baixa (manual p. 15)
constexpr float V_MOTOR_SIM_MAX_V = 40.0f;     // V - terminal M1/M2 no topo (manual p. 15)
constexpr uint32_t HALL2_PWM_FREQ_HZ = 1000;   // Hz - portadora para o nível baixo não nulo, com RC externo
constexpr uint8_t HALL2_PWM_BITS = 8;          // bits - resolução da portadora HALL2
constexpr uint8_t HALL2_PWM_CHANNEL = 7;       // canal LEDC reservado ao sinal HALL2
constexpr uint8_t HALL2_DUTY_BAIXO = 77;       // contagens/255 ≈ 30 % do nível alto

// ---------------------------------------------------------------------------
// ENTRADA DA POSIÇÃO DO "BOTÃO" (BANCO_DE_PROVAS)
//   CURSOR      : posição = tensão do cursor (GPIO4) / C3+   (como o potenciômetro VR1)
//   PWM_DIRETO  : posição = duty do PWM medido no GPIO5 / 100 (não usa o GPIO4)
// ---------------------------------------------------------------------------
constexpr bool ENTRADA_PWM_DIRETO_PADRAO = true;  // true: inicia em PWM_DIRETO

// ---------------------------------------------------------------------------
// UART COM O DEVKIT (opcional: a placa Electrolux real não tem UART)
// ---------------------------------------------------------------------------
constexpr bool UART_ATIVA_PADRAO = false;      // liga com UART:ON para testar o modo REMOTO do DevKit
constexpr uint32_t UART_BAUD = 921600;         // bps, 8N1
constexpr uint32_t PERIODO_CMD_MS = 50;        // ms - CMD a cada 50 ms, como no S3 supervisor
constexpr uint32_t PRAZO_TEL_MS = 5;           // ms - TEL deve chegar antes disso após o CMD
constexpr uint8_t TAM_CMD = 16;                // bytes
constexpr uint8_t TAM_TEL = 28;                // bytes

// ---------------------------------------------------------------------------
// MEDIÇÃO DO PWM DIRETO (diagnóstico)
// ---------------------------------------------------------------------------
constexpr uint32_t PWM_TIMEOUT_US = 20000;     // us - sem borda por isso: PWM parado (nível fixo = 0 % ou 100 %)
constexpr uint32_t PWM_PERIODO_MIN_US = 100;   // us - período menor que isso é ruído (> 10 kHz)
constexpr uint32_t PWM_PERIODO_MAX_US = 20000; // us - período maior que isso não é o PWM esperado (< 50 Hz)
constexpr float PWM_FILTRO_ALFA = 0.05f;       // filtro exponencial do duty, aplicado a cada 1 ms (tau ~ 20 ms)
constexpr uint32_t DAQ_PERIODO_MS = 50;        // ms - DAQ a 20 Hz

// ---------------------------------------------------------------------------
// LIMITES DOS TESTES (editáveis, cada um com a unidade)
// ---------------------------------------------------------------------------
constexpr float TOL_CURSOR_V = 0.1f;           // V - erro máximo do cursor
constexpr float TOL_CON1_PCT = 2.0f;           // % - erro máximo da frequência gerada no CON1
constexpr uint32_t RTT_P99_LIMITE_US = 2000;   // us - RTT da UART, igual ao prazo de TEL

// ---------------------------------------------------------------------------
// SERIAL
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;

}  // namespace cfg
