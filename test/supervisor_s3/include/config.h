/**
 * config.h - Supervisor master (ESP32-S3). Valores marcados PROVISORIO devem ser calibrados na bancada.
 */
#pragma once

#include <stdint.h>

namespace cfg {

// Banco de provas em baixa tensão: sensores MLX podem estar ausentes.
// A ausência continua registrada no diagnóstico, mas não força EMERGÊNCIA.
constexpr bool BANCO_PROVAS = true;

// ---------------------------------------------------------------------------
// PINOS
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_MLX1_SDA = 8;     // MLX1 (massa): Wire, I2C 100 kHz
constexpr uint8_t PIN_MLX1_SCL = 9;
constexpr uint8_t PIN_MLX2_SDA = 15;    // MLX2 (agua): Wire1
constexpr uint8_t PIN_MLX2_SCL = 16;
constexpr uint8_t PIN_LED_D1 = 11;      // verde
constexpr uint8_t PIN_LED_D2 = 12;      // amarelo
constexpr uint8_t PIN_LED_D3 = 13;      // vermelho
constexpr uint8_t PIN_BUZZER = 14;      // 2N2222 no buzzer
constexpr uint8_t PIN_ACK = 21;         // botao ACK, pull-up, ativo em nivel baixo
constexpr uint8_t PIN_UART_TX = 17;     // -> RX2 (GPIO16) do DevKit
constexpr uint8_t PIN_UART_RX = 18;     // <- TX2 (GPIO17) do DevKit

// ---------------------------------------------------------------------------
// UART COM O DEVKIT (mesmo protocolo do no do motor: CRC-16/CCITT-FALSE)
// ---------------------------------------------------------------------------
constexpr uint32_t UART_BAUD = 921600;
constexpr uint32_t PERIODO_CMD_MS = 50;     // CMD a cada 50 ms
constexpr uint32_t TEL_TIMEOUT_MS = 500;    // sem TEL por isso: falha de comunicacao
constexpr uint8_t TAM_CMD = 16;
constexpr uint8_t TAM_TEL = 28;

// ---------------------------------------------------------------------------
// MLX90614 (SMBus, endereco padrao 0x5A, registro Tobj1 = 0x07, 0,02 K por bit)
// ---------------------------------------------------------------------------
constexpr uint8_t MLX_ENDERECO = 0x5A;
constexpr uint8_t MLX_REG_TOBJ1 = 0x07;
constexpr float MLX_T_MIN_C = -20.0f;
constexpr float MLX_T_MAX_C = 120.0f;
constexpr uint8_t MLX_FALHAS_CICLOS = 5;    // leitura invalida 5 vezes seguidas: FALHA
constexpr uint32_t MLX_PERIODO_MS = 250;

// ---------------------------------------------------------------------------
// PROCESSO (PROVISORIO - calibrar)
// ---------------------------------------------------------------------------
constexpr float MASSA_G = 2000.0f;          // g de massa na cuba (PROVISORIO)
constexpr float CP_MASSA = 2.7f;            // kJ/(kg C) (PROVISORIO)
constexpr float CP_AGUA = 4.18f;            // kJ/(kg C)
constexpr float TEMP_SET_C = 25.5f;         // temperatura alvo da massa (PROVISORIO)
constexpr float TEMP_PISO_C = 24.5f;        // abaixo disso nao dosa agua
constexpr float TW_PADRAO_C = 20.0f;        // temperatura da agua se MLX2 invalido
constexpr float DT_MARGEM_TW_C = 0.5f;      // se T - Tw <= isso, sem feed-forward

// ---------------------------------------------------------------------------
// CONTROLE DE AGUA (PI + feed-forward)
// ---------------------------------------------------------------------------
constexpr float KP_G_POR_C = 5.0f;          // g por C (PROVISORIO)
constexpr float KI_G_POR_C_S = 0.05f;       // g por (C s) (PROVISORIO)
constexpr float PERIODO_PI_S = 30.0f;       // uma decisao a cada 30 s
constexpr float DOSE_MIN_G = 2.0f;          // abaixo disso descarta
constexpr float DOSE_MAX_G = 15.0f;         // acima disso divide em partes
constexpr float MS_POR_GRAMA = 100.0f;      // vazao de 10 g/s (PROVISORIO, calibrar)
constexpr uint16_t DOSE_MS_MAX = 2000;      // limite de um CMD
constexpr float H_INICIAL = 0.30f;          // hidratacao inicial (PROVISORIO)

// ---------------------------------------------------------------------------
// LOGICA PARACONSISTENTE (PROVISORIO - calibrar)
// ---------------------------------------------------------------------------
constexpr float MU_T_INI_C = 22.0f;         // mu_P = sat((T-22)/8)
constexpr float MU_T_ESC_C = 8.0f;
constexpr float MU_CRITICO = 0.75f;         // risco critico (28 C na celula P)
constexpr float LIMITE_RISCO = 0.5f;        // fronteira de contradicao / risco
constexpr float I_REF0_A = 3.0f;            // I_ref(h) = I_REF0 - I_REF_K * h
constexpr float I_REF_K_A = 1.0f;
constexpr float H_BASE = 0.40f;
constexpr float H_TETO = 0.80f;

// ---------------------------------------------------------------------------
// ROTACAO (comando ao DevKit). Niveis: 0 parado, 1 VEL1, 2 VEL2
// ---------------------------------------------------------------------------
constexpr uint16_t RPM_VEL1 = 1500;         // PROVISORIO (medir no tacometro)
constexpr uint16_t RPM_VEL2 = 3000;         // PROVISORIO

// ---------------------------------------------------------------------------
// SERIAL E LED/BUZZER
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t ACK_SILENCIO_MS = 30000; // ACK silencia o buzzer por 30 s
constexpr uint32_t BUZZER_TOM_HZ = 2500;

}  // namespace cfg
