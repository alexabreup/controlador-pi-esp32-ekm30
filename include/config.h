/**
 * config.h - Todos os pinos, frequências, limites e valores padrão do projeto.
 *
 * Nenhum "número mágico" deve aparecer fora deste arquivo.
 * Hardware: ESP32-WROOM-32 DevKit V1 + placa ORIGINAL da batedeira Electrolux EKM30
 * (127 V, VIVA). O ESP32 só se comunica com ela por dois optoacopladores PC817.
 * O GND do ESP32 NUNCA é ligado à placa da batedeira.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------------------
// PINOS (numeração GPIO do ESP32)
// Não usar: GPIO 0, 2, 12, 15 (strapping/boot) nem 6 a 11 (flash).
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_PWM_VR1 = 25;    // Canal 1: PWM -> 470 ohm -> LED do PC817 U2 (substitui o VR1)
constexpr uint8_t PIN_ROTACAO = 27;    // Canal 2: transistor do PC817 U3 (pull-up externo 10k a 3,3 V). INVERTIDO
// Módulo de 4 relés 5 V, entradas IN1..IN4 ativas em nível BAIXO (datasheet).
// K1 é o único canal usado pelo controle da batedeira; os demais ficam reservados.
constexpr uint8_t PIN_RELE_K1 = 13;    // IN1: alimentação da placa/motor (D13)
constexpr uint8_t PIN_RELE_K2 = 18;    // IN2: reservado
constexpr uint8_t PIN_RELE_K3 = 23;    // IN3: reservado
constexpr uint8_t PIN_RELE_K4 = 32;    // IN4: reservado
constexpr uint8_t PIN_RELE = PIN_RELE_K1;
constexpr uint8_t PIN_LED_VERDE = 19;  // LED verde (330 ohm), ativo em nível alto
constexpr uint8_t PIN_LED_AMARELO = 21;   // LED amarelo
constexpr uint8_t PIN_LED_VERMELHO = 22;  // LED vermelho

constexpr uint8_t PIN_BOMBA = 33;       // Bomba peristáltica: gate do MOSFET IRLZ44N, ativo ALTO
constexpr uint8_t PIN_SCT013_ADC = 35;  // ADC1_CH7: sensor de corrente SCT-013 (montagem real no GPIO35)
constexpr uint8_t PIN_UART2_RX = 16;    // UART2 <- ESP32-S3 supervisor
constexpr uint8_t PIN_UART2_TX = 17;    // UART2 -> ESP32-S3 supervisor

// ---------------------------------------------------------------------------
// BOMBA PERISTÁLTICA (dose_ms do CMD do S3)
// ---------------------------------------------------------------------------
constexpr bool BOMBA_ATIVA_ALTO = true;          // nível ALTO liga o MOSFET
constexpr uint32_t DOSE_MS_MAX = 5000;           // ms - maior pulso aceito (dose maior é limitada). AJUSTAR NA BANCADA

constexpr bool RELE_ATIVO_ALTO = false; // datasheet: entrada LOW aciona o relé

// ---------------------------------------------------------------------------
// CANAL 1 - PWM do comando de velocidade (LEDC)
// Tensão no cursor do VR1 ~= V_CURSOR_MAX * duty
// ---------------------------------------------------------------------------
constexpr uint8_t PWM_CANAL = 0;             // canal LEDC
constexpr uint32_t PWM_FREQ_HZ = 1000;       // 1 kHz
constexpr uint8_t PWM_BITS = 12;             // resolução de 12 bits
constexpr float V_CURSOR_MAX = 4.9f;         // V no cursor com duty = 100 %
// ATENÇÃO: no banco de provas a posição do seletor vale duty/100 e 6600 rpm exige 100 %.
// RECALIBRAR (duty_max e teto) antes de usar com o motor REAL da EKM30.
constexpr float DUTY_TETO_ABSOLUTO = 100.0f; // % - teto no código, não pode ser excedido (banco: 6600 rpm = 100 %)
constexpr float DUTY_MAX_PADRAO = 100.0f;    // % - limite configurável (12ª posição/Pulse exige 100 % no banco)
constexpr float DUTY_V1_PADRAO = 20.0f;      // % - OBSOLETO: só atalho de calibração VEL 1
constexpr float DUTY_V2_PADRAO = 35.0f;      // % - OBSOLETO: só atalho de calibração VEL 2
constexpr float DUTY_PASSO_CAL = 0.5f;       // % - passo do duty no modo calibração
constexpr float RAMPA_SUBIDA_PCT_S = 10.0f;  // % por segundo ao subir (descida é imediata)
constexpr uint8_t NIVEL_MAX = 12;            // níveis discretos: 0 (desligado) a 12 (velocidades)

// ---------------------------------------------------------------------------
// MOTOR EKM30 (dados do manual de serviço, código 4713AABR409, PNC 900921573-00)
// ---------------------------------------------------------------------------
constexpr uint8_t VELOCIDADES = 12;          // velocidades discretas do seletor (manual p. 4)
constexpr uint8_t POSICAO_PULSE = 13;        // 13ª posição: Pulse (momentânea, velocidade máxima)
constexpr float RPM_MOTOR_MAX = 6600.0f;     // rpm - rotação do motor (manual p. 7)
constexpr float V_MOTOR_MIN_V = 20.0f;       // V nos terminais M1/M2 na velocidade 1 (manual)
constexpr float V_MOTOR_MAX_V = 40.0f;      // V nos terminais M1/M2 na velocidade máxima/Pulse (manual)
constexpr float R_MOTOR_OHM = 7.0f;          // ohm (±10 %) - fios branco/preto, cabo fora da tomada
constexpr uint32_t PULSE_RENOVA_MS = 200;    // ms - renovação exigida do comando Pulse (web)
constexpr uint32_t PULSE_MAX_MS = 5000;      // ms - duração máxima do Pulse (PROVISÓRIO)
constexpr float REGIME_DUTY_MINIMO_PCT = 30.0f;  // % - acima disso conta como carga pesada (10/20 min)

// ---------------------------------------------------------------------------
// CANAL 2 - Medição de rotação (captura de período por MCPWM, ver ROTAÇÃO POR CAPTURA DE PERÍODO abaixo)
// ---------------------------------------------------------------------------
constexpr uint8_t PPR_PADRAO = 1;             // pulsos por volta (DESCONHECIDO: calibrar)
constexpr uint8_t PPR_MAX = 64;
constexpr float RPM_MAX_PADRAO = 7000.0f;     // rpm - limite de sobre-rotação
constexpr float RPM_MAX_MIN = 1000.0f;        // menor valor aceito para o limite configurável
constexpr float RPM_MAX_ABS = 12000.0f;       // maior valor aceito para o limite configurável

// ---------------------------------------------------------------------------
// RELÉ E PARTIDA SEGURA
// ---------------------------------------------------------------------------
constexpr uint32_t REL_ZERO_PREVIO_MS = 1000;  // duty = 0 por pelo menos 1 s antes de fechar
constexpr uint32_t REL_ESTABILIZA_MS = 1500;   // espera após fechar, antes de liberar o comando
constexpr uint32_t REL_DESLIGA_MS = 500;       // duty = 0 por 0,5 s antes de abrir

// ---------------------------------------------------------------------------
// SEGURANÇA
// ---------------------------------------------------------------------------
constexpr float SEM_ROT_DUTY_MIN = 10.0f;            // % - acima disso, rpm = 0 é falha
constexpr uint32_t SEM_ROT_TEMPO_MS = 3000;          // 3 s sem rotação
constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 2000;      // homem-morto: 2 s sem heartbeat
constexpr uint32_t REGIME_MAX_LIGADO_MS = 10UL * 60UL * 1000UL;  // 10 min de motor ligado
constexpr uint32_t REGIME_BLOQUEIO_MS = 20UL * 60UL * 1000UL;    // 20 min de bloqueio
constexpr uint32_t AVISO_DURACAO_MS = 6000;          // tempo de exibição de um aviso
constexpr uint32_t WDT_TIMEOUT_S = 5;                // watchdog de tarefa

// ---------------------------------------------------------------------------
// LEDs
// ---------------------------------------------------------------------------
constexpr uint32_t LED_AUTOTESTE_MS = 300;  // cada LED, em sequência, na inicialização

// ---------------------------------------------------------------------------
// FREERTOS
// ---------------------------------------------------------------------------
constexpr uint32_t COMUNICACAO_PERIODO_MS = 50;    // console serial e WebSocket
constexpr uint32_t TELEMETRIA_PERIODO_MS = 250;    // 4 Hz (WebSocket e CSV serial)
constexpr uint32_t PILHA_CONTROLE = 6144;
constexpr uint32_t PILHA_COMUNICACAO = 8192;
constexpr uint8_t PRIO_COMUNICACAO = 1;
constexpr uint8_t NUCLEO_APLICACAO = 1;            // núcleo do controle (APP_CPU): SÓ controle
constexpr uint8_t NUCLEO_COMUNICACAO = 0;          // núcleo da UART, telemetria, Wi-Fi e web (PRO_CPU)
constexpr size_t FILA_COMANDOS_TAM = 8;

// ---------------------------------------------------------------------------
// SERIAL
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr size_t SERIAL_LINHA_MAX = 48;

// ---------------------------------------------------------------------------
// WI-FI / WEB
// ---------------------------------------------------------------------------
constexpr char AP_SSID[] = "EKM30-Bancada";
constexpr char AP_SENHA[] = "ekm30bancada";  // TROCAR antes de usar fora do laboratório (mín. 8 caracteres)
constexpr uint8_t AP_IP[4] = {192, 168, 4, 1};
constexpr uint8_t AP_MASCARA[4] = {255, 255, 255, 0};
constexpr uint32_t WIFI_STA_TIMEOUT_MS = 12000;  // tempo de espera da rede local (só no setup)
constexpr char MDNS_NOME[] = "ekm30";            // http://ekm30.local
constexpr uint16_t WEB_PORTA = 80;
constexpr char WS_CAMINHO[] = "/ws";
constexpr size_t WEB_CORPO_MAX = 512;            // bytes aceitos em POST
constexpr size_t JSON_BUFFER = 6144;
constexpr uint32_t REINICIO_ATRASO_MS = 1000;    // atraso do reinício após salvar Wi-Fi
constexpr size_t WIFI_SSID_MAX = 32;
constexpr size_t WIFI_SENHA_MAX = 63;

// ---------------------------------------------------------------------------
// TEMPO REAL: tarefa de controle (núcleo 1) e medição do determinismo
// ---------------------------------------------------------------------------
// Disparo do ciclo de controle: 0 = timer de hardware do grupo 0, ISR no núcleo 1 (padrão);
// 1 = esp_timer (callback na tarefa do esp_timer, núcleo 0). Para comparar o jitter das duas versões:
//   pio run -e esp32dev_esptimer   (ou -DDISPARO_ESP_TIMER=1)
#ifndef DISPARO_ESP_TIMER
#define DISPARO_ESP_TIMER 0
#endif
constexpr uint32_t CONTROLE_PERIODO_US = 20000;      // us - período do ciclo de controle (50 Hz)
constexpr uint32_t TIMER_APB_HZ = 80000000UL;        // Hz - clock APB que alimenta o timer de hardware
constexpr uint32_t TIMER_DIVISOR = 80;               // APB / 80 = 1 MHz (1 tick = 1 us)
constexpr uint32_t INICIALIZACAO_ESPERA_MS = 20000;  // ms - espera do setup pela tarefa de init do núcleo 0 (Wi-Fi)
constexpr uint32_t CONTROLE_PERIODO_MS = CONTROLE_PERIODO_US / 1000;  // ms (20)
constexpr uint8_t PRIO_CONTROLE_MENOS = 2;           // prioridade = configMAX_PRIORITIES - 2
constexpr uint32_t PRAZO_EXEC_US = 20000;            // us - execução maior que isso = prazo perdido
constexpr uint32_t PRAZO_ATRASO_US = 2000;           // us - início atrasado mais que isso = prazo perdido
constexpr uint32_t ESTAT_JANELA_CICLOS = 500;        // ciclos por janela de estatística (10 s)
constexpr uint32_t ESTAT_AQUECIMENTO_CICLOS = 100;   // ciclos iniciais ignorados (2 s, partida do Wi-Fi)
constexpr uint8_t PRAZOS_SEQ_FALHA = 5;              // prazos perdidos seguidos que geram falha
constexpr int32_t HIST_ORIGEM_US = -1000;            // us - início do histograma de jitter
constexpr int32_t HIST_LARGURA_US = 50;              // us - largura de cada classe (64 classes)
constexpr uint32_t CICLOS_POR_SEGUNDO = 1000000UL / CONTROLE_PERIODO_US;
constexpr uint32_t CONTROLE_ESPERA_MAX_MS = 100;     // ms - espera máxima pela notificação do timer

// ---------------------------------------------------------------------------
// MALHA PI DE ROTAÇÃO (malha 2)
// Ts = 20 ms. Ganhos iniciais conservadores; ajustar com o ensaio de degrau (README).
// ---------------------------------------------------------------------------
constexpr float PI_TS_S = 0.02f;               // s
constexpr float KP_PADRAO = 0.005f;            // % de duty por rpm de erro
constexpr float KI_PADRAO = 0.010f;            // % de duty por (rpm.s)
constexpr float GANHO_MAX = 1.0f;              // limite de Kp e Ki aceitos
constexpr float RPM_V1_PADRAO = 1500.0f;       // rpm - OBSOLETO: só atalho de calibração VEL 1
constexpr float RPM_V2_PADRAO = 3000.0f;       // rpm - OBSOLETO: só atalho de calibração VEL 2
constexpr uint8_t FF_PONTOS_MAX = 16;          // pontos da tabela ff() (rpm -> duty)
constexpr uint8_t FF_PONTOS_MIN = 2;           // mínimo para salvar a tabela

// ---------------------------------------------------------------------------
// ROTAÇÃO POR CAPTURA DE PERÍODO (MCPWM capture, GPIO27, borda de descida)
// ---------------------------------------------------------------------------
constexpr uint32_t ROT_CLK_HZ = 80000000UL;      // Hz - relógio APB do timer de captura
constexpr uint32_t ROT_RUIDO_MIN_PCT = 30;       // % - período menor que isso do anterior = ruído
constexpr uint32_t ROT_TIMEOUT_US = 500000UL;    // us - sem borda por esse tempo: rpm = 0, inválida
constexpr uint32_t ROT_LACUNA_TICKS = (ROT_TIMEOUT_US / 1000UL) * (ROT_CLK_HZ / 1000UL);  // ticks
constexpr uint32_t ROT_BORDAS_JANELA_CICLOS = CICLOS_POR_SEGUNDO;  // bordas/s calculadas a cada 1 s

// ---------------------------------------------------------------------------
// CORRENTE (SCT-013 condicionado, GPIO35 = ADC1_CH7, I2S0 em modo ADC com DMA)
// ---------------------------------------------------------------------------
constexpr uint32_t ADC_TAXA_BRUTA_HZ = 20000;    // Hz - taxa real do I2S/ADC
constexpr uint32_t ADC_DECIMACAO = 10;           // média de 10 amostras brutas
constexpr uint32_t ADC_TAXA_HZ = ADC_TAXA_BRUTA_HZ / ADC_DECIMACAO;  // 2 kHz efetivos
constexpr uint32_t ADC_AMOSTRAS_RMS = 200;       // amostras NOMINAIS por RMS (100 ms a 2 kHz); usado até medir a taxa
constexpr float ADC_JANELA_S = 0.1f;             // s - janela de RMS: 6 ciclos de 60 Hz. N = round(taxa real x 0,1)
constexpr uint32_t ADC_AMOSTRAS_MIN = 150;       // limite inferior de N
constexpr uint32_t ADC_AMOSTRAS_MAX = 250;       // limite superior de N (tamanho do buffer)
constexpr uint32_t ADC_JANELA_TAXA_US = 1000000UL;  // us - janela de medição da taxa real do ADC (1 s)
constexpr size_t ADC_TAXA_MEDIA_JANELAS = 4;     // média móvel da taxa medida (a contagem por DMA tem granularidade de bloco)
constexpr uint32_t ADC_CICLOS_POR_RMS = 5;       // processamento a cada 5 ciclos de controle (100 ms)
constexpr uint32_t ADC_DMA_BUFFERS = 8;          // buffers do DMA
constexpr uint32_t ADC_DMA_AMOSTRAS = 1024;      // amostras por buffer (8 x 1024 = ~410 ms)
constexpr uint32_t ADC_LEITURA_BLOCO = 256;      // amostras lidas por chamada de i2s_read
constexpr uint32_t ADC_BLOCOS_MAX = 24;          // limite de blocos por processamento (limita o tempo)
constexpr uint16_t ADC_MASCARA_DADO = 0x0FFF;    // 12 bits de dado em cada amostra de 16 bits
constexpr float ADC_V_FUNDO = 3.3f;              // V - tensão a fundo de escala (AJUSTAR NA BANCADA)
constexpr float ADC_CONTAGENS_FUNDO = 4095.0f;   // contagens a fundo de escala (12 bits)
// O ganho efetivo é derivado do modelo provisório logo abaixo.
constexpr float I_MAX_PADRAO_A = 6.5f;           // A - coerente com 20-40 V e R = 7 ohm (100 % ≈ 5,7 A simulados); 750 W/127 V é do PRODUTO, não do motor
constexpr float I_MAX_ABS_A = 20.0f;             // A - maior limite aceito
constexpr float SCT_DC_NOMINAL_V = 1.65f;        // V - nível DC esperado do SCT condicionado
constexpr float SCT_DC_TOLERANCIA_V = 0.5f;      // V - desvio maior que isso liga o bit "SCT inválido" (só informa)
// SIMULAR_SCT: SÓ PARA BANCO_DE_PROVAS (GPIO35 sem sensor). true = DC fixo de 1,65 V, corrente = duty x SCT_SIM_A_POR_DUTY e
// SCT-013: o datasheet aceita modelos de saída de corrente (ex.: 0-50 mA) e de
// tensão (0-1 V). O firmware recebe o sinal já condicionado e polarizado em
// 1,65 V no GPIO35. O modelo instalado ainda precisa ser confirmado.
constexpr bool SCT_SAIDA_TENSAO = true;          // PROVISÓRIO: modelo 0-10 A / 0-1 V
constexpr float SCT_CORRENTE_NOMINAL_A = 10.0f;  // A, PROVISÓRIO
constexpr float SCT_SAIDA_NOMINAL_V = 1.0f;      // V RMS, datasheet
constexpr float SCT_GANHO_A_POR_V = SCT_CORRENTE_NOMINAL_A / SCT_SAIDA_NOMINAL_V;

// false = medição real no GPIO35; true = corrente sintética somente no banco.
#ifndef SIMULAR_SCT_BANCO
#define SIMULAR_SCT_BANCO 0
#endif
constexpr bool SIMULAR_SCT = SIMULAR_SCT_BANCO != 0;
constexpr float SCT_SIM_A_POR_DUTY = 0.057f;   // A/%: 100 % ≈ 40 V / 7 ohm ≈ 5,7 A (modelo do banco)
constexpr float CORRENTE_MA_POR_A = 1000.0f;
constexpr uint32_t CORRENTE_VALIDADE_MS = 300;   // ms - sem janela de RMS nova neste tempo, a corrente é inválida

// ---------------------------------------------------------------------------
// UART2 COM O ESP32-S3 SUPERVISOR (protocolo binário mestre-escravo)
// ---------------------------------------------------------------------------
constexpr uint8_t UART_NUM = 2;                  // UART2 (GPIO16 RX / GPIO17 TX)
constexpr uint32_t UART_BAUD = 921600;           // bps, 8N1
constexpr uint32_t UART_RX_BUFFER = 512;         // bytes do ring buffer de recepção
constexpr uint32_t UART_TX_BUFFER = 0;           // 0 = envio direto ao FIFO
constexpr uint32_t UART_FILA_EVENTOS = 16;       // eventos do driver
constexpr uint32_t UART_ESPERA_EVENTO_MS = 100;  // ms - espera na fila (alimenta o watchdog)
constexpr uint32_t UART_PERIODO_CMD_MS = 50;     // ms - período do CMD enviado pelo S3
constexpr uint32_t UART_CMD_PERDIDOS_FALHA = 3;  // CMD consecutivos perdidos = perda de comunicação
constexpr uint32_t UART_PRAZO_CMD_MS = UART_PERIODO_CMD_MS * UART_CMD_PERDIDOS_FALHA;  // 150 ms
constexpr uint32_t UART_PRAZO_TEL_US = 2000;     // us - TEL deve sair em até 2 ms após o CMD
constexpr uint8_t UART_SALTO_SEQ_MAX = 128;       // saltos de seq maiores são tratados como reinício do mestre
constexpr uint32_t PRIO_UART = 6;
constexpr uint32_t PILHA_UART = 4096;
constexpr bool MODO_REMOTO_PADRAO = false;       // false = LOCAL (web e console), true = REMOTO (S3)

// ---------------------------------------------------------------------------
// ENSAIO DE DEGRAU (identificação da planta)
// ---------------------------------------------------------------------------
constexpr uint32_t ENSAIO_AMOSTRAS = 500;        // 10 s a 50 Hz
constexpr uint32_t ENSAIO_PRE_AMOSTRAS = 50;     // 1 s antes do degrau

// ---------------------------------------------------------------------------
// NVS (Preferences)
// ---------------------------------------------------------------------------
constexpr char NVS_ESPACO[] = "ekm30";
constexpr char NVS_DUTY_V1[] = "duty_v1";
constexpr char NVS_DUTY_V2[] = "duty_v2";
constexpr char NVS_DUTY_MAX[] = "duty_max";
constexpr char NVS_RPM_MAX[] = "rpm_max";
constexpr char NVS_PPR[] = "ppr";
constexpr char NVS_V1_CAL[] = "v1_cal";
constexpr char NVS_V2_CAL[] = "v2_cal";
constexpr char NVS_KP[] = "kp";
constexpr char NVS_KI[] = "ki";
constexpr char NVS_RPM_V1[] = "rpm_v1";
constexpr char NVS_RPM_V2[] = "rpm_v2";
constexpr char NVS_I_MAX[] = "i_max";
constexpr char NVS_MODO[] = "modo_rem";
constexpr char NVS_FF_N[] = "ff_n";
constexpr char NVS_FF_TAB[] = "ff_tab";
constexpr char NVS_WIFI_SSID[] = "wifi_ssid";
constexpr char NVS_WIFI_SENHA[] = "wifi_pass";

}  // namespace cfg
