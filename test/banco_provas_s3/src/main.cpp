/**
 * main.cpp - Banco de provas: ESP32-S3 no lugar da placa da batedeira (EKM30).
 *
 * O S3 fica no lado "vivo" (vermelho) da Folha D da placa de interface e enxerga só o que a placa
 * Electrolux real enxergaria. Não toca em rede elétrica.
 *  - lê o cursor W (GPIO4): posição do "botão" = W / C3+ (ratiométrico, como um potenciômetro);
 *  - simula a energização pelo relé K1 (GPIO7 = GPIO13 (D13) do DevKit), o boot da placa e a regra
 *    "o botão precisa estar no zero ao energizar". Polaridade: o módulo de 4 relés do DevKit
 *    tem entrada IN ativa em nível BAIXO, então GPIO13 (D13) em BAIXO = K1 fechado = placa
 *    energizada (o GPIO7 usa pull-up: ALTO ou fio ausente = K1 aberto = desenergizada);
 *  - simula a planta (primeira ordem) e gera o OP do sensor do CON1 (GPIO6, push-pull, ALTO = pulso),
 *    que chega ao GPIO27 do DevKit pelo Q3 e pelo U3 (sinal invertido: OP alto -> GPIO27 baixo);
 *  - ENTRADA da posição do botão (PWM_INPUT:DIRETO, padrão, ou PWM_INPUT:CURSOR):
 *      PWM_DIRETO mede o duty do GPIO25 do DevKit no GPIO5 e usa posição = duty / 100;
 *      CURSOR usa o ADC do GPIO4. Os dois canais são medidos sempre; só um define a planta;
 *  - opcional: é mestre da UART com o DevKit (UART:ON) para testar o modo REMOTO.
 *
 * Comandos pela serial USB (115200), um por linha:
 *   STATUS | STATS | CSV | RPM:x | PPR:x | K:x | TAU:x
 *   PWM_INPUT:CURSOR | PWM_INPUT:DIRETO | CARGA:x | SINAL:QUADRADO|HALL2
 *   DAQ:ON | DAQ:OFF (DAQ a 20 Hz, valores equivalentes SIMULADOS)
 *   UART:ON | UART:OFF | REL:AUTO | REL:IGNORA | ZERO:ON | ZERO:OFF
 *   FALHA:nome | FALHA:LIMPA
 *   TESTE:CURSOR[:duty] | TESTE:CON1 | TESTE:UART | TESTE:TUDO
 * Nomes de FALHA: OP_TRAVA_BAIXO, OP_ABERTO, CMD_CRC_ERRADO, CMD_SEM_ENVIO, SEQ_REPETIDA.
 */
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"

namespace {

// ---------------------------------------------------------------------------
// Estado compartilhado. Escrito por ISR/esp_timer, lido no loop.
// ---------------------------------------------------------------------------
// PWM direto (GPIO5): a ISR guarda só inteiros (sem float: FPU em ISR não é permitida no ESP32).
portMUX_TYPE g_mux_pwm = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t g_subida_us = 0;        // instante da última borda de subida (esp_timer, 32 bits)
volatile uint32_t g_ultima_borda_us = 0;  // instante da última borda (qualquer)
volatile uint32_t g_periodo_us = 0;       // período entre duas subidas
volatile uint32_t g_alto_us = 0;          // tempo em alto do último ciclo
volatile uint32_t g_bordas_pwm = 0;       // total de bordas vistas
volatile bool g_subida_vista = false;

// Resultado da medição (atualizado a cada 1 ms pela tarefa da planta)
volatile bool g_pwm_valido = false;       // há PWM chaveando (ou nível alto fixo = 100 %)
volatile float g_duty_direto_pct = 0.0f;  // duty medido, filtrado
volatile float g_pwm_freq_hz = 0.0f;      // frequência do PWM medido
volatile bool g_pwm_nivel_fixo = false;   // sem bordas: o pino está parado em alto ou baixo

// Entrada que define a posição simulada do botão
volatile bool g_entrada_direto = cfg::ENTRADA_PWM_DIRETO_PADRAO;
volatile bool g_entrada_valida = false;   // a entrada ativa tem sinal utilizável neste instante

// Cursor e placa
volatile float g_cursor_v = 0.0f;   // tensão no W
volatile float g_posicao = 0.0f;    // posição EFETIVA do botão (0..1), da entrada ativa (CURSOR ou PWM_DIRETO)
volatile float g_posicao_cursor = 0.0f;  // posição vista pelo cursor (GPIO4): W / C3+, sempre medida
volatile float g_op_hz = 0.0f;      // Hz - frequência gerada no OP (rpm x PPR / 60)
volatile uint8_t g_faixa = 0;       // faixa do seletor simulada (0..12)
volatile float g_carga_pct = 0.0f;  // % - perturbação aplicada à planta
volatile float g_i_motor_sim_a = 0.0f; // A - corrente exclusivamente simulada
volatile bool g_energizada = false;
volatile bool g_em_boot = false;
volatile bool g_travada_zero = false;
volatile uint32_t g_energizacoes = 0;
volatile uint32_t g_partidas_travadas = 0;
bool g_exige_zero = cfg::EXIGE_ZERO_PADRAO;
bool g_rele_ignora = cfg::RELE_IGNORA_PADRAO;
bool g_sinal_hall2 = false;         // false=quadrado, true=dois níveis com PWM+RC

// Planta e sensor
volatile float g_rpm = 0.0f;        // rpm simulado
volatile float g_ref_rpm = 0.0f;    // rpm de regime pedido pela posição do botão
volatile float g_fase_ciclo = 0.0f; // fase do sensor (0..1)
volatile uint8_t g_pulso_ticks = 0; // ticks restantes com OP alto
volatile uint32_t g_pulsos = 0;     // pulsos gerados (para o TESTE:CON1)
volatile uint32_t g_bordas_s = 0;   // bordas geradas na última janela de 1 s
volatile bool g_falha_trava_baixo = false;  // FALHA:OP_TRAVA_BAIXO (OP preso em alto -> GPIO27 preso em baixo)
volatile bool g_falha_aberto = false;       // FALHA:OP_ABERTO (sensor solto: OP em baixo, sem pulsos)

float g_k_rpm_por_pct = cfg::K_RPM_POR_PCT_PADRAO;
float g_tau_s = cfg::TAU_S_PADRAO;
uint8_t g_ppr = cfg::PPR_PADRAO;
float g_rpm_alvo = 0.0f;            // setpoint enviado no CMD (modo UART)

esp_timer_handle_t g_timer_planta = nullptr;

// ---------------------------------------------------------------------------
// PWM direto: interrupção nas duas bordas (só diagnóstico)
// ---------------------------------------------------------------------------
void IRAM_ATTR isr_pwm() {
    const uint32_t agora = (uint32_t)esp_timer_get_time();
    const int nivel = gpio_get_level((gpio_num_t)cfg::PIN_PWM_IN);
    portENTER_CRITICAL_ISR(&g_mux_pwm);
    g_ultima_borda_us = agora;
    g_bordas_pwm = g_bordas_pwm + 1;
    if (nivel) {
        if (g_subida_vista) g_periodo_us = agora - g_subida_us;
        g_subida_us = agora;
        g_subida_vista = true;
    } else if (g_subida_vista) {
        g_alto_us = agora - g_subida_us;
    }
    portEXIT_CRITICAL_ISR(&g_mux_pwm);
}

/** Calcula duty, frequência e validade do PWM do GPIO5. Chamada a cada 1 ms (fora da ISR). */
void atualiza_pwm_direto() {
    uint32_t ultima, periodo, alto;
    portENTER_CRITICAL(&g_mux_pwm);
    ultima = g_ultima_borda_us;
    periodo = g_periodo_us;
    alto = g_alto_us;
    portEXIT_CRITICAL(&g_mux_pwm);

    const uint32_t idade_us = (uint32_t)esp_timer_get_time() - ultima;
    if (idade_us <= cfg::PWM_TIMEOUT_US && periodo >= cfg::PWM_PERIODO_MIN_US && periodo <= cfg::PWM_PERIODO_MAX_US) {
        float d = 100.0f * (float)alto / (float)periodo;
        if (d > 100.0f) d = 100.0f;
        g_duty_direto_pct = g_duty_direto_pct + cfg::PWM_FILTRO_ALFA * (d - g_duty_direto_pct);
        g_pwm_freq_hz = 1e6f / (float)periodo;
        g_pwm_nivel_fixo = false;
        g_pwm_valido = true;
        return;
    }
    // Sem bordas: nível fixo. Alto = 100 % (válido); baixo = 0 % ou fio solto (inválido)
    g_pwm_freq_hz = 0.0f;
    g_pwm_nivel_fixo = true;
    if (gpio_get_level((gpio_num_t)cfg::PIN_PWM_IN)) {
        g_duty_direto_pct = 100.0f;
        g_pwm_valido = true;
    } else {
        g_duty_direto_pct = 0.0f;
        g_pwm_valido = false;
    }
}

bool pwm_direto_presente() { return g_pwm_valido; }

// ---------------------------------------------------------------------------
// Placa simulada, planta e gerador do CON1 (1 ms)
// ---------------------------------------------------------------------------
volatile bool g_op_nivel = false;  // nível atual do GPIO6 (para o DAQ)

void planta_tick(void*) {
    static bool energizada_ant = false;
    static uint32_t boot_ms = 0;
    static uint32_t zero_ms = 0;
    static uint32_t sub = 0;  // ticks desde o último milissegundo
    static uint32_t janela_ms = 0;
    static uint32_t pulsos_inicio_janela = 0;
    static float f_hz = 0.0f; // Hz - frequência do OP, recalculada a cada 1 ms

    const float dt_s = (float)cfg::PLANTA_TICK_US / 1e6f;

    // Lógica de 1 ms (placa, entrada, referência). Os ticks de 250 us só integram a planta e geram o OP.
    if (++sub >= cfg::TICKS_POR_MS) {
        sub = 0;
        if (++janela_ms >= 1000) {
            g_bordas_s = g_pulsos - pulsos_inicio_janela;
            pulsos_inicio_janela = g_pulsos;
            janela_ms = 0;
        }

        // 0) Medição do PWM direto (GPIO5), independente do cursor (GPIO4)
        atualiza_pwm_direto();

        // 0b) Posição do botão: PWM_DIRETO usa o duty medido; CURSOR usa o ADC do GPIO4 (atualiza_cursor)
        if (g_entrada_direto) {
            g_entrada_valida = g_pwm_valido;
            g_posicao = g_pwm_valido ? g_duty_direto_pct / 100.0f : 0.0f;
        } else {
            g_entrada_valida = true;  // o cursor sempre tem uma leitura (0 V = botão no zero)
            g_posicao = g_posicao_cursor;
        }

        // 1) Energização pelo relé K1: o módulo de relés do DevKit é ativo em nível BAIXO
        //    (RELE_ATIVO_ALTO = false no include/config.h do nó). GPIO13 (D13) em BAIXO = K1 fechado
        //    = placa energizada; ALTO ou fio ausente (pull-up) = K1 aberto = desenergizada.
        const bool energizada = g_rele_ignora || (gpio_get_level((gpio_num_t)cfg::PIN_RELE_IN) == 0);
        if (energizada && !energizada_ant) {  // acabou de energizar: boot do microcontrolador da placa
            boot_ms = cfg::BOOT_PLACA_MS;
            g_em_boot = true;
            g_travada_zero = false;
            g_energizacoes = g_energizacoes + 1;
        }
        if (!energizada) {
            g_em_boot = false;
            g_travada_zero = false;
        }
        energizada_ant = energizada;
        g_energizada = energizada;

        // 2) Boot e regra do zero (avaliada no fim do boot)
        const bool no_zero = g_posicao <= cfg::POSICAO_ZERO_MAX;
        if (g_em_boot) {
            if (boot_ms > 0) boot_ms--;
            if (boot_ms == 0) {
                g_em_boot = false;
                if (g_exige_zero && !no_zero) {
                    g_travada_zero = true;  // energizou com o botão fora do zero: fica parada
                    g_partidas_travadas = g_partidas_travadas + 1;
                    zero_ms = 0;
                }
            }
        } else if (g_travada_zero) {
            zero_ms = no_zero ? zero_ms + 1 : 0;
            if (zero_ms >= cfg::ZERO_CONFIRMA_MS) g_travada_zero = false;  // voltou ao zero: libera
        }

        // 3) Referência de rotação: a posição escolhe uma das faixas do seletor.
        // Abaixo da zona morta não há velocidade; acima dela, ceil(posição*12) escolhe 1..12.
        uint8_t faixa = 0;
        if (g_posicao > cfg::POSICAO_MORTA_MAX) {
            faixa = static_cast<uint8_t>(ceilf(g_posicao * 12.0f));
            if (faixa > 12) faixa = 12;
        }
        g_faixa = faixa;
        float ref = 0.0f;
        if (energizada && !g_em_boot && !g_travada_zero) {
            ref = cfg::RPM_MAX_SIMULADO * static_cast<float>(faixa) / 12.0f;
            ref *= 1.0f - cfg::QUEDA_RPM_CARGA_MAX * (g_carga_pct / cfg::CARGA_MAX_PCT);
            if (ref > cfg::RPM_MAX_SIMULADO) ref = cfg::RPM_MAX_SIMULADO;
        }
        g_ref_rpm = ref;
    }

    // 4) Planta de primeira ordem (sem energia o motor só desacelera)
    const float ref_atual = g_ref_rpm;
    g_rpm = g_rpm + (ref_atual - g_rpm) * (dt_s / g_tau_s);
    if (g_rpm < 0.5f && ref_atual == 0.0f) g_rpm = 0.0f;

    // 5) Sensor do motor: f = rpm * PPR / 60 (Hz). Sem energia, o sensor não é alimentado
    f_hz = g_energizada ? g_rpm * (float)g_ppr / 60.0f : 0.0f;
    g_op_hz = f_hz;
    if (g_energizada && g_rpm > 0.0f) {
        const float v_motor = cfg::V_MOTOR_SIM_MIN_V +
                              (cfg::V_MOTOR_SIM_MAX_V - cfg::V_MOTOR_SIM_MIN_V) *
                                  (g_rpm / cfg::RPM_MAX_SIMULADO);
        g_i_motor_sim_a = (v_motor / cfg::R_MOTOR_SIM_OHM) *
                          (1.0f + cfg::FATOR_CORRENTE_CARGA_MAX * (g_carga_pct / cfg::CARGA_MAX_PCT));
    } else {
        g_i_motor_sim_a = 0.0f;
    }
    g_fase_ciclo = g_fase_ciclo + f_hz * dt_s;
    if (g_fase_ciclo >= 1.0f) {
        g_fase_ciclo = g_fase_ciclo - 1.0f;
        g_pulso_ticks = cfg::PULSO_ALTO_TICKS;
        g_pulsos = g_pulsos + 1;
    }

    // OP: ALTO = pulso de 1 ms. Ligação direta GPIO6 -> GPIO27 do DevKit (3,3 V): o DevKit mede na borda de descida
    bool op_alto = (g_pulso_ticks > 0) || g_falha_trava_baixo;
    if (g_pulso_ticks > 0) g_pulso_ticks = g_pulso_ticks - 1;
    if (g_falha_aberto) op_alto = false;
    g_op_nivel = op_alto;
    if (g_sinal_hall2) {
        // HALL2 exige RC externo no GPIO6: repouso ≈30 % e pulso = 100 %.
        // Sem o RC, a portadora também aparecerá como bordas no GPIO27.
        ledcWrite(cfg::HALL2_PWM_CHANNEL, op_alto ? 255 : cfg::HALL2_DUTY_BAIXO);
    } else {
        gpio_set_level((gpio_num_t)cfg::PIN_CON1_OP, op_alto ? 1 : 0);
    }
}

// ---------------------------------------------------------------------------
// Cursor W (lido no loop a cada CURSOR_PERIODO_MS)
// ---------------------------------------------------------------------------
float le_cursor_v() {
    uint32_t soma = 0;
    for (uint8_t i = 0; i < cfg::CURSOR_AMOSTRAS; i++) soma += analogReadMilliVolts(cfg::PIN_CURSOR_ADC);
    const float mv = (float)soma / cfg::CURSOR_AMOSTRAS;
    return (mv / 1000.0f) * cfg::CURSOR_DIVISOR;
}

void atualiza_cursor() {
    const float v = le_cursor_v();
    float p = v / cfg::C3_MAIS_V;
    if (p < 0.0f) p = 0.0f;
    if (p > 1.0f) p = 1.0f;
    g_cursor_v = v;
    g_posicao_cursor = p;  // a posição efetiva é escolhida na planta, conforme PWM_INPUT
}

// ---------------------------------------------------------------------------
// CRC-16/CCITT-FALSE e quadros (UART opcional)
// ---------------------------------------------------------------------------
uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void grava16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
void grava32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t le32(const uint8_t* p) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) v |= (uint32_t)p[i] << (8 * i);
    return v;
}

bool g_uart_ativa = cfg::UART_ATIVA_PADRAO;
bool g_daq_ativa = false;
uint8_t g_seq = 0;
uint8_t g_seq_anterior_enviada = 0;
uint32_t g_cmd_enviados = 0;
uint32_t g_tel_ok = 0;
uint32_t g_tel_crc_erro = 0;
uint32_t g_tel_perdidos = 0;
uint32_t g_tel_seq_erro = 0;
uint32_t g_rtt_max_us = 0;
uint32_t g_rtt_soma_us = 0;
uint32_t g_rtt_n = 0;
bool g_cmd_pendente = false;
int64_t g_envio_us = 0;
uint8_t g_seq_ultimo_tel = 0;
bool g_primeiro_tel = true;

uint16_t t_rpm = 0, t_duty_x10 = 0, t_i_rms_ma = 0, t_jitter = 0, t_wcet = 0, t_perdidos_dev = 0;
uint8_t t_estado = 0, t_falhas = 0;
uint32_t t_bomba_ms = 0;

bool g_inj_crc_errado = false;
bool g_inj_sem_envio = false;
bool g_inj_seq_repetida = false;

uint8_t g_rx[cfg::TAM_TEL];
size_t g_rx_idx = 0;
int64_t g_rx_ultimo_us = 0;

void envia_cmd() {
    uint8_t q[cfg::TAM_CMD];
    uint8_t seq = g_seq;
    if (g_inj_seq_repetida) seq = g_seq_anterior_enviada;
    q[0] = 0xA5; q[1] = 0x5A; q[2] = 0x01; q[3] = seq;
    grava32(q + 4, (uint32_t)millis());
    grava16(q + 8, (uint16_t)g_rpm_alvo);
    grava16(q + 10, 0);                        // dose_ms (não usado neste teste)
    q[12] = (g_rpm_alvo > 0.0f) ? 0x01 : 0;   // bit0: relé pedido enquanto há rpm alvo
    q[13] = 0;
    uint16_t crc = crc16(q, cfg::TAM_CMD - 2);
    if (g_inj_crc_errado) crc ^= 0x0001;
    grava16(q + 14, crc);
    if (!g_inj_sem_envio) Serial1.write(q, cfg::TAM_CMD);
    g_seq_anterior_enviada = g_seq;
    g_seq++;
    g_envio_us = esp_timer_get_time();
    g_cmd_pendente = true;
    g_cmd_enviados++;
}

void processa_tel() {
    const uint16_t crc_rec = le16(g_rx + cfg::TAM_TEL - 2);
    if (crc16(g_rx, cfg::TAM_TEL - 2) != crc_rec) {
        g_tel_crc_erro++;
        return;
    }
    const uint8_t seq_eco = g_rx[3];
    if (!g_primeiro_tel && seq_eco != (uint8_t)(g_seq_ultimo_tel + 1)) g_tel_seq_erro++;
    g_primeiro_tel = false;
    g_seq_ultimo_tel = seq_eco;

    t_rpm = le16(g_rx + 8);
    t_duty_x10 = le16(g_rx + 10);
    t_i_rms_ma = le16(g_rx + 12);
    t_estado = g_rx[14];
    t_falhas = g_rx[15];
    t_jitter = le16(g_rx + 16);
    t_wcet = le16(g_rx + 18);
    t_perdidos_dev = le16(g_rx + 20);
    t_bomba_ms = le32(g_rx + 22);
    g_tel_ok++;

    if (g_cmd_pendente) {
        const uint32_t rtt = (uint32_t)(esp_timer_get_time() - g_envio_us);
        if (rtt > g_rtt_max_us) g_rtt_max_us = rtt;
        g_rtt_soma_us += rtt;
        g_rtt_n++;
        g_cmd_pendente = false;
    }
}

void le_uart() {
    while (Serial1.available()) {
        const int64_t agora = esp_timer_get_time();
        if (g_rx_idx > 0 && (agora - g_rx_ultimo_us) > 1000) g_rx_idx = 0;  // quadro parcial velho
        g_rx_ultimo_us = agora;
        const uint8_t b = (uint8_t)Serial1.read();
        if (g_rx_idx == 0) {
            if (b == 0xA5) g_rx[g_rx_idx++] = b;
            continue;
        }
        if (g_rx_idx == 1) {
            if (b == 0x5A) g_rx[g_rx_idx++] = b;
            else g_rx_idx = (b == 0xA5) ? 1 : 0;
            continue;
        }
        g_rx[g_rx_idx++] = b;
        if (g_rx_idx == 3 && b != 0x81) {
            g_rx_idx = 0;
            continue;
        }
        if (g_rx_idx == cfg::TAM_TEL) {
            g_rx_idx = 0;
            processa_tel();
        }
    }
}

void verifica_prazo() {
    if (g_cmd_pendente && (esp_timer_get_time() - g_envio_us) > (int64_t)cfg::PRAZO_TEL_MS * 1000) {
        g_tel_perdidos++;
        g_cmd_pendente = false;
    }
}

// ---------------------------------------------------------------------------
// Falhas por nome
// ---------------------------------------------------------------------------
void aplica_falha(const String& nome) {
    if (nome == "OP_TRAVA_BAIXO") g_falha_trava_baixo = true;
    else if (nome == "OP_ABERTO") g_falha_aberto = true;
    else if (nome == "CMD_CRC_ERRADO") g_inj_crc_errado = true;
    else if (nome == "CMD_SEM_ENVIO") g_inj_sem_envio = true;
    else if (nome == "SEQ_REPETIDA") g_inj_seq_repetida = true;
    else if (nome == "LIMPA") {
        g_falha_trava_baixo = g_falha_aberto = false;
        g_inj_crc_errado = g_inj_sem_envio = g_inj_seq_repetida = false;
    } else {
        Serial.println("ERRO: falha desconhecida");
        return;
    }
    Serial.print("FALHA ativa: ");
    Serial.println(nome);
}

// ---------------------------------------------------------------------------
// Testes (PASS/FALHA)
// ---------------------------------------------------------------------------
void teste_cursor(float duty_pct) {
    // Sem duty informado, usa o PWM direto (GPIO5), se estiver ligado
    if (duty_pct < 0.0f) {
        if (!pwm_direto_presente()) {
            Serial.println("TESTE cursor: informe o duty do DevKit, ex.: TESTE:CURSOR:25 (GPIO5 sem PWM)");
            return;
        }
        duty_pct = g_duty_direto_pct;
    }
    const float v = g_cursor_v;
    const float v_esperado = cfg::CURSOR_V_MAX * duty_pct / 100.0f;
    const bool ok = fabsf(v - v_esperado) <= cfg::TOL_CURSOR_V;
    Serial.printf("TESTE cursor: duty=%.1f %% W=%.3f V esperado=%.3f V -> %s\n", duty_pct, v, v_esperado,
                  ok ? "PASS" : "FALHA");
}

void teste_con1() {
    // Conta os pulsos gerados em 1 s e compara com rpm x PPR / 60
    const uint32_t p0 = g_pulsos;
    const float rpm0 = g_rpm;
    delay(1000);  // só no teste manual
    const float f_med = (float)(g_pulsos - p0);
    const float f_esp = g_energizada ? 0.5f * (rpm0 + g_rpm) * (float)g_ppr / 60.0f : 0.0f;
    const float erro = (f_esp > 1.0f) ? 100.0f * fabsf(f_med - f_esp) / f_esp : 0.0f;
    const bool ok = (f_esp > 1.0f) ? (erro <= cfg::TOL_CON1_PCT || fabsf(f_med - f_esp) <= 1.0f) : (f_med <= 1.0f);
    Serial.printf("TESTE con1: entrada=%s f_gerada=%.1f Hz f_esp=%.1f Hz erro=%.2f %% -> %s (confira rpm no DevKit)\n",
                  g_entrada_direto ? "PWM_DIRETO" : "CURSOR", f_med, f_esp, erro, ok ? "PASS" : "FALHA");
    if (f_esp <= 1.0f) Serial.println("TESTE con1: sem OP esperado (placa desenergizada ou posicao 0): o PASS acima e so de repouso");
}

void teste_uart() {
    if (!g_uart_ativa) {
        Serial.println("TESTE uart: UART desligada (use UART:ON e ligue GPIO17->GPIO16 e GPIO18<-GPIO17)");
        return;
    }
    const uint32_t rtt_media = g_rtt_n ? g_rtt_soma_us / g_rtt_n : 0;
    const bool ok = g_tel_ok > 0 && g_rtt_max_us <= cfg::RTT_P99_LIMITE_US && g_tel_perdidos == 0 && g_tel_crc_erro == 0;
    Serial.printf("TESTE uart: TEL=%lu RTT media=%lu us max=%lu us perdidos=%lu crc=%lu seq=%lu -> %s\n",
                  (unsigned long)g_tel_ok, (unsigned long)rtt_media, (unsigned long)g_rtt_max_us,
                  (unsigned long)g_tel_perdidos, (unsigned long)g_tel_crc_erro, (unsigned long)g_tel_seq_erro,
                  ok ? "PASS" : "FALHA");
}

const char* texto_placa() {
    if (!g_energizada) return "DESENERGIZADA";
    if (g_em_boot) return "BOOT";
    if (g_travada_zero) return "TRAVADA(botao fora do zero ao energizar)";
    return "OPERANDO";
}

const char* texto_entrada() { return g_entrada_direto ? "PWM_DIRETO" : "CURSOR"; }

// Valores EQUIVALENTES: SIMULADOS, didáticos. Não existe tensão de 127 V nem tensão real no motor neste banco.
float v_rede_equivalente() { return g_energizada ? cfg::SIM_REDE_EQ_V : 0.0f; }
float v_motor_equivalente() {
    if (!g_energizada || g_em_boot || g_travada_zero || g_rpm <= 0.0f) return 0.0f;
    return cfg::V_MOTOR_SIM_MIN_V +
           (cfg::V_MOTOR_SIM_MAX_V - cfg::V_MOTOR_SIM_MIN_V) *
               (g_rpm / cfg::RPM_MAX_SIMULADO);
}

const char* texto_falha_simulada() {
    if (g_falha_aberto) return "OP_ABERTO";
    if (g_falha_trava_baixo) return "OP_TRAVA_BAIXO";
    if (g_inj_crc_errado) return "CMD_CRC_ERRADO";
    if (g_inj_sem_envio) return "CMD_SEM_ENVIO";
    if (g_inj_seq_repetida) return "SEQ_REPETIDA";
    return "NENHUMA";
}

void imprime_status() {
    Serial.printf("BANCO_DE_PROVAS ENTRADA=%s (%s) | posicao=%.1f %% | cursor GPIO4 (REAL, medido)=%.3f V posicao_cursor=%.1f %%\n",
                  texto_entrada(), g_entrada_valida ? "valida" : "SEM SINAL", g_posicao * 100.0f, g_cursor_v,
                  g_posicao_cursor * 100.0f);
    Serial.printf("IDENTIDADE=%s | PLACA %s | faixa=%u | ref=%.0f rpm rpm_simulada=%.1f | OP=%.2f Hz | bordas/s=%lu | PPR=%u K=%.2f TAU=%.2f s\n",
                  cfg::IDENTIDADE, texto_placa(), (unsigned)g_faixa, g_ref_rpm, g_rpm, g_op_hz,
                  (unsigned long)g_bordas_s, g_ppr, g_k_rpm_por_pct, g_tau_s);
    Serial.printf("      carga=%.1f %% i_motor_sim=%.3f A [SIMULADO] sinal=%s\n", g_carga_pct,
                  g_i_motor_sim_a, g_sinal_hall2 ? "HALL2" : "QUADRADO");
    char pwm_txt[48];
    if (!g_pwm_valido) snprintf(pwm_txt, sizeof(pwm_txt), "sem sinal");
    else if (g_pwm_nivel_fixo) snprintf(pwm_txt, sizeof(pwm_txt), "%.2f %% (nivel fixo alto)", g_duty_direto_pct);
    else snprintf(pwm_txt, sizeof(pwm_txt), "%.2f %% a %.0f Hz", g_duty_direto_pct, g_pwm_freq_hz);
    Serial.printf("      GPIO7(rele)=%s exige_zero=%s energizacoes=%lu travadas=%lu pwm_direto(GPIO5)=%s bordas=%lu\n",
                  g_rele_ignora ? "IGNORADO" : (gpio_get_level((gpio_num_t)cfg::PIN_RELE_IN) ? "ABERTO" : "FECHADO"),
                  g_exige_zero ? "SIM" : "NAO", (unsigned long)g_energizacoes, (unsigned long)g_partidas_travadas,
                  pwm_txt, (unsigned long)g_bordas_pwm);
    Serial.printf("      SIMULADO: vcc_equivalente=%.0f V (3,3 V do banco = 127 V didatico) motor_equivalente=%.1f V. Nao ha tensao real de 127 V.\n",
                  v_rede_equivalente(), v_motor_equivalente());
    Serial.printf("      falha_simulada=%s DAQ=%s\n", texto_falha_simulada(), g_daq_ativa ? "ON" : "OFF");
    if (g_uart_ativa) {
        Serial.printf("TEL rpm=%u duty=%u.%u %% I=%u mA estado=%u falhas=0x%02X jitter=%u WCET=%u us\n", t_rpm,
                      t_duty_x10 / 10, t_duty_x10 % 10, t_i_rms_ma, t_estado, t_falhas, t_jitter, t_wcet);
    }
}

void imprime_stats() {
    Serial.printf("UART %s: CMD=%lu TEL_ok=%lu crc=%lu perdidos=%lu seq=%lu RTTmax=%lu us\n",
                  g_uart_ativa ? "ON" : "OFF", (unsigned long)g_cmd_enviados, (unsigned long)g_tel_ok,
                  (unsigned long)g_tel_crc_erro, (unsigned long)g_tel_perdidos, (unsigned long)g_tel_seq_erro,
                  (unsigned long)g_rtt_max_us);
    Serial.printf("CON1: pulsos gerados=%lu bordas/s=%lu\n", (unsigned long)g_pulsos, (unsigned long)g_bordas_s);
}

void imprime_daq_campos() {
    // Cabeçalho dos campos. Os marcados [SIMULADO] são escalas didáticas, nunca tensões presentes.
    Serial.println("DAQ_CAMPOS,timestamp_ms,pwm_duty_pct[REAL;nan=sem sinal],cursor_real_v[REAL],entrada_ativa,"
                   "faixa,rpm_simulada[SIMULADO],op_level[REAL],op_hz[SIMULADO],bordas_s[SIMULADO],"
                   "carga_pct[SIMULADO],i_motor_sim_a[SIMULADO],sinal,vcc_real_v[NOMINAL],"
                   "vcc_equivalente_v[SIMULADO],tensao_motor_equivalente_v[SIMULADO],ppr,energizada,falha_simulada");
}

void imprime_daq() {
    const bool pwm_ok = pwm_direto_presente();
    const float pwm = pwm_ok ? g_duty_direto_pct : NAN;
    // vcc_real_v: 3V3 nominal do banco (não há canal de medição do rail)
    Serial.printf("DAQ,%lu,%.3f,%.3f,%s,%u,%.1f,%d,%.2f,%lu,%.1f,%.3f,%s,%.2f,%.1f,%.1f,%u,%d,%s\n",
                  (unsigned long)millis(), pwm, g_cursor_v, texto_entrada(), (unsigned)g_faixa, g_rpm,
                  g_op_nivel ? 1 : 0, g_op_hz, (unsigned long)g_bordas_s, g_carga_pct, g_i_motor_sim_a,
                  g_sinal_hall2 ? "HALL2" : "QUADRADO", cfg::C3_MAIS_V, v_rede_equivalente(),
                  v_motor_equivalente(), (unsigned)g_ppr, g_energizada ? 1 : 0, texto_falha_simulada());
}

void trata_linha(String l) {
    l.trim();
    l.toUpperCase();
    if (l.isEmpty()) return;
    if (l == "STATUS") imprime_status();
    else if (l == "STATS") imprime_stats();
    else if (l == "PWM_INPUT:CURSOR") { g_entrada_direto = false; Serial.println("ENTRADA=CURSOR (posicao pelo GPIO4)"); }
    else if (l == "PWM_INPUT:DIRETO") { g_entrada_direto = true; Serial.println("ENTRADA=PWM_DIRETO (posicao = duty do GPIO5 / 100)"); }
    else if (l == "DAQ:ON") { g_daq_ativa = true; imprime_daq_campos(); Serial.println("DAQ ligada: 20 Hz"); }
    else if (l == "DAQ:OFF") { g_daq_ativa = false; Serial.println("DAQ desligada"); }
    else if (l == "DAQ") imprime_daq();
    else if (l == "CSV") Serial.printf("%lu,%s,%.3f,%.2f,%.1f,%.1f\n", (unsigned long)millis(), texto_placa(), g_cursor_v,
                                       g_posicao * 100.0f, g_ref_rpm, g_rpm);
    else if (l.startsWith("RPM:")) g_rpm_alvo = l.substring(4).toFloat();
    else if (l.startsWith("CARGA:")) {
        float carga = l.substring(6).toFloat();
        if (carga < 0.0f) carga = 0.0f;
        if (carga > cfg::CARGA_MAX_PCT) carga = cfg::CARGA_MAX_PCT;
        g_carga_pct = carga;
    } else if (l == "SINAL:QUADRADO") {
        g_sinal_hall2 = false;
        ledcDetachPin(cfg::PIN_CON1_OP);
        gpio_set_level((gpio_num_t)cfg::PIN_CON1_OP, LOW);
        Serial.println("SINAL=QUADRADO");
    } else if (l == "SINAL:HALL2") {
        g_sinal_hall2 = true;
        ledcSetup(cfg::HALL2_PWM_CHANNEL, cfg::HALL2_PWM_FREQ_HZ, cfg::HALL2_PWM_BITS);
        ledcAttachPin(cfg::PIN_CON1_OP, cfg::HALL2_PWM_CHANNEL);
        Serial.println("SINAL=HALL2 (exige RC/divisor no GPIO6)");
    }
    else if (l.startsWith("PPR:")) {
        const int v = l.substring(4).toInt();
        if (v >= 1 && v <= cfg::PPR_MAX) g_ppr = (uint8_t)v;
    } else if (l.startsWith("K:")) g_k_rpm_por_pct = l.substring(2).toFloat();
    else if (l.startsWith("TAU:")) {
        const float t = l.substring(4).toFloat();
        if (t > 0.01f) g_tau_s = t;
    } else if (l == "UART:ON") { g_uart_ativa = true; Serial.println("UART ligada"); }
    else if (l == "UART:OFF") { g_uart_ativa = false; Serial.println("UART desligada"); }
    else if (l == "REL:AUTO") { g_rele_ignora = false; Serial.println("Energizacao pelo GPIO7 (rele do DevKit)"); }
    else if (l == "REL:IGNORA") { g_rele_ignora = true; Serial.println("Placa sempre energizada (GPIO7 ignorado)"); }
    else if (l == "ZERO:ON") { g_exige_zero = true; Serial.println("Exige botao no zero ao energizar"); }
    else if (l == "ZERO:OFF") { g_exige_zero = false; Serial.println("Nao exige botao no zero"); }
    else if (l.startsWith("FALHA:")) aplica_falha(l.substring(6));
    else if (l == "TESTE:CURSOR") teste_cursor(-1.0f);
    else if (l.startsWith("TESTE:CURSOR:")) teste_cursor(l.substring(13).toFloat());
    else if (l == "TESTE:CON1") teste_con1();
    else if (l == "TESTE:UART") teste_uart();
    else if (l == "TESTE:TUDO") { teste_cursor(-1.0f); teste_con1(); teste_uart(); }
    else Serial.println("ERRO: comando desconhecido");
}

}  // namespace

void setup() {
    Serial.begin(cfg::SERIAL_BAUD);

    // OP começa em baixo: sensor sem pulso, LED do U3 apagado, GPIO27 do DevKit em alto
    digitalWrite(cfg::PIN_CON1_OP, LOW);
    pinMode(cfg::PIN_CON1_OP, OUTPUT);
    digitalWrite(cfg::PIN_CON1_OP, LOW);

    // Comando do relé K1 (GPIO13 (D13) do DevKit, ligado ao GPIO7): o módulo de 4 relés tem entrada IN
    // ativa em nível BAIXO (datasheet .docs/Four-Channel-Relay-Module-Datasheet.pdf). GPIO13 (D13) em
    // BAIXO = K1 fechado = placa energizada; ALTO (ou fio ausente, com pull-up) = K1 aberto.
    pinMode(cfg::PIN_RELE_IN, INPUT_PULLUP);  // sem fio = nível ALTO = placa desenergizada (seguro)
    pinMode(cfg::PIN_PWM_IN, INPUT_PULLDOWN);   // sem fio = sem PWM (não flutua)
    attachInterrupt(digitalPinToInterrupt(cfg::PIN_PWM_IN), isr_pwm, CHANGE);

    analogReadResolution(12);
    analogSetPinAttenuation(cfg::PIN_CURSOR_ADC, ADC_11db);
    atualiza_cursor();

    Serial1.begin(cfg::UART_BAUD, SERIAL_8N1, cfg::PIN_UART_RX, cfg::PIN_UART_TX);

    esp_timer_create_args_t args = {};
    args.callback = planta_tick;
    args.name = "planta";
    esp_timer_create(&args, &g_timer_planta);
    esp_timer_start_periodic(g_timer_planta, cfg::PLANTA_TICK_US);

    Serial.printf("%s pronto: simula motor EKM30 até 6600 rpm e gera CON1. UART desligada por padrão; o MASTER fica no supervisor_s3.\n",
                  cfg::IDENTIDADE);
}

void loop() {
    static uint32_t prox_cmd_ms = 0;
    static uint32_t prox_cursor_ms = 0;
    static uint32_t prox_daq_ms = 0;
    const uint32_t agora_ms = millis();

    if (agora_ms >= prox_cursor_ms) {
        prox_cursor_ms = agora_ms + cfg::CURSOR_PERIODO_MS;
        atualiza_cursor();
    }

    if (g_daq_ativa && (int32_t)(agora_ms - prox_daq_ms) >= 0) {
        // Agenda pelo instante anterior (sem acumular atraso): 20 Hz médios
        prox_daq_ms = (agora_ms - prox_daq_ms > cfg::DAQ_PERIODO_MS) ? agora_ms + cfg::DAQ_PERIODO_MS
                                                                    : prox_daq_ms + cfg::DAQ_PERIODO_MS;
        imprime_daq();
    }

    if (g_uart_ativa) {
        if (agora_ms >= prox_cmd_ms) {
            prox_cmd_ms = agora_ms + cfg::PERIODO_CMD_MS;
            envia_cmd();
        }
        le_uart();
        verifica_prazo();
    } else {
        g_cmd_pendente = false;
        while (Serial1.available()) Serial1.read();  // descarta o que chegar
    }

    while (Serial.available()) {
        static String linha;
        const char c = (char)Serial.read();
        if (c == '\n') {
            trata_linha(linha);
            linha = "";
        } else if (c != '\r') {
            linha += c;
        }
    }
}
