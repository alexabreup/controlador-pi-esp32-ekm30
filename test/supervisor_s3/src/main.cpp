/**
 * main.cpp - Supervisor MASTER da amassadeira (ESP32-S3).
 *
 * Laco de decisao (1 Hz, LPA) e PI de agua (30 s). Comando de rotacao ao DevKit a cada 50 ms.
 * Prioridade de estados (tabela 8): FALHA > P critico > P contradicao > Q contradicao >
 * Q critico > P e Q risco > P risco (dosa) > nivel 0.
 */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "config.h"

namespace {

// ---------------------------------------------------------------------------
// CRC-16/CCITT-FALSE (mesmo do DevKit)
// ---------------------------------------------------------------------------
uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
void grava16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
void grava32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t le32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

// Falhas do DevKit (bits de TEL.falhas)
constexpr uint8_t FALHA_SCT_INVALIDO = 0x40;   // informativo: nao para
constexpr uint8_t FALHAS_BLOQUEANTES = 0x3F;

// ---------------------------------------------------------------------------
// Estados do supervisor
// ---------------------------------------------------------------------------
enum class Estado : uint8_t {
    NIVEL0 = 0,       // parado / sem risco
    P_RISCO = 1,      // dosa agua
    PQ_RISCO = 2,     // pausa de dosagem
    Q_CRITICO = 3,    // alarme de qualidade
    Q_CONTRADICAO = 4,
    P_CONTRADICAO = 5,
    P_CRITICO = 6,    // relé desliga e trava
    FALHA = 7         // sensor invalido ou falha do DevKit
};

// ---------------------------------------------------------------------------
// Estado do processo
// ---------------------------------------------------------------------------
float g_T = NAN;           // massa, MLX1
float g_Tw = NAN;          // agua, MLX2
uint8_t g_mlx1_falhas = 0;
uint8_t g_mlx2_falhas = 0;
bool g_sensor_falha = false;

float g_I_A = 0.0f;        // corrente do TEL (A)
float g_h = cfg::H_INICIAL;  // hidratacao estimada

float g_mu_p = 0, g_lambda_p = 0, g_mu_q = 0, g_lambda_q = 0;
Estado g_estado = Estado::NIVEL0;
bool g_rele_trava = false;     // trava do P critico, so ACK libera
bool g_rodando = false;
uint8_t g_nivel = 0;  // inicia parado: rpm_alvo = 0 até LIGA e NIVEL:n

// PI de agua
float g_I_acc_g = 0.0f;
float g_pi_ultimo_s = 0.0f;
float g_dose_pendente_g = 0.0f;   // grama ainda a enviar (partes de DOSE_MAX_G)
float g_agua_real_g = 0.0f;       // agua entregue (TEL.bomba_ms_acum / MS_POR_GRAMA)
uint32_t g_bomba_ms_ultimo = 0;
bool g_bomba_inicial = true;

// ACK e buzzer
bool g_ack_anterior = true;
uint32_t g_silencio_ate_ms = 0;

// ---------------------------------------------------------------------------
// Telemetria do DevKit
// ---------------------------------------------------------------------------
uint8_t g_seq = 0;
uint8_t g_rx[cfg::TAM_TEL];
size_t g_rx_idx = 0;
uint32_t g_tel_ultimo_ms = 0;
uint8_t t_estado = 0, t_falhas = 0;
uint16_t t_rpm = 0, t_duty_x10 = 0, t_i_rms_ma = 0;
bool g_dev_ok = false;
uint32_t g_cmd_enviados = 0;
uint32_t g_tel_ok = 0;
uint32_t g_tel_crc_erro = 0;
uint32_t g_bytes_rx = 0;          // bytes brutos lidos da UART1
uint32_t g_bytes_descartados = 0; // bytes fora de quadro (lixo antes de A5 5A, tipo inválido)
uint32_t g_tel_timeouts = 0;      // vezes em que o TEL deixou de chegar por mais de TEL_TIMEOUT_MS
bool g_lpa_serial = false;        // LPA:ON liga as linhas LPA,... (1 Hz) para a ponte do aplicativo

// UART sem retorno: já foram enviados CMD suficientes e nenhum TEL chegou. Não é falha do processo.
bool uart_sem_retorno() { return g_tel_ok == 0 && g_cmd_enviados >= 20; }

// Mapeamento de LED pedido ao DevKit (bits 4-7 do CMD)
uint8_t g_codigo_led = 0;

// Pausa entre doses (a bomba so e acionada uma vez por dose)
uint32_t g_proxima_dose_ms = 0;

// ---------------------------------------------------------------------------
// MLX90614
// ---------------------------------------------------------------------------
bool mlx_le(TwoWire& w, float& tc) {
    w.beginTransmission(cfg::MLX_ENDERECO);
    w.write(cfg::MLX_REG_TOBJ1);
    if (w.endTransmission(false) != 0) return false;
    if (w.requestFrom((uint8_t)cfg::MLX_ENDERECO, (uint8_t)3) != 3) return false;
    const uint8_t lsb = w.read();
    const uint8_t msb = w.read();
    w.read();  // PEC: ignorado nesta versao
    const uint16_t raw = (uint16_t)lsb | ((uint16_t)msb << 8);
    if (raw & 0x8000) return false;               // bit de erro
    const float c = raw * 0.02f - 273.15f;
    if (c < cfg::MLX_T_MIN_C || c > cfg::MLX_T_MAX_C) return false;
    tc = c;
    return true;
}

void mlx_atualiza() {
    static uint32_t prox_ms = 0;
    const uint32_t agora = millis();
    if (agora < prox_ms) return;
    prox_ms = agora + cfg::MLX_PERIODO_MS;

    float t;
    if (mlx_le(Wire, t)) { g_T = t; g_mlx1_falhas = 0; }
    else if (g_mlx1_falhas < 255) g_mlx1_falhas++;

    if (mlx_le(Wire1, t)) { g_Tw = t; g_mlx2_falhas = 0; }
    else if (g_mlx2_falhas < 255) g_mlx2_falhas++;

    // MLX1 (massa) e obrigatorio. MLX2 (agua) so usa valor padrao.
    g_sensor_falha = g_mlx1_falhas >= cfg::MLX_FALHAS_CICLOS;
}

// ---------------------------------------------------------------------------
// Logica paraconsistente
// ---------------------------------------------------------------------------
float sat(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

float i_ref(float h) { return cfg::I_REF0_A - cfg::I_REF_K_A * h; }

void lpa_calcula() {
    // Celula P: temperatura e corrente
    g_mu_p = sat((g_T - cfg::MU_T_INI_C) / cfg::MU_T_ESC_C);
    g_lambda_p = sat(1.0f - g_I_A / i_ref(g_h));

    // Celula Q: hidratacao
    g_mu_q = sat((g_h - cfg::H_BASE) / (2.0f * (cfg::H_TETO - cfg::H_BASE)));
    const float ref_base = i_ref(cfg::H_BASE);
    const float d_obs = 1.0f - g_I_A / ref_base;
    const float d_teto = 1.0f - i_ref(cfg::H_TETO) / ref_base;
    const float d_norm = (d_teto > 1e-6f) ? d_obs / (2.0f * d_teto) : 0.0f;
    g_lambda_q = 1.0f - sat(d_norm);
}

Estado estado_do_lpa() {
    // No banco, MLX ausente é diagnóstico, não parada: não há rede nem carga
    // de potência conectada. Falhas reais do DevKit continuam bloqueantes.
    if ((!cfg::BANCO_PROVAS && g_sensor_falha) || (g_dev_ok && (t_falhas & FALHAS_BLOQUEANTES))) return Estado::FALHA;
    if (g_mu_p >= cfg::MU_CRITICO) return Estado::P_CRITICO;
    if (g_mu_p >= cfg::LIMITE_RISCO && g_lambda_p >= cfg::LIMITE_RISCO) return Estado::P_CONTRADICAO;
    if (g_mu_q >= cfg::LIMITE_RISCO && g_lambda_q >= cfg::LIMITE_RISCO) return Estado::Q_CONTRADICAO;
    if (g_mu_q >= cfg::MU_CRITICO) return Estado::Q_CRITICO;
    const bool p_risco = g_mu_p >= cfg::LIMITE_RISCO && g_lambda_p < cfg::LIMITE_RISCO;
    const bool q_risco = g_mu_q >= cfg::LIMITE_RISCO && g_lambda_q < cfg::LIMITE_RISCO;
    if (p_risco && q_risco) return Estado::PQ_RISCO;
    if (p_risco) return Estado::P_RISCO;
    return Estado::NIVEL0;
}

// Codigo de LED (tabela 11) para cada estado
uint8_t codigo_led_do_estado(Estado e) {
    switch (e) {
        case Estado::NIVEL0: return 0;      // apagado (ou 1 se rodando: ver abaixo)
        case Estado::P_RISCO: return 3;     // D1+D2 alternados 2 Hz, dosagem
        case Estado::PQ_RISCO: return 6;    // D2 fixo + D1 0,5 Hz
        case Estado::Q_CRITICO: return 7;   // D2/D3 alternados 1 Hz
        case Estado::Q_CONTRADICAO: return 5;
        case Estado::P_CONTRADICAO: return 4;
        case Estado::P_CRITICO: return 8;   // D3 fixo, rele desligado, tom
        case Estado::FALHA: return 10;      // D1/D2/D3 4 Hz
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Controle de agua (PI com feed-forward)
// ---------------------------------------------------------------------------
void pi_agua_decide(float t_s) {
    // So doseia em P risco, com massa acima do piso e sem pausa
    const bool dosagem_ok = (g_estado == Estado::P_RISCO) && !isnan(g_T) && g_T >= cfg::TEMP_PISO_C &&
                            g_h < cfg::H_TETO;
    if (!dosagem_ok) return;
    if (t_s - g_pi_ultimo_s < cfg::PERIODO_PI_S) return;
    g_pi_ultimo_s = t_s;

    const float Tw = isnan(g_Tw) ? cfg::TW_PADRAO_C : g_Tw;
    const float e = cfg::TEMP_SET_C - g_T;

    // Feed-forward: massa de agua para levar a massa ao alvo com a agua em Tw
    float m_ff = 0.0f;
    const float dT = g_T - Tw;
    if (dT > cfg::DT_MARGEM_TW_C) {
        m_ff = cfg::MASSA_G * cfg::CP_MASSA * e / (cfg::CP_AGUA * dT);
    }

    float dose_g = m_ff + cfg::KP_G_POR_C * e + g_I_acc_g;

    // Anti-windup: integra so se nao estiver saturado
    const bool saturado = dose_g > cfg::DOSE_MAX_G || dose_g < 0.0f;
    if (!saturado) g_I_acc_g += cfg::KI_G_POR_C_S * e * cfg::PERIODO_PI_S;

    if (dose_g < cfg::DOSE_MIN_G) return;      // descarta dose pequena
    if (dose_g > cfg::DOSE_MAX_G) {
        // divide em partes; o restante fica pendente
        g_dose_pendente_g += dose_g - cfg::DOSE_MAX_G;
        dose_g = cfg::DOSE_MAX_G;
    }
    g_dose_pendente_g += dose_g;
}

// Converte pendencia em tempo de bomba para o proximo CMD (uma vez por CMD)
uint16_t dose_ms_proximo() {
    if (g_dose_pendente_g < cfg::DOSE_MIN_G) { g_dose_pendente_g = 0.0f; return 0; }
    float g = g_dose_pendente_g > cfg::DOSE_MAX_G ? cfg::DOSE_MAX_G : g_dose_pendente_g;
    uint16_t ms = (uint16_t)min((float)cfg::DOSE_MS_MAX, g * cfg::MS_POR_GRAMA);
    g_dose_pendente_g -= g;
    if (g_dose_pendente_g < 0.0f) g_dose_pendente_g = 0.0f;
    return ms;
}

// ---------------------------------------------------------------------------
// UART com o DevKit
// ---------------------------------------------------------------------------
void envia_cmd(uint8_t flags, uint16_t rpm_alvo, uint16_t dose_ms) {
    uint8_t q[cfg::TAM_CMD];
    q[0] = 0xA5; q[1] = 0x5A; q[2] = 0x01; q[3] = g_seq++;
    grava32(q + 4, millis());
    grava16(q + 8, rpm_alvo);
    grava16(q + 10, dose_ms);
    q[12] = flags;
    q[13] = 0;
    grava16(q + 14, crc16(q, cfg::TAM_CMD - 2));
    Serial1.write(q, cfg::TAM_CMD);
    g_cmd_enviados++;
}

void processa_tel() {
    if (crc16(g_rx, cfg::TAM_TEL - 2) != le16(g_rx + cfg::TAM_TEL - 2)) { g_tel_crc_erro++; return; }
    t_rpm = le16(g_rx + 8);
    t_duty_x10 = le16(g_rx + 10);
    t_i_rms_ma = le16(g_rx + 12);
    t_estado = g_rx[14];
    t_falhas = g_rx[15];
    const uint32_t bomba = le32(g_rx + 22);

    // Agua realmente entregue: diferenca do acumulado de bomba
    if (g_bomba_inicial) { g_bomba_ms_ultimo = bomba; g_bomba_inicial = false; }
    else if (bomba >= g_bomba_ms_ultimo) {
        g_agua_real_g += (float)(bomba - g_bomba_ms_ultimo) / cfg::MS_POR_GRAMA;
        g_bomba_ms_ultimo = bomba;
    }

    g_I_A = (t_i_rms_ma == 0xFFFF) ? 0.0f : (float)t_i_rms_ma / 1000.0f;
    g_tel_ultimo_ms = millis();
    g_dev_ok = true;
    g_tel_ok++;
}

void le_uart() {
    while (Serial1.available()) {
        const uint8_t b = (uint8_t)Serial1.read();
        g_bytes_rx++;
        if (g_rx_idx == 0) { if (b == 0xA5) g_rx[g_rx_idx++] = b; else g_bytes_descartados++; continue; }
        if (g_rx_idx == 1) {
            if (b == 0x5A) g_rx[g_rx_idx++] = b;
            else { g_bytes_descartados++; g_rx_idx = (b == 0xA5) ? 1 : 0; }
            continue;
        }
        if (g_rx_idx == 2) {
            if (b == 0x81) g_rx[g_rx_idx++] = b;
            else { g_bytes_descartados += 3; g_rx_idx = 0; }
            continue;
        }
        g_rx[g_rx_idx++] = b;
        if (g_rx_idx == cfg::TAM_TEL) { g_rx_idx = 0; processa_tel(); }
    }
    // Timeout do TEL: registra uma vez por interrupção (o diagnóstico continua; nada aqui para o motor)
    if (g_dev_ok && (millis() - g_tel_ultimo_ms) > cfg::TEL_TIMEOUT_MS) { g_dev_ok = false; g_tel_timeouts++; }
}

// ---------------------------------------------------------------------------
// LEDs e buzzer (padrao local, mesmo codigo enviado ao DevKit)
// ---------------------------------------------------------------------------
void pisca_pwm(uint8_t d1, uint8_t d2, uint8_t d3, uint8_t buzzer) {
    digitalWrite(cfg::PIN_LED_D1, d1);
    digitalWrite(cfg::PIN_LED_D2, d2);
    digitalWrite(cfg::PIN_LED_D3, d3);
    (void)buzzer;
}

void leds_atualiza(uint32_t agora_ms) {
    const uint8_t c = g_codigo_led;
    // Fase de 1 s, 4 Hz, 2 Hz, 1 Hz, 0,5 Hz, 0,2 Hz conforme o codigo
    const uint32_t f2 = (agora_ms / 250) % 2;       // 2 Hz (meio periodo 250 ms)
    const uint32_t f4 = (agora_ms / 125) % 2;       // 4 Hz
    const uint32_t f1 = (agora_ms / 500) % 2;       // 1 Hz
    const uint32_t f05 = (agora_ms / 1000) % 2;     // 0,5 Hz
    const uint32_t f02 = (agora_ms / 2500) % 2;     // 0,2 Hz
    uint8_t d1 = 0, d2 = 0, d3 = 0;
    switch (c) {
        case 0: break;
        case 1: d1 = 1; break;
        case 2: d2 = (agora_ms / 500) % 2; break;                // 1 Hz pisca? tabela: D2 1 Hz
        case 3: d1 = f2; d2 = !f2; break;                        // alternados 2 Hz
        case 4: d2 = 1; d3 = f2; break;
        case 5: d2 = f2; d3 = 1; break;
        case 6: d2 = 1; d1 = f05; break;
        case 7: d2 = f1; d3 = !f1; break;
        case 8: d3 = 1; break;
        case 9: d1 = f02; break;
        case 10: d1 = f4; d2 = f4; d3 = f4; break;
        default: break;
    }
    pisca_pwm(d1, d2, d3, 0);
}

void buzzer_atualiza(uint32_t agora_ms) {
    // tone()/noTone() so sao chamados na mudanca de estado: chamar a cada volta
    // do loop reinicia o LEDC do buzzer no core Arduino 3.x.
    static bool soando = false;
    const bool silenciado = agora_ms < g_silencio_ate_ms;
    bool quer_tocar = false;
    if (!silenciado) {
        if (g_estado == Estado::P_CRITICO) quer_tocar = true;
        else if (g_estado == Estado::FALHA) quer_tocar = ((agora_ms / 125) % 2) == 0;  // 4 Hz
    }
    if (quer_tocar != soando) {
        if (quer_tocar) tone(cfg::PIN_BUZZER, cfg::BUZZER_TOM_HZ);
        else noTone(cfg::PIN_BUZZER);
        soando = quer_tocar;
    }
}

void ack_atualiza(uint32_t agora_ms) {
    const bool ack = (digitalRead(cfg::PIN_ACK) == LOW);
    if (ack && !g_ack_anterior) {       // borda de descida
        g_silencio_ate_ms = agora_ms + cfg::ACK_SILENCIO_MS;
        // Libera a trava do P critico somente se o risco ja voltou abaixo do limite
        if (g_mu_p < cfg::MU_CRITICO) g_rele_trava = false;
    }
    g_ack_anterior = ack;
}

// ---------------------------------------------------------------------------
// Decisao a 1 Hz
// ---------------------------------------------------------------------------
float seg_do_boot() { return millis() / 1000.0f; }

void decide_estado() {
    // Hidratacao = inicial + agua realmente entregue / massa
    g_h = cfg::H_INICIAL + g_agua_real_g / cfg::MASSA_G;
    lpa_calcula();
    g_estado = estado_do_lpa();
    if (g_estado == Estado::P_CRITICO) g_rele_trava = true;
    g_codigo_led = codigo_led_do_estado(g_estado);
    if (g_estado == Estado::NIVEL0 && g_rodando) g_codigo_led = 1;   // verde: pronto/rodando
    pi_agua_decide(seg_do_boot());
}

// ---------------------------------------------------------------------------
// Comandos pela serial USB (115200)
// ---------------------------------------------------------------------------
void trata_linha(String l) {
    l.trim();
    l.toUpperCase();
    if (l == "LIGA") { g_rodando = true; Serial.println("OK: ligado"); }
    else if (l == "DESLIGA") { g_rodando = false; Serial.println("OK: desligado"); }
    else if (l.startsWith("NIVEL:")) {
        int n = l.substring(6).toInt();
        if (n >= 0 && n <= 2) { g_nivel = (uint8_t)n; Serial.println("OK: nivel"); }
        else Serial.println("ERRO: nivel 0, 1 ou 2");
    } else if (l == "ACK") {
        g_silencio_ate_ms = millis() + cfg::ACK_SILENCIO_MS;
        if (g_mu_p < cfg::MU_CRITICO) g_rele_trava = false;
        Serial.println("OK: ACK");
    } else if (l == "LPA:ON") { g_lpa_serial = true; Serial.println("OK: linhas LPA ligadas (1 Hz)"); }
    else if (l == "LPA:OFF") { g_lpa_serial = false; Serial.println("OK: linhas LPA desligadas"); }
    else if (l == "STATUS") {
        Serial.printf("T=%.2f Tw=%.2f mu_P=%.3f lam_P=%.3f mu_Q=%.3f lam_Q=%.3f I=%.2fA h=%.3f\n", g_T, g_Tw,
                      g_mu_p, g_lambda_p, g_mu_q, g_lambda_q, g_I_A, g_h);
        Serial.printf("estado=%u led=%u rodando=%d nivel=%u trava=%d dev=%d agua=%.1f g pendente=%.1f g\n",
                      (unsigned)g_estado, g_codigo_led, g_rodando, g_nivel, g_rele_trava, g_dev_ok, g_agua_real_g,
                      g_dose_pendente_g);
        Serial.printf("DevKit: estado=%u falhas=0x%02X rpm=%u duty=%u.%u%% I=%u mA%s\n",
                      t_estado, t_falhas, t_rpm, t_duty_x10 / 10, t_duty_x10 % 10, t_i_rms_ma,
                      t_i_rms_ma == 0xFFFF ? " (corrente invalida)" : "");
        // Enlace UART: nunca esconde os demais diagnósticos; só acrescenta o aviso
        Serial.printf("UART: CMD_enviados=%lu TEL_recebidos=%lu CRC_erro=%lu bytes_rx=%lu descartados=%lu timeouts_TEL=%lu "
                      "ultimo_TEL_ha=%s%s\n",
                      (unsigned long)g_cmd_enviados, (unsigned long)g_tel_ok, (unsigned long)g_tel_crc_erro,
                      (unsigned long)g_bytes_rx, (unsigned long)g_bytes_descartados, (unsigned long)g_tel_timeouts,
                      g_tel_ok ? String((unsigned long)(millis() - g_tel_ultimo_ms)).c_str() : "nunca",
                      uart_sem_retorno() ? " | UART sem retorno" : "");
    } else {
        Serial.println("ERRO: comando desconhecido (LIGA, DESLIGA, NIVEL:n, ACK, STATUS, LPA:ON, LPA:OFF)");
    }
}

// Linha para a ponte do aplicativo (LPA:ON), 1 Hz. NaN vira "nan" (a ponte converte em ausente).
void imprime_lpa() {
    Serial.printf("LPA,%lu,%u,%.3f,%.3f,%.3f,%.3f,%.2f,%d,%d,%lu,%lu,%lu,%lu\n", (unsigned long)millis(),
                  (unsigned)g_estado, g_mu_p, g_lambda_p, g_mu_q, g_lambda_q, g_T, g_dev_ok ? 1 : 0,
                  uart_sem_retorno() ? 1 : 0, (unsigned long)g_cmd_enviados, (unsigned long)g_tel_ok,
                  (unsigned long)g_tel_crc_erro, (unsigned long)g_tel_timeouts);
}

uint16_t rpm_do_nivel() {
    if (!g_rodando || g_nivel == 0) return 0;
    return g_nivel == 1 ? cfg::RPM_VEL1 : cfg::RPM_VEL2;
}

}  // namespace

void setup() {
    Serial.begin(cfg::SERIAL_BAUD);
    Serial1.begin(cfg::UART_BAUD, SERIAL_8N1, cfg::PIN_UART_RX, cfg::PIN_UART_TX);

    Wire.begin(cfg::PIN_MLX1_SDA, cfg::PIN_MLX1_SCL, 100000);
    Wire1.begin(cfg::PIN_MLX2_SDA, cfg::PIN_MLX2_SCL, 100000);

    pinMode(cfg::PIN_LED_D1, OUTPUT);
    pinMode(cfg::PIN_LED_D2, OUTPUT);
    pinMode(cfg::PIN_LED_D3, OUTPUT);
    pinMode(cfg::PIN_ACK, INPUT_PULLUP);
    pinMode(cfg::PIN_BUZZER, OUTPUT);

    // Autoteste visual: os tres LEDs, 300 ms cada
    digitalWrite(cfg::PIN_LED_D1, HIGH); delay(300); digitalWrite(cfg::PIN_LED_D1, LOW);
    digitalWrite(cfg::PIN_LED_D2, HIGH); delay(300); digitalWrite(cfg::PIN_LED_D2, LOW);
    digitalWrite(cfg::PIN_LED_D3, HIGH); delay(300); digitalWrite(cfg::PIN_LED_D3, LOW);

    Serial.println("Supervisor master pronto. Comandos: LIGA, DESLIGA, NIVEL:n, ACK, STATUS");
}

void loop() {
    static uint32_t prox_cmd_ms = 0;
    static uint32_t prox_decisao_ms = 0;
    const uint32_t agora = millis();

    mlx_atualiza();
    le_uart();
    ack_atualiza(agora);

    // Decisao a 1 Hz
    if (agora >= prox_decisao_ms) {
        prox_decisao_ms = agora + 1000;
        decide_estado();
        if (g_lpa_serial) imprime_lpa();
    }

    // Comando ao DevKit a cada 50 ms
    if (agora >= prox_cmd_ms) {
        prox_cmd_ms = agora + cfg::PERIODO_CMD_MS;

        const bool emergencia = (g_estado == Estado::FALHA) || (g_estado == Estado::P_CRITICO);
        const bool rele = g_rodando && !g_rele_trava && !emergencia;
        uint8_t flags = 0;
        if (rele) flags |= 0x01;
        if (emergencia) flags |= 0x02;
        flags |= (uint8_t)((g_codigo_led & 0x0F) << 4);

        // Rotacao zero se houver emergencia ou o rele nao estiver liberado
        uint16_t rpm = rele ? rpm_do_nivel() : 0;
        // Dose: enviada UMA vez (um CMD), e so depois que a bomba tiver parado + 1 s de folga
        uint16_t dose_ms = 0;
        const bool dosagem_liberada = rele && agora >= g_proxima_dose_ms &&
                                      g_estado != Estado::P_CONTRADICAO && g_estado != Estado::PQ_RISCO;
        if (dosagem_liberada && g_dose_pendente_g >= cfg::DOSE_MIN_G) {
            dose_ms = dose_ms_proximo();
            g_proxima_dose_ms = agora + dose_ms + 1000;
        }
        envia_cmd(flags, rpm, dose_ms);
    }

    leds_atualiza(agora);
    buzzer_atualiza(agora);

    // Serial USB
    static String linha;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\n') { trata_linha(linha); linha = ""; }
        else if (c != '\r') linha += c;
    }
}
