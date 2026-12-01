/**
 * main.cpp - Simulador do motor da batedeira EKM30 em STM32 Blue Pill (STM32F103C8T6).
 *
 * Porta do test/banco_provas_s3 (identidade "S3-SIMULADOR-MOTOR") para o Blue Pill, com
 * identidade "STM32-SIMULADOR-MOTOR". O Blue Pill ocupa o lugar da placa Electrolux no lado
 * "vivo" (vermelho) da Folha D e nao toca a rede eletrica.
 *  - le o cursor W (PA1, ADC): posicao do "botao" = W / C3+ (ratiometrico, como um potenciometro);
 *  - detecta a energizacao comandada pelo rele K1 no PB0 (equivalente ao GPIO7 do S3), com
 *    pull-up e logica invertida (commit 11044bb): o DevKit comanda o rele pelo GPIO26 com
 *    RELE_ATIVO_ALTO=false, logo nivel BAIXO = K1 fechado = placa energizada; nivel ALTO ou
 *    fio ausente = K1 aberto = desenergizada (seguro);
 *  - simula a planta (primeira ordem, limitada a 6600 rpm), o boot da placa e a regra "o botao
 *    precisa estar no zero ao energizar";
 *  - gera o OP do sensor do CON1 em PA0 (TIM2_CH1) por PWM de hardware, sem polling: pulso alto
 *    de 1 ms a f = rpm x PPR / 60. Chega ao GPIO27 do DevKit pelo Q3 e pelo U3 (invertido);
 *  - conta bordas/s em janela de 1 s (1 pulso = 1 borda util para o DevKit, que mede na descida);
 *  - console serial propria em 115200 (USART1, PA9/PA10). Nao existe barramento UART de mestre
 *    aqui: a serial e a interface do simulador.
 *
 * Comandos pela console (115200), um por linha:
 *   STATUS | STATS | CSV | PPR:x | TAU:x | CARGA:x
 *   PWM_INPUT:CURSOR | PWM_INPUT:DIRETO
 *   REL:AUTO | REL:IGNORA | ZERO:ON | ZERO:OFF
 *   DAQ | DAQ:ON | DAQ:OFF
 *   FALHA:OP_TRAVA_BAIXO | FALHA:OP_ABERTO | FALHA:LIMPA
 *   TESTE:CURSOR[:duty] | TESTE:CON1 | TESTE:TUDO | AJUDA
 */
#include <Arduino.h>
#include <HardwareTimer.h>
#include <math.h>

#include "config.h"

namespace {

// ---------------------------------------------------------------------------
// Estado compartilhado. Escrito por ISR, lido no loop.
// ---------------------------------------------------------------------------
HardwareTimer* g_tim_op = nullptr;   // TIM2: PWM do OP
HardwareTimer* g_tim_ctrl = nullptr; // TIM3: tick de controle de 1 ms

// PWM direto (PB5), opcional: a ISR guarda so inteiros e micros().
volatile uint32_t g_subida_us = 0;        // instante da ultima borda de subida
volatile uint32_t g_ultima_borda_us = 0;  // instante da ultima borda (qualquer)
volatile uint32_t g_periodo_us = 0;       // periodo entre duas subidas
volatile uint32_t g_alto_us = 0;          // tempo em alto do ultimo ciclo
volatile uint32_t g_bordas_pwm = 0;       // total de bordas vistas
volatile bool g_subida_vista = false;

// Resultado da medição (atualizado a cada 1 ms pela ISR de controle)
volatile bool g_pwm_valido = false;       // ha PWM chaveando (ou nivel alto fixo = 100 %)
volatile float g_duty_direto_pct = 0.0f;  // duty medido, filtrado
volatile float g_pwm_freq_hz = 0.0f;     // frequencia do PWM medido
volatile bool g_pwm_nivel_fixo = false;   // sem bordas: o pino esta parado em alto ou baixo

// Entrada que define a posicao simulada do botao
volatile bool g_entrada_direto = cfg::ENTRADA_PWM_DIRETO_PADRAO;
volatile bool g_entrada_valida = false;

// Cursor e placa
volatile float g_cursor_v = 0.0f;    // V - tensao no W
volatile float g_posicao = 0.0f;    // fracao 0..1 - posicao EFETIVA do botao (entrada ativa)
volatile float g_posicao_cursor = 0.0f;  // fracao 0..1 - posicao vista pelo cursor (PA1)
volatile float g_op_hz = 0.0f;      // Hz - frequencia gerada no OP (rpm x PPR / 60)
volatile uint8_t g_faixa = 0;       // faixa do seletor simulada (0..12)
volatile float g_carga_pct = 0.0f;  // % - perturbacao aplicada a planta
volatile float g_i_motor_sim_a = 0.0f;  // A - corrente exclusivamente simulada
volatile bool g_energizada = false;
volatile bool g_em_boot = false;
volatile bool g_travada_zero = false;
volatile uint32_t g_energizacoes = 0;
volatile uint32_t g_partidas_travadas = 0;
bool g_exige_zero = cfg::EXIGE_ZERO_PADRAO;
bool g_rele_ignora = cfg::RELE_IGNORA_PADRAO;

// Planta e sensor
volatile float g_rpm = 0.0f;         // rpm simulado
volatile float g_ref_rpm = 0.0f;     // rpm de regime pedido pela posicao do botao
volatile float g_f_desejada_hz = 0.0f;  // Hz - frequencia pedida a planta (aplicada ao TIM2 no loop)
volatile uint32_t g_pulsos = 0;      // pulsos gerados no OP (ISR de overflow do TIM2)
volatile uint32_t g_bordas_s = 0;    // bordas geradas na ultima janela de 1 s
volatile bool g_op_nivel = false;    // nivel atual do PA0 (para o DAQ)
volatile bool g_falha_trava_baixo = false;  // FALHA:OP_TRAVA_BAIXO (OP preso em alto)
volatile bool g_falha_aberto = false;       // FALHA:OP_ABERTO (sensor solto: OP em baixo, sem pulsos)

float g_tau_s = cfg::TAU_S_PADRAO;
uint8_t g_ppr = cfg::PPR_PADRAO;

bool g_daq_ativa = false;

// ---------------------------------------------------------------------------
// ISR do PB5: medicao do PWM direto (opcional, diagnostico)
// ---------------------------------------------------------------------------
void isr_pwm() {
    const uint32_t agora = micros();
    const int nivel = digitalRead(cfg::PIN_PWM_IN);
    noInterrupts();
    g_ultima_borda_us = agora;
    g_bordas_pwm = g_bordas_pwm + 1;
    if (nivel) {
        if (g_subida_vista) g_periodo_us = agora - g_subida_us;
        g_subida_us = agora;
        g_subida_vista = true;
    } else if (g_subida_vista) {
        g_alto_us = agora - g_subida_us;
    }
    interrupts();
}

/** Calcula duty, frequencia e validade do PWM do PB5. Chamada na ISR de controle (fora da ISR do PB5). */
void atualiza_pwm_direto() {
    uint32_t ultima, periodo, alto;
    noInterrupts();
    ultima = g_ultima_borda_us;
    periodo = g_periodo_us;
    alto = g_alto_us;
    interrupts();
    const uint32_t idade_us = micros() - ultima;
    if (idade_us <= cfg::PWM_TIMEOUT_US && periodo >= cfg::PWM_PERIODO_MIN_US &&
        periodo <= cfg::PWM_PERIODO_MAX_US) {
        float d = 100.0f * (float)alto / (float)periodo;
        if (d > 100.0f) d = 100.0f;
        g_duty_direto_pct = g_duty_direto_pct + cfg::PWM_FILTRO_ALFA * (d - g_duty_direto_pct);
        g_pwm_freq_hz = 1e6f / (float)periodo;
        g_pwm_nivel_fixo = false;
        g_pwm_valido = true;
        return;
    }
    // Sem bordas: nivel fixo. Alto = 100 % (valido); baixo = 0 % ou fio solto (invalido)
    g_pwm_freq_hz = 0.0f;
    g_pwm_nivel_fixo = true;
    if (digitalRead(cfg::PIN_PWM_IN) == HIGH) {
        g_duty_direto_pct = 100.0f;
        g_pwm_valido = true;
    } else {
        g_duty_direto_pct = 0.0f;
        g_pwm_valido = false;
    }
}

// ---------------------------------------------------------------------------
// ISR de controle (TIM3, 1 kHz): placa, entrada, referencia e planta.
// Nada de impressao nem alocacao aqui; so contas curtas e escritas em volateis.
// ---------------------------------------------------------------------------
void isr_controle() {
    static bool energizada_ant = false;
    static uint32_t boot_ms = 0;
    static uint32_t zero_ms = 0;
    static uint32_t janela_ms = 0;
    static uint32_t pulsos_inicio_janela = 0;

    if (++janela_ms >= 1000) {
        g_bordas_s = g_pulsos - pulsos_inicio_janela;
        pulsos_inicio_janela = g_pulsos;
        janela_ms = 0;
    }

    // 0) Medicao do PWM direto (PB5), independente do cursor (PA1)
    atualiza_pwm_direto();

    // 0b) Posicao do botao: PWM_DIRETO usa o duty medido; CURSOR usa o ADC do PA1
    if (g_entrada_direto) {
        g_entrada_valida = g_pwm_valido;
        g_posicao = g_pwm_valido ? g_duty_direto_pct / 100.0f : 0.0f;
    } else {
        g_entrada_valida = true;  // o cursor sempre tem leitura (0 V = botao no zero)
        g_posicao = g_posicao_cursor;
    }

    // 1) Energizacao pelo rele K1: o modulo de reles do DevKit e ativo em nivel BAIXO
    //    (RELE_ATIVO_ALTO = false no include/config.h do no). GPIO26 em BAIXO = K1 fechado
    //    = placa energizada; ALTO ou fio ausente (pull-up) = K1 aberto = desenergizada.
    const bool energizada = g_rele_ignora || (digitalRead(cfg::PIN_RELE_IN) == LOW);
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
                g_travada_zero = true;  // energizou com o botao fora do zero: fica parada
                g_partidas_travadas = g_partidas_travadas + 1;
                zero_ms = 0;
            }
        }
    } else if (g_travada_zero) {
        zero_ms = no_zero ? zero_ms + 1 : 0;
        if (zero_ms >= cfg::ZERO_CONFIRMA_MS) g_travada_zero = false;  // voltou ao zero: libera
    }

    // 3) Referencia de rotacao: a posicao escolhe uma das faixas do seletor.
    // Abaixo da zona morta nao ha velocidade; acima dela, ceil(posicao*12) escolhe 1..12.
    uint8_t faixa = 0;
    if (g_posicao > cfg::POSICAO_MORTA_MAX) {
        faixa = (uint8_t)ceilf(g_posicao * 12.0f);
        if (faixa > 12) faixa = 12;
    }
    g_faixa = faixa;
    float ref = 0.0f;
    if (energizada && !g_em_boot && !g_travada_zero) {
        ref = cfg::RPM_MAX_SIMULADO * (float)faixa / 12.0f;
        ref *= 1.0f - cfg::QUEDA_RPM_CARGA_MAX * (g_carga_pct / cfg::CARGA_MAX_PCT);
        if (ref > cfg::RPM_MAX_SIMULADO) ref = cfg::RPM_MAX_SIMULADO;
    }
    g_ref_rpm = ref;

    // 4) Planta de primeira ordem (sem energia o motor so desacelera)
    const float dt_s = (float)cfg::TICK_CONTROLE_MS / 1000.0f;
    g_rpm = g_rpm + (ref - g_rpm) * (dt_s / g_tau_s);
    if (g_rpm < 0.5f && ref == 0.0f) g_rpm = 0.0f;

    // 5) Sensor do motor: f = rpm x PPR / 60 (Hz). Sem energia o sensor nao e alimentado.
    const float f_hz = g_energizada ? g_rpm * (float)g_ppr / 60.0f : 0.0f;
    g_op_hz = f_hz;
    g_f_desejada_hz = f_hz;
    if (g_energizada && g_rpm > 0.0f) {
        const float v_motor = cfg::V_MOTOR_SIM_MIN_V +
                              (cfg::V_MOTOR_SIM_MAX_V - cfg::V_MOTOR_SIM_MIN_V) *
                                  (g_rpm / cfg::RPM_MAX_SIMULADO);
        g_i_motor_sim_a = (v_motor / cfg::R_MOTOR_SIM_OHM) *
                          (1.0f + cfg::FATOR_CORRENTE_CARGA_MAX * (g_carga_pct / cfg::CARGA_MAX_PCT));
    } else {
        g_i_motor_sim_a = 0.0f;
    }
}

// ---------------------------------------------------------------------------
// Cursor W (lido no loop a cada CURSOR_PERIODO_MS)
// ---------------------------------------------------------------------------
float le_cursor_v() {
    uint32_t soma = 0;
    for (uint8_t i = 0; i < cfg::CURSOR_AMOSTRAS; i++) soma += analogRead(cfg::PIN_CURSOR_ADC);
    const float conta = (float)soma / cfg::CURSOR_AMOSTRAS;
    const float v_adc = conta * cfg::ADC_VREF_V / (float)cfg::ADC_MAX;
    return v_adc * cfg::CURSOR_DIVISOR;
}

void atualiza_cursor() {
    const float v = le_cursor_v();
    float p = v / cfg::C3_MAIS_V;
    if (p < 0.0f) p = 0.0f;
    if (p > 1.0f) p = 1.0f;
    g_cursor_v = v;
    g_posicao_cursor = p;  // a posicao efetiva e escolhida na ISR de controle, conforme PWM_INPUT
}

// ---------------------------------------------------------------------------
// Geracao do OP pelo TIM2 (PWM de hardware, sem polling)
// ---------------------------------------------------------------------------
enum EstadoOp { OP_PARADO_BAIXO, OP_PARADO_ALTO, OP_ATIVO };

// ISR de overflow do TIM2: 1 pulso por periodo. Curta, so incrementa.
void isr_pulso_op() { g_pulsos = g_pulsos + 1; }

/** Aplica ao TIM2 a frequencia pedida (f em Hz). Pulso alto de 1 ms (metade do periodo se curto). */
void aplica_f_op(float f) {
    static EstadoOp estado = OP_PARADO_BAIXO;
    if (f < cfg::F_OP_MIN_HZ) {
        if (estado != OP_PARADO_BAIXO) {
            g_tim_op->pause();
            pinMode(cfg::PIN_OP_OUT, OUTPUT);
            digitalWrite(cfg::PIN_OP_OUT, LOW);
        }
        estado = OP_PARADO_BAIXO;
        g_op_nivel = false;
        return;
    }
    // Prescaler escolhido para caber o periodo em 16 bits. Clock do timer: 72 MHz.
    const uint32_t T_us = (uint32_t)(1000000.0f / f + 0.5f);
    uint32_t presc, tick_us;
    if (T_us <= 65535) {
        presc = 72;     // tick de 1 us
        tick_us = 1;
    } else if (T_us <= 655350) {
        presc = 720;    // tick de 10 us
        tick_us = 10;
    } else {
        presc = 7200;   // tick de 100 us
        tick_us = 100;
    }
    uint32_t arr = T_us / tick_us;
    if (arr < 2) arr = 2;
    if (arr > 65535) arr = 65535;
    uint32_t alto_us = cfg::PULSO_ALTO_US;
    if (T_us < 2 * cfg::PULSO_ALTO_US) alto_us = T_us / 2;  // periodo curto: 50 %
    uint32_t ccr = alto_us / tick_us;
    if (ccr == 0) ccr = 1;
    if (ccr > arr - 1) ccr = arr - 1;

    // Durante a rampa o TIM2 ja esta contando. As escritas abaixo entram no
    // proximo update do timer; nao emitir UG a cada tick, pois isso reinicia
    // CNT e pode impedir o fechamento de periodos longos (especialmente em
    // baixa rotacao).
    const bool ja_rodando = estado == OP_ATIVO;
    g_tim_op->setPrescaleFactor(presc);
    g_tim_op->setOverflow(arr, TICK_FORMAT);
    g_tim_op->setCaptureCompare(1, ccr, TICK_COMPARE_FORMAT);
    if (!ja_rodando) {
        g_tim_op->refresh();
        g_tim_op->resume();
    }
    estado = OP_ATIVO;
    g_op_nivel = true;
}

/** Forca o OP em nivel alto (falha OP_TRAVA_BAIXO) ou baixo (falha OP_ABERTO). */
void para_op_alto() {
    g_tim_op->pause();
    pinMode(cfg::PIN_OP_OUT, OUTPUT);
    digitalWrite(cfg::PIN_OP_OUT, HIGH);
    g_op_nivel = true;
}

// ---------------------------------------------------------------------------
// Testes (PASS/FALHA)
// ---------------------------------------------------------------------------
void teste_cursor(float duty_pct) {
    // Sem duty informado, usa o PWM direto (PB5), se estiver ligado
    if (duty_pct < 0.0f) {
        if (!g_pwm_valido) {
            Serial.println("TESTE cursor: informe o duty do DevKit, ex.: TESTE:CURSOR:25 (PB5 sem PWM)");
            return;
        }
        duty_pct = g_duty_direto_pct;
    }
    const float v = g_cursor_v;
    const float v_esperado = cfg::C3_MAIS_V * duty_pct / 100.0f;
    const bool ok = fabsf(v - v_esperado) <= cfg::TOL_CURSOR_V;
    Serial.printf("TESTE cursor: duty=%.1f %% W=%.3f V esperado=%.3f V -> %s\n", duty_pct, v, v_esperado,
                  ok ? "PASS" : "FALHA");
}

void teste_con1() {
    // Conta os pulsos gerados em 1 s e compara com rpm x PPR / 60
    const uint32_t p0 = g_pulsos;
    const float rpm0 = g_rpm;
    delay(1000);  // so no teste manual (a planta segue na ISR de controle)
    const float f_med = (float)(g_pulsos - p0);
    const float f_esp = g_energizada ? 0.5f * (rpm0 + g_rpm) * (float)g_ppr / 60.0f : 0.0f;
    const float erro = (f_esp > 1.0f) ? 100.0f * fabsf(f_med - f_esp) / f_esp : 0.0f;
    const bool ok = (f_esp > 1.0f) ? (erro <= cfg::TOL_CON1_PCT || fabsf(f_med - f_esp) <= 1.0f) : (f_med <= 1.0f);
    Serial.printf("TESTE con1: entrada=%s f_gerada=%.1f Hz f_esp=%.1f Hz erro=%.2f %% -> %s (confira rpm no DevKit)\n",
                  g_entrada_direto ? "PWM_DIRETO" : "CURSOR", f_med, f_esp, erro, ok ? "PASS" : "FALHA");
    if (f_esp <= 1.0f)
        Serial.println("TESTE con1: sem OP esperado (placa desenergizada ou posicao 0): o PASS acima e so de repouso");
}

void teste_tudo() {
    teste_cursor(-1.0f);
    teste_con1();
}

// ---------------------------------------------------------------------------
// Status, DAQ e comandos
// ---------------------------------------------------------------------------
const char* texto_placa() {
    if (!g_energizada) return "DESENERGIZADA";
    if (g_em_boot) return "BOOT";
    if (g_travada_zero) return "TRAVADA(botao fora do zero ao energizar)";
    return "OPERANDO";
}

const char* texto_entrada() { return g_entrada_direto ? "PWM_DIRETO" : "CURSOR"; }

// Valores EQUIVALENTES: SIMULADOS, didaticos. Nao existe tensao de 127 V nem tensao real no motor.
float v_motor_equivalente() {
    if (!g_energizada || g_em_boot || g_travada_zero || g_rpm <= 0.0f) return 0.0f;
    return cfg::V_MOTOR_SIM_MIN_V +
           (cfg::V_MOTOR_SIM_MAX_V - cfg::V_MOTOR_SIM_MIN_V) * (g_rpm / cfg::RPM_MAX_SIMULADO);
}

const char* texto_falha_simulada() {
    if (g_falha_aberto) return "OP_ABERTO";
    if (g_falha_trava_baixo) return "OP_TRAVA_BAIXO";
    return "NENHUMA";
}

void imprime_status() {
    Serial.printf("BANCO_DE_PROVAS ENTRADA=%s (%s) | posicao=%.1f %% | cursor PA1 (REAL, medido)=%.3f V posicao_cursor=%.1f %%\n",
                  texto_entrada(), g_entrada_valida ? "valida" : "SEM SINAL", g_posicao * 100.0f, g_cursor_v,
                  g_posicao_cursor * 100.0f);
    Serial.printf("IDENTIDADE=%s | PLACA %s | faixa=%u | ref=%.0f rpm rpm_simulada=%.1f | OP=%.2f Hz | bordas/s=%lu | PPR=%u TAU=%.2f s\n",
                  cfg::IDENTIDADE, texto_placa(), (unsigned)g_faixa, g_ref_rpm, g_rpm, g_op_hz,
                  (unsigned long)g_bordas_s, g_ppr, g_tau_s);
    Serial.printf("      carga=%.1f %% i_motor_sim=%.3f A [SIMULADO]\n", g_carga_pct, g_i_motor_sim_a);
    char pwm_txt[48];
    if (!g_pwm_valido) snprintf(pwm_txt, sizeof(pwm_txt), "sem sinal");
    else if (g_pwm_nivel_fixo) snprintf(pwm_txt, sizeof(pwm_txt), "%.2f %% (nivel fixo alto)", g_duty_direto_pct);
    else snprintf(pwm_txt, sizeof(pwm_txt), "%.2f %% a %.0f Hz", g_duty_direto_pct, g_pwm_freq_hz);
    Serial.printf("      PB0(rele)=%s exige_zero=%s energizacoes=%lu travadas=%lu pwm_direto(PB5)=%s bordas=%lu\n",
                  g_rele_ignora ? "IGNORADO" : (digitalRead(cfg::PIN_RELE_IN) == LOW ? "FECHADO" : "ABERTO"),
                  g_exige_zero ? "SIM" : "NAO", (unsigned long)g_energizacoes, (unsigned long)g_partidas_travadas,
                  pwm_txt, (unsigned long)g_bordas_pwm);
    Serial.printf("      SIMULADO: vcc_equivalente=%.0f V (3,3 V do banco = 127 V didatico) motor_equivalente=%.1f V. Nao ha tensao real de 127 V.\n",
                  g_energizada ? 127.0f : 0.0f, v_motor_equivalente());
    Serial.printf("      falha_simulada=%s DAQ=%s\n", texto_falha_simulada(), g_daq_ativa ? "ON" : "OFF");
}

void imprime_stats() {
    Serial.printf("CON1: pulsos gerados=%lu bordas/s=%lu\n", (unsigned long)g_pulsos, (unsigned long)g_bordas_s);
    Serial.printf("BORDAS_PWM(PB5)=%lu energizacoes=%lu travadas=%lu\n", (unsigned long)g_bordas_pwm,
                  (unsigned long)g_energizacoes, (unsigned long)g_partidas_travadas);
}

void imprime_daq_campos() {
    Serial.println("DAQ_CAMPOS,timestamp_ms,pwm_duty_pct[REAL;nan=sem sinal],cursor_real_v[REAL],entrada_ativa,"
                   "faixa,rpm_simulada[SIMULADO],op_level[REAL],op_hz[SIMULADO],bordas_s[SIMULADO],"
                   "carga_pct[SIMULADO],i_motor_sim_a[SIMULADO],vcc_real_v[NOMINAL],"
                   "vcc_equivalente_v[SIMULADO],tensao_motor_equivalente_v[SIMULADO],ppr,energizada,falha_simulada");
}

void imprime_daq() {
    const bool pwm_ok = g_pwm_valido;
    const float pwm = pwm_ok ? g_duty_direto_pct : NAN;
    Serial.printf("DAQ,%lu,%.3f,%.3f,%s,%u,%.1f,%d,%.2f,%lu,%.1f,%.3f,%.2f,%.1f,%.1f,%u,%d,%s\n",
                  (unsigned long)millis(), pwm, g_cursor_v, texto_entrada(), (unsigned)g_faixa, g_rpm,
                  g_op_nivel ? 1 : 0, g_op_hz, (unsigned long)g_bordas_s, g_carga_pct, g_i_motor_sim_a,
                  cfg::C3_MAIS_V, g_energizada ? 127.0f : 0.0f, v_motor_equivalente(), (unsigned)g_ppr,
                  g_energizada ? 1 : 0, texto_falha_simulada());
}

void imprime_ajuda() {
    Serial.println("Comandos: STATUS | STATS | CSV | PPR:x | TAU:x | CARGA:x | PWM_INPUT:CURSOR|DIRETO");
    Serial.println("          REL:AUTO|IGNORA | ZERO:ON|OFF | DAQ | DAQ:ON | DAQ:OFF");
    Serial.println("          FALHA:OP_TRAVA_BAIXO | FALHA:OP_ABERTO | FALHA:LIMPA");
    Serial.println("          TESTE:CURSOR[:duty] | TESTE:CON1 | TESTE:TUDO | AJUDA");
}

void aplica_falha(const String& nome) {
    if (nome == "OP_TRAVA_BAIXO") g_falha_trava_baixo = true;
    else if (nome == "OP_ABERTO") g_falha_aberto = true;
    else if (nome == "LIMPA") g_falha_trava_baixo = g_falha_aberto = false;
    else {
        Serial.println("ERRO: falha desconhecida");
        return;
    }
    Serial.print("FALHA ativa: ");
    Serial.println(nome);
}

void trata_linha(String l) {
    l.trim();
    l.toUpperCase();
    if (l.length() == 0) return;
    if (l == "STATUS") imprime_status();
    else if (l == "STATS") imprime_stats();
    else if (l == "PWM_INPUT:CURSOR") { g_entrada_direto = false; Serial.println("ENTRADA=CURSOR (posicao pelo PA1)"); }
    else if (l == "PWM_INPUT:DIRETO") { g_entrada_direto = true; Serial.println("ENTRADA=PWM_DIRETO (posicao = duty do PB5 / 100)"); }
    else if (l == "DAQ:ON") { g_daq_ativa = true; imprime_daq_campos(); Serial.println("DAQ ligada: 20 Hz"); }
    else if (l == "DAQ:OFF") { g_daq_ativa = false; Serial.println("DAQ desligada"); }
    else if (l == "DAQ") imprime_daq();
    else if (l == "CSV") Serial.printf("%lu,%s,%.3f,%.2f,%.1f,%.1f\n", (unsigned long)millis(), texto_placa(), g_cursor_v,
                                       g_posicao * 100.0f, g_ref_rpm, g_rpm);
    else if (l.startsWith("CARGA:")) {
        float carga = l.substring(6).toFloat();
        if (carga < 0.0f) carga = 0.0f;
        if (carga > cfg::CARGA_MAX_PCT) carga = cfg::CARGA_MAX_PCT;
        g_carga_pct = carga;
    }
    else if (l.startsWith("PPR:")) {
        const int v = l.substring(4).toInt();
        if (v >= 1 && v <= cfg::PPR_MAX) g_ppr = (uint8_t)v;
    } else if (l.startsWith("TAU:")) {
        const float t = l.substring(4).toFloat();
        if (t > 0.01f) g_tau_s = t;
    } else if (l == "REL:AUTO") { g_rele_ignora = false; Serial.println("Energizacao pelo PB0 (rele do DevKit)"); }
    else if (l == "REL:IGNORA") { g_rele_ignora = true; Serial.println("Placa sempre energizada (PB0 ignorado)"); }
    else if (l == "ZERO:ON") { g_exige_zero = true; Serial.println("Exige botao no zero ao energizar"); }
    else if (l == "ZERO:OFF") { g_exige_zero = false; Serial.println("Nao exige botao no zero"); }
    else if (l.startsWith("FALHA:")) aplica_falha(l.substring(6));
    else if (l == "TESTE:CURSOR") teste_cursor(-1.0f);
    else if (l.startsWith("TESTE:CURSOR:")) teste_cursor(l.substring(13).toFloat());
    else if (l == "TESTE:CON1") teste_con1();
    else if (l == "TESTE:TUDO") teste_tudo();
    else if (l == "AJUDA" || l == "HELP") imprime_ajuda();
    else Serial.println("ERRO: comando desconhecido (AJUDA lista os comandos)");
}

}  // namespace

void setup() {
    Serial.begin(cfg::SERIAL_BAUD);

    // OP começa em baixo: sensor sem pulso, LED do U3 apagado, GPIO27 do DevKit em alto
    pinMode(cfg::PIN_OP_OUT, OUTPUT);
    digitalWrite(cfg::PIN_OP_OUT, LOW);

    // Comando do rele K1 (GPIO26 do DevKit, ligado ao PB0): o modulo de 4 reles tem entrada IN
    // ativa em nivel BAIXO. GPIO26 em BAIXO = K1 fechado = placa energizada; ALTO (ou fio
    // ausente, com pull-up) = K1 aberto = desenergizada (seguro).
    pinMode(cfg::PIN_RELE_IN, INPUT_PULLUP);
    pinMode(cfg::PIN_PWM_IN, INPUT_PULLDOWN);  // sem fio = sem PWM (nao flutua)
    attachInterrupt(digitalPinToInterrupt(cfg::PIN_PWM_IN), isr_pwm, CHANGE);

    // Cursor W (PA1)
    analogReadResolution(12);
    atualiza_cursor();

    // TIM2: gerador do OP (PWM de hardware no PA0), parado ate a planta pedir frequencia
    g_tim_op = new HardwareTimer(TIM2);
    g_tim_op->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, cfg::PIN_OP_OUT);
    g_tim_op->attachInterrupt(isr_pulso_op);
    g_tim_op->pause();

    // TIM3: tick de controle de 1 kHz
    g_tim_ctrl = new HardwareTimer(TIM3);
    g_tim_ctrl->setOverflow(1000, MICROSEC_FORMAT);  // 1 kHz
    g_tim_ctrl->attachInterrupt(isr_controle);
    g_tim_ctrl->resume();

    Serial.printf("%s pronto: simula motor EKM30 ate 6600 rpm e gera CON1 no PA0 (TIM2, hardware).\n",
                  cfg::IDENTIDADE);
    Serial.println("Firmware SIMULADOR de bancada: nao ligar ao equipamento real energizado.");
    Serial.println("Console serial propria (nao ha mestre UART no Blue Pill). AJUDA lista os comandos.");
}

void loop() {
    static uint32_t prox_cursor_ms = 0;
    static uint32_t prox_daq_ms = 0;
    static float f_aplicada_hz = -1.0f;
    static uint32_t ultima_op_ms = 0;
    static bool trava_alta_ativa = false;
    static bool aberto_ativo = false;
    const uint32_t agora_ms = millis();

    if ((int32_t)(agora_ms - prox_cursor_ms) >= 0) {
        prox_cursor_ms = agora_ms + cfg::CURSOR_PERIODO_MS;
        atualiza_cursor();
    }

    if (g_daq_ativa && (int32_t)(agora_ms - prox_daq_ms) >= 0) {
        // Agenda pelo instante anterior (sem acumular atraso): 20 Hz medios
        prox_daq_ms = ((int32_t)(agora_ms - prox_daq_ms) > (int32_t)cfg::DAQ_PERIODO_MS)
                          ? agora_ms + cfg::DAQ_PERIODO_MS
                          : prox_daq_ms + cfg::DAQ_PERIODO_MS;
        imprime_daq();
    }

    // Geracao do OP: as falhas tem prioridade sobre a planta
    if (g_falha_aberto) {
        if (!aberto_ativo) {
            g_tim_op->pause();
            digitalWrite(cfg::PIN_OP_OUT, LOW);
            aberto_ativo = true;
            trava_alta_ativa = false;
            f_aplicada_hz = -1.0f;
        }
    } else if (g_falha_trava_baixo) {
        if (!trava_alta_ativa) {
            para_op_alto();
            trava_alta_ativa = true;
            aberto_ativo = false;
            f_aplicada_hz = -1.0f;
        }
    } else {
        aberto_ativo = trava_alta_ativa = false;
        const float f = g_f_desejada_hz;
        const bool parar = f < cfg::F_OP_MIN_HZ;
        // Partir do repouso aplica na hora; em marcha, so a cada OP_ATUALIZA_MS
        // e se a frequencia andou pelo menos OP_ATUALIZA_DELTA_HZ (a rampa dura
        // segundos: reconfigurar a cada tick de 1 ms nao adiciona nada).
        const bool partir = !parar && (f_aplicada_hz < cfg::F_OP_MIN_HZ);
        const bool mudou = fabsf(f - f_aplicada_hz) > cfg::OP_ATUALIZA_DELTA_HZ;
        const bool pode_agora =
            partir || (int32_t)(agora_ms - ultima_op_ms) >= (int32_t)cfg::OP_ATUALIZA_MS;
        if (parar ? (f_aplicada_hz >= cfg::F_OP_MIN_HZ) : (mudou && pode_agora)) {
            aplica_f_op(f);
            f_aplicada_hz = f;
            ultima_op_ms = agora_ms;
        }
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
