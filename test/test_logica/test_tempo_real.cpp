// Testes das mudanças T18 (timer de hardware), T19 (política de flash) e T20 (janela de RMS).
#include <math.h>
#include <unity.h>

#include "determinismo.h"
#include "logica.h"
#include "politica_flash.h"

using namespace logica;

// ---------- T18: alarme do timer de hardware ----------
static void test_alarme_20ms_com_apb_80mhz_e_divisor_80() {
    // 80 MHz / 80 = 1 MHz: 1 tick = 1 us, então 20 ms = 20000 ticks
    TEST_ASSERT_EQUAL_UINT64(20000, alarme_ticks(20000, 80000000UL, 80));
}

static void test_alarme_outros_periodos_e_divisores() {
    TEST_ASSERT_EQUAL_UINT64(8333, alarme_ticks(8333, 80000000UL, 80));
    TEST_ASSERT_EQUAL_UINT64(160000, alarme_ticks(20000, 80000000UL, 10));  // 8 MHz
    TEST_ASSERT_EQUAL_UINT64(0, alarme_ticks(20000, 80000000UL, 0));        // divisor inválido
}

// ---------- T19: política de escrita na flash ----------
// Estados na mesma ordem do firmware: 0 DESLIGADO, 1 PARTINDO, 2 OPERANDO, 3 CALIBRACAO, 4 FALHA, 5 EMERGENCIA
static bool libera(int estado, bool rele_fechado) {
    return pode_gravar_flash(estado == 0, rele_fechado);
}

static void test_grava_so_em_desligado_com_rele_aberto() {
    TEST_ASSERT_TRUE(libera(0, false));
    for (int e = 1; e <= 5; e++) {
        TEST_ASSERT_FALSE(libera(e, false));
        TEST_ASSERT_FALSE(libera(e, true));
    }
}

static void test_nao_grava_enquanto_o_rele_ainda_esta_fechado_no_desligamento() {
    // DESLIGADO, mas ainda nos 0,5 s antes de abrir o relé: a gravação continua bloqueada
    TEST_ASSERT_FALSE(libera(0, true));
}

static void test_pendencias_acumulam_e_nao_saem_bloqueadas() {
    Pendencias p;
    TEST_ASSERT_FALSE(p.ha());
    p.marca(0x01);
    p.marca(0x10);
    TEST_ASSERT_TRUE(p.ha());
    TEST_ASSERT_EQUAL_HEX32(0, p.retira(false));  // bloqueado: nada sai
    TEST_ASSERT_TRUE(p.ha());                     // e continua pendente
    TEST_ASSERT_EQUAL_HEX32(0x11, p.bits());
}

static void test_pendencias_gravam_ao_liberar_e_zeram() {
    Pendencias p;
    p.marca(0x01);
    p.marca(0x04);
    TEST_ASSERT_EQUAL_HEX32(0x05, p.retira(true));
    TEST_ASSERT_FALSE(p.ha());
    TEST_ASSERT_EQUAL_HEX32(0, p.retira(true));  // não grava duas vezes
}

static void test_pedido_com_motor_ligado_grava_so_quando_volta_a_desligado() {
    // Linha do tempo: (estado, relé fechado)
    struct Passo { int estado; bool rele; bool pede; };
    const Passo linha[] = {
        {0, false, false},  // desligado: nada pendente
        {1, false, false},  // partindo
        {1, true, false},   // relé fechou
        {2, true, true},    // operando: pedido de Kp (fica na RAM, pendente)
        {3, true, false},   // calibração
        {2, true, true},    // novo pedido (PPR)
        {4, false, false},  // falha: relé aberto, mas não é DESLIGADO
        {5, false, false},  // emergência
        {0, true, false},   // desligado, mas relé ainda fechado (desligamento ordenado)
        {0, false, false},  // desligado e relé aberto: aqui grava
        {0, false, false},
    };
    Pendencias p;
    int gravacoes = 0;
    int ciclo_da_gravacao = -1;
    uint32_t gravado = 0;
    for (int i = 0; i < static_cast<int>(sizeof(linha) / sizeof(linha[0])); i++) {
        if (linha[i].pede) p.marca(1u << i);
        const uint32_t bits = p.retira(libera(linha[i].estado, linha[i].rele));
        if (bits != 0) {
            gravacoes++;
            ciclo_da_gravacao = i;
            gravado = bits;
        }
    }
    TEST_ASSERT_EQUAL(1, gravacoes);              // uma única gravação
    TEST_ASSERT_EQUAL(9, ciclo_da_gravacao);      // só no primeiro DESLIGADO com relé aberto
    TEST_ASSERT_EQUAL_HEX32((1u << 3) | (1u << 5), gravado);  // com os dois pedidos acumulados
    TEST_ASSERT_FALSE(p.ha());
}

static void test_pedido_em_desligado_grava_na_hora() {
    Pendencias p;
    p.marca(0x02);
    TEST_ASSERT_EQUAL_HEX32(0x02, p.retira(libera(0, false)));
}

// ---------- T20: janela de RMS ajustada à taxa real do ADC ----------
constexpr float JANELA_S = 0.1f;   // 6 ciclos de 60 Hz
constexpr uint32_t N_MIN = 150, N_MAX = 250;
constexpr float AMPLITUDE = 500.0f;  // contagens
constexpr float DC = 2048.0f;        // 1,65 V

/** Senoide de 60 Hz com DC, amostrada a taxa_real e quantizada como o ADC; devolve o RMS medido. */
static float rms_de_senoide(float taxa_real_hz, uint32_t n) {
    uint16_t a[N_MAX];
    for (uint32_t i = 0; i < n; i++) {
        const float t = static_cast<float>(i) / taxa_real_hz;
        a[i] = static_cast<uint16_t>(lroundf(DC + AMPLITUDE * sinf(2.0f * 3.14159265f * 60.0f * t)));
    }
    return rms_sem_media(a, n);
}

static void test_n_por_janela_arredonda_e_limita() {
    TEST_ASSERT_EQUAL_UINT32(200, amostras_por_janela(2000.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(190, amostras_por_janela(1900.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(210, amostras_por_janela(2100.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(195, amostras_por_janela(1949.0f, JANELA_S, N_MIN, N_MAX));  // 194,9 -> 195
    TEST_ASSERT_EQUAL_UINT32(194, amostras_por_janela(1944.0f, JANELA_S, N_MIN, N_MAX));  // 194,4 -> 194
}

static void test_n_por_janela_limites_150_e_250() {
    TEST_ASSERT_EQUAL_UINT32(150, amostras_por_janela(1000.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(150, amostras_por_janela(1500.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(250, amostras_por_janela(2500.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(250, amostras_por_janela(9000.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_EQUAL_UINT32(150, amostras_por_janela(0.0f, JANELA_S, N_MIN, N_MAX));   // sem medida
    TEST_ASSERT_EQUAL_UINT32(150, amostras_por_janela(-5.0f, JANELA_S, N_MIN, N_MAX));
}

static void test_rms_a_1900hz_com_n_ajustado_erro_menor_que_1_por_cento() {
    const float esperado = AMPLITUDE / sqrtf(2.0f);
    const uint32_t n = amostras_por_janela(1900.0f, JANELA_S, N_MIN, N_MAX);
    TEST_ASSERT_EQUAL_UINT32(190, n);
    const float rms = rms_de_senoide(1900.0f, n);
    TEST_ASSERT_TRUE(fabsf(rms - esperado) / esperado < 0.01f);
}

static void test_rms_a_2100hz_com_n_ajustado_erro_menor_que_1_por_cento() {
    const float esperado = AMPLITUDE / sqrtf(2.0f);
    const uint32_t n = amostras_por_janela(2100.0f, JANELA_S, N_MIN, N_MAX);
    TEST_ASSERT_EQUAL_UINT32(210, n);
    const float rms = rms_de_senoide(2100.0f, n);
    TEST_ASSERT_TRUE(fabsf(rms - esperado) / esperado < 0.01f);
}

static void test_rms_com_taxa_medida_com_erro_de_3_por_cento_ainda_dentro_de_1_por_cento() {
    const float esperado = AMPLITUDE / sqrtf(2.0f);
    // A taxa real é 2100 Hz, mas a medição (granularidade do DMA) disse 2040 Hz: N = 204 em vez de 210
    const uint32_t n = amostras_por_janela(2040.0f, JANELA_S, N_MIN, N_MAX);
    const float rms = rms_de_senoide(2100.0f, n);
    TEST_ASSERT_TRUE(fabsf(rms - esperado) / esperado < 0.01f);
}

static void test_rms_nominal_2000hz() {
    const float esperado = AMPLITUDE / sqrtf(2.0f);
    const float rms = rms_de_senoide(2000.0f, amostras_por_janela(2000.0f, JANELA_S, N_MIN, N_MAX));
    TEST_ASSERT_TRUE(fabsf(rms - esperado) / esperado < 0.005f);
}

// ---------- T23: corrente vencida ----------
constexpr uint32_t VALIDADE_MS = 300;

static void test_corrente_sem_janela_e_invalida() {
    TEST_ASSERT_FALSE(corrente_valida(false, 1000, 0, VALIDADE_MS));
    TEST_ASSERT_FALSE(corrente_valida(false, 0, 0, VALIDADE_MS));
}

static void test_corrente_recente_e_valida() {
    TEST_ASSERT_TRUE(corrente_valida(true, 1000000, 1000000, VALIDADE_MS));           // acabou de fechar
    TEST_ASSERT_TRUE(corrente_valida(true, 1000000 + 100000, 1000000, VALIDADE_MS));  // 100 ms (nominal)
    TEST_ASSERT_TRUE(corrente_valida(true, 1000000 + 299999, 1000000, VALIDADE_MS));  // 299,999 ms
}

static void test_corrente_vence_aos_300ms() {
    TEST_ASSERT_FALSE(corrente_valida(true, 1000000 + 300000, 1000000, VALIDADE_MS));  // exatamente 300 ms
    TEST_ASSERT_FALSE(corrente_valida(true, 1000000 + 301000, 1000000, VALIDADE_MS));
    TEST_ASSERT_FALSE(corrente_valida(true, 1000000 + 5000000, 1000000, VALIDADE_MS));
}

static void test_corrente_validade_no_estouro_do_relogio_de_32_bits() {
    TEST_ASSERT_TRUE(corrente_valida(true, 0x00000100u, 0xFFFFFF00u, VALIDADE_MS));   // 512 us depois
    TEST_ASSERT_FALSE(corrente_valida(true, 0x00080000u, 0xFFFFFF00u, VALIDADE_MS));  // ~524 ms depois
}

static void test_corrente_volta_a_ser_valida_quando_uma_janela_nova_fecha() {
    uint32_t ultimo = 0;
    TEST_ASSERT_TRUE(corrente_valida(true, 100000, ultimo, VALIDADE_MS));
    TEST_ASSERT_FALSE(corrente_valida(true, 500000, ultimo, VALIDADE_MS));  // ADC parou
    ultimo = 520000;                                                         // nova janela fechou
    TEST_ASSERT_TRUE(corrente_valida(true, 560000, ultimo, VALIDADE_MS));
}

static void test_sobrecorrente_so_com_corrente_valida() {
    TEST_ASSERT_TRUE(sobre_corrente_valida(true, 6000, 5000));
    TEST_ASSERT_FALSE(sobre_corrente_valida(false, 6000, 5000));   // valor vencido: não dispara
    TEST_ASSERT_FALSE(sobre_corrente_valida(false, 0xFFFF, 5000));
    TEST_ASSERT_FALSE(sobre_corrente_valida(true, 5000, 5000));    // no limite não dispara
}

void roda_testes_tempo_real() {
    RUN_TEST(test_alarme_20ms_com_apb_80mhz_e_divisor_80);
    RUN_TEST(test_alarme_outros_periodos_e_divisores);
    RUN_TEST(test_grava_so_em_desligado_com_rele_aberto);
    RUN_TEST(test_nao_grava_enquanto_o_rele_ainda_esta_fechado_no_desligamento);
    RUN_TEST(test_pendencias_acumulam_e_nao_saem_bloqueadas);
    RUN_TEST(test_pendencias_gravam_ao_liberar_e_zeram);
    RUN_TEST(test_pedido_com_motor_ligado_grava_so_quando_volta_a_desligado);
    RUN_TEST(test_pedido_em_desligado_grava_na_hora);
    RUN_TEST(test_n_por_janela_arredonda_e_limita);
    RUN_TEST(test_n_por_janela_limites_150_e_250);
    RUN_TEST(test_rms_a_1900hz_com_n_ajustado_erro_menor_que_1_por_cento);
    RUN_TEST(test_rms_a_2100hz_com_n_ajustado_erro_menor_que_1_por_cento);
    RUN_TEST(test_rms_com_taxa_medida_com_erro_de_3_por_cento_ainda_dentro_de_1_por_cento);
    RUN_TEST(test_rms_nominal_2000hz);
    RUN_TEST(test_corrente_sem_janela_e_invalida);
    RUN_TEST(test_corrente_recente_e_valida);
    RUN_TEST(test_corrente_vence_aos_300ms);
    RUN_TEST(test_corrente_validade_no_estouro_do_relogio_de_32_bits);
    RUN_TEST(test_corrente_volta_a_ser_valida_quando_uma_janela_nova_fecha);
    RUN_TEST(test_sobrecorrente_so_com_corrente_valida);
}
