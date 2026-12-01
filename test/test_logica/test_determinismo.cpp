// Testes das regras de falha novas, RMS e estatísticas de determinismo.
#include <math.h>
#include <unity.h>

#include "determinismo.h"

using namespace logica;

constexpr uint32_t NOM = 20000, P_EXEC = 20000, P_ATRASO = 2000, JANELA = 500;

static void test_sobre_corrente() {
    TEST_ASSERT_FALSE(sobre_corrente(5000, 5000));
    TEST_ASSERT_TRUE(sobre_corrente(5001, 5000));
    TEST_ASSERT_FALSE(sobre_corrente(0, 5000));
}

static void test_prazos_em_sequencia_dispara_no_quinto() {
    uint8_t c = 0;
    bool f = false;
    for (int i = 0; i < 4; i++) f = prazos_em_sequencia(c, true, 5);
    TEST_ASSERT_FALSE(f);
    TEST_ASSERT_TRUE(prazos_em_sequencia(c, true, 5));
}

static void test_prazos_em_sequencia_zera_com_ciclo_bom() {
    uint8_t c = 0;
    for (int i = 0; i < 4; i++) prazos_em_sequencia(c, true, 5);
    TEST_ASSERT_FALSE(prazos_em_sequencia(c, false, 5));  // ciclo bom zera
    TEST_ASSERT_EQUAL_UINT8(0, c);
    for (int i = 0; i < 4; i++) TEST_ASSERT_FALSE(prazos_em_sequencia(c, true, 5));
}

static void test_prazos_contador_nao_estoura() {
    uint8_t c = 0;
    for (int i = 0; i < 1000; i++) prazos_em_sequencia(c, true, 5);
    TEST_ASSERT_EQUAL_UINT8(255, c);
}

static void test_comunicacao_150ms() {
    TEST_ASSERT_FALSE(comunicacao_expirou(1150, 1000, 150));  // exatamente 150 ms: ainda ok
    TEST_ASSERT_TRUE(comunicacao_expirou(1151, 1000, 150));
    TEST_ASSERT_FALSE(comunicacao_expirou(1050, 1000, 150));
    // estouro de millis
    TEST_ASSERT_FALSE(comunicacao_expirou(100, 0xFFFFFFF0u, 150));
    TEST_ASSERT_TRUE(comunicacao_expirou(200, 0xFFFFFFF0u, 150));
}

static void test_rms_remove_media_dc() {
    // Senoide de amplitude 500 contagens sobre DC de 2048: RMS = 500/sqrt(2)
    uint16_t a[200];
    for (int i = 0; i < 200; i++) {
        // 2 kHz amostrando 60 Hz: 200 amostras = 6 ciclos exatos
        a[i] = static_cast<uint16_t>(lroundf(2048.0f + 500.0f * sinf(2.0f * 3.14159265f * 6.0f * i / 200.0f)));
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 500.0f / sqrtf(2.0f), rms_sem_media(a, 200));
}

static void test_rms_constante_e_vazio() {
    uint16_t a[10] = {2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048};
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, rms_sem_media(a, 10));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rms_sem_media(a, 0));
}

static void test_corrente_rms_a() {
    // 100 contagens RMS de 4095 a 3,3 V: 0,0806 V; x 10 A/V = 0,806 A
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.806f, corrente_rms_a(100.0f, 3.3f, 4095.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, corrente_rms_a(100.0f, 3.3f, 0.0f, 10.0f));
}

static void test_classe_do_histograma() {
    TEST_ASSERT_EQUAL(0, Determinismo::classe(-1000, -1000, 50));
    TEST_ASSERT_EQUAL(0, Determinismo::classe(-5000, -1000, 50));  // satura embaixo
    TEST_ASSERT_EQUAL(20, Determinismo::classe(0, -1000, 50));     // 0 us = classe 20
    TEST_ASSERT_EQUAL(21, Determinismo::classe(50, -1000, 50));
    TEST_ASSERT_EQUAL(63, Determinismo::classe(99999, -1000, 50)); // satura no topo
    TEST_ASSERT_EQUAL(19, Determinismo::classe(-1, -1000, 50));
}

static void test_ciclos_perfeitos_sem_jitter() {
    Determinismo d;
    d.registra(0, 300, 0, NOM, P_EXEC, P_ATRASO, JANELA);  // 1º ciclo: sem período
    for (uint32_t i = 0; i < JANELA; i++) d.registra(NOM, 300, 0, NOM, P_EXEC, P_ATRASO, JANELA);
    TEST_ASSERT_TRUE(d.tem_janela());
    TEST_ASSERT_EQUAL_INT32(0, d.ultima().jitter_min_us);
    TEST_ASSERT_EQUAL_INT32(0, d.ultima().jitter_medio_us);
    TEST_ASSERT_EQUAL_INT32(0, d.ultima().jitter_max_us);
    TEST_ASSERT_EQUAL_UINT32(300, d.ultima().wcet_us);
    TEST_ASSERT_EQUAL_UINT32(0, d.ultima().prazos_perdidos);
}

static void test_jitter_min_medio_max() {
    Determinismo d;
    // 500 períodos: 250 de 19900 (-100) e 250 de 20300 (+300): média +100
    for (uint32_t i = 0; i < JANELA; i++) {
        d.registra(i % 2 ? 20300u : 19900u, 200, 0, NOM, P_EXEC, P_ATRASO, JANELA);
    }
    TEST_ASSERT_TRUE(d.tem_janela());
    TEST_ASSERT_EQUAL_INT32(-100, d.ultima().jitter_min_us);
    TEST_ASSERT_EQUAL_INT32(300, d.ultima().jitter_max_us);
    TEST_ASSERT_EQUAL_INT32(100, d.ultima().jitter_medio_us);
    TEST_ASSERT_EQUAL_UINT32(300, d.ultima().jitter_abs_max_us);
}

static void test_prazo_perdido_por_execucao_e_por_atraso() {
    Determinismo d;
    TEST_ASSERT_FALSE(d.registra(NOM, 20000, 2000, NOM, P_EXEC, P_ATRASO, JANELA));  // no limite: ok
    TEST_ASSERT_TRUE(d.registra(NOM, 20001, 0, NOM, P_EXEC, P_ATRASO, JANELA));      // execução
    TEST_ASSERT_TRUE(d.registra(NOM, 100, 2001, NOM, P_EXEC, P_ATRASO, JANELA));     // atraso
    TEST_ASSERT_EQUAL_UINT32(2, d.prazos_perdidos_total());
}

static void test_wcet_e_janelas_consecutivas() {
    Determinismo d;
    for (uint32_t i = 0; i < JANELA; i++) d.registra(NOM, i == 10 ? 900 : 100, 0, NOM, P_EXEC, P_ATRASO, JANELA);
    TEST_ASSERT_EQUAL_UINT32(900, d.ultima().wcet_us);
    // segunda janela sem o pico: o WCET da janela recomeça, o total guarda o máximo
    for (uint32_t i = 0; i < JANELA; i++) d.registra(NOM, 100, 0, NOM, P_EXEC, P_ATRASO, JANELA);
    TEST_ASSERT_EQUAL_UINT32(100, d.ultima().wcet_us);
    TEST_ASSERT_EQUAL_UINT32(900, d.wcet_total_us());
}

static void test_histograma_e_zera() {
    Determinismo d;
    d.registra(NOM + 120, 100, 0, NOM, P_EXEC, P_ATRASO, JANELA);  // +120 us: classe (120+1000)/50 = 22
    d.registra(NOM + 130, 100, 0, NOM, P_EXEC, P_ATRASO, JANELA);
    TEST_ASSERT_EQUAL_UINT32(2, d.histograma()[22]);
    d.zera();
    TEST_ASSERT_EQUAL_UINT32(0, d.histograma()[22]);
    TEST_ASSERT_EQUAL_UINT32(0, d.ciclos_total());
    TEST_ASSERT_FALSE(d.tem_janela());
}

void roda_testes_determinismo() {
    RUN_TEST(test_sobre_corrente);
    RUN_TEST(test_prazos_em_sequencia_dispara_no_quinto);
    RUN_TEST(test_prazos_em_sequencia_zera_com_ciclo_bom);
    RUN_TEST(test_prazos_contador_nao_estoura);
    RUN_TEST(test_comunicacao_150ms);
    RUN_TEST(test_rms_remove_media_dc);
    RUN_TEST(test_rms_constante_e_vazio);
    RUN_TEST(test_corrente_rms_a);
    RUN_TEST(test_classe_do_histograma);
    RUN_TEST(test_ciclos_perfeitos_sem_jitter);
    RUN_TEST(test_jitter_min_medio_max);
    RUN_TEST(test_prazo_perdido_por_execucao_e_por_atraso);
    RUN_TEST(test_wcet_e_janelas_consecutivas);
    RUN_TEST(test_histograma_e_zera);
}
