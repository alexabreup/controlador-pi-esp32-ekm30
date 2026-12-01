// Testes da captura de período e do filtro de rotação.
#include <unity.h>

#include "captura.h"

using namespace logica;

constexpr uint32_t MIN_PCT = 30;
constexpr uint32_t LACUNA = 40000000;  // 500 ms a 80 MHz
constexpr uint32_t CLK = 80000000;

// Alimenta bordas com período fixo a partir de ts0; devolve o último ts.
static uint32_t bordas_fixas(CapturaPeriodo& c, uint32_t ts0, uint32_t periodo, int n) {
    uint32_t ts = ts0;
    for (int i = 0; i < n; i++) {
        c.borda(ts, MIN_PCT, LACUNA);
        ts += periodo;
    }
    return ts;
}

static void test_primeira_borda_nao_gera_periodo() {
    CapturaPeriodo c;
    TEST_ASSERT_FALSE(c.borda(1000, MIN_PCT, LACUNA));
    uint32_t b[CAPTURA_TAM];
    TEST_ASSERT_EQUAL(0, c.copia(b));
    TEST_ASSERT_TRUE(c.borda(1000 + 800000, MIN_PCT, LACUNA));
    TEST_ASSERT_EQUAL(1, c.copia(b));
    TEST_ASSERT_EQUAL_UINT32(800000, b[0]);
}

static void test_periodo_correto_no_estouro_do_contador() {
    CapturaPeriodo c;
    c.borda(0xFFFFFF00u, MIN_PCT, LACUNA);
    TEST_ASSERT_TRUE(c.borda(0x00000100u, MIN_PCT, LACUNA));  // 0x200 ticks depois
    uint32_t b[CAPTURA_TAM];
    c.copia(b);
    TEST_ASSERT_EQUAL_UINT32(0x200, b[0]);
}

static void test_buffer_circular_de_8_mantem_ordem() {
    CapturaPeriodo c;
    uint32_t ts = 0;
    c.borda(ts, MIN_PCT, LACUNA);
    // 12 períodos crescentes 1000000, 1010000, ... (aumento de 1 %: aceitos)
    for (int i = 0; i < 12; i++) {
        ts += 1000000 + 10000 * i;
        TEST_ASSERT_TRUE(c.borda(ts, MIN_PCT, LACUNA));
    }
    uint32_t b[CAPTURA_TAM];
    TEST_ASSERT_EQUAL(8, c.copia(b));
    for (int i = 0; i < 8; i++) TEST_ASSERT_EQUAL_UINT32(1000000 + 10000 * (4 + i), b[i]);
}

static void test_rejeita_ruido_menor_que_30_por_cento() {
    CapturaPeriodo c;
    uint32_t ts = bordas_fixas(c, 0, 800000, 5);  // 5 bordas, 4 períodos de 800000
    // borda espúria 100000 ticks (12 %) depois da última válida
    const uint32_t ultima_valida = ts - 800000;
    TEST_ASSERT_FALSE(c.borda(ultima_valida + 100000, MIN_PCT, LACUNA));
    TEST_ASSERT_EQUAL_UINT32(1, c.rejeitadas());
    // a borda verdadeira seguinte ainda mede o período inteiro (referência preservada)
    TEST_ASSERT_TRUE(c.borda(ultima_valida + 800000, MIN_PCT, LACUNA));
    uint32_t b[CAPTURA_TAM];
    const size_t n = c.copia(b);
    TEST_ASSERT_EQUAL_UINT32(800000, b[n - 1]);
}

static void test_aceita_periodo_exatamente_no_limite() {
    CapturaPeriodo c;
    bordas_fixas(c, 0, 1000000, 3);       // último período 1000000, última borda em 2000000
    TEST_ASSERT_TRUE(c.borda(2000000 + 300000, MIN_PCT, LACUNA));  // 30 % exato é aceito
}

static void test_lacuna_longa_reinicia_o_historico() {
    CapturaPeriodo c;
    bordas_fixas(c, 0, 800000, 6);
    TEST_ASSERT_FALSE(c.borda(500000000u, MIN_PCT, LACUNA));  // parou e voltou
    uint32_t b[CAPTURA_TAM];
    TEST_ASSERT_EQUAL(0, c.copia(b));
    // Depois da lacuna, o rpm baixo antigo não rejeita a nova velocidade alta
    TEST_ASSERT_TRUE(c.borda(500000000u + 700000u, MIN_PCT, LACUNA));
    TEST_ASSERT_TRUE(c.borda(500000000u + 1400000u, MIN_PCT, LACUNA));
}

static void test_mediana3() {
    TEST_ASSERT_EQUAL_FLOAT(2, mediana3(1, 2, 3));
    TEST_ASSERT_EQUAL_FLOAT(2, mediana3(3, 1, 2));
    TEST_ASSERT_EQUAL_FLOAT(5, mediana3(5, 5, 9));
    TEST_ASSERT_EQUAL_FLOAT(7, mediana3(100, 7, 1));
}

static void test_filtro_constante() {
    const uint32_t a[8] = {800000, 800000, 800000, 800000, 800000, 800000, 800000, 800000};
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 800000.0f, periodo_filtrado(a, 8));
}

static void test_filtro_poucas_amostras() {
    const uint32_t a[2] = {100, 300};
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, periodo_filtrado(a, 2));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, periodo_filtrado(a, 0));
    const uint32_t b[3] = {100, 5000, 200};  // uma única janela: mediana = 200
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, periodo_filtrado(b, 3));
}

static void test_filtro_remove_pico_isolado() {
    // Um período anômalo (borda perdida: dobro) no meio de períodos de 1000
    const uint32_t a[8] = {1000, 1000, 1000, 2000, 1000, 1000, 1000, 1000};
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000.0f, periodo_filtrado(a, 8));
}

static void test_filtro_media_das_4_ultimas_medianas() {
    // Rampa 1000..8000: a mediana de cada janela de 3 é o valor do meio
    const uint32_t a[8] = {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000};
    // janelas terminando em 8000, 7000, 6000, 5000: medianas 7000, 6000, 5000, 4000 -> 5500
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5500.0f, periodo_filtrado(a, 8));
}

static void test_rpm_de_periodo() {
    // 110 Hz = 6600 rpm com PPR 1: período 80e6/110 ticks
    const float ticks = 80000000.0f / 110.0f;
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 6600.0f, rpm_de_periodo(ticks, 80000000.0f, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 3300.0f, rpm_de_periodo(ticks, 80000000.0f, 2.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rpm_de_periodo(0.0f, 80000000.0f, 1.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rpm_de_periodo(ticks, 80000000.0f, 0.0f));
}

static void test_rotacao_valida() {
    TEST_ASSERT_TRUE(rotacao_valida(1000000, 800000, 500000, 3));
    TEST_ASSERT_FALSE(rotacao_valida(1300000, 800000, 500000, 3));  // 500 ms sem borda
    TEST_ASSERT_FALSE(rotacao_valida(1000000, 900000, 500000, 0));  // sem períodos
    TEST_ASSERT_TRUE(rotacao_valida(100, 0xFFFFFF00u, 500000, 1));  // overflow de us
}

static void test_pipeline_rpm_com_ruido() {
    // 5000 rpm, PPR 1: 83,33 Hz -> período 960000 ticks. Ruído a cada 3ª borda.
    CapturaPeriodo c;
    uint32_t ts = 0;
    c.borda(ts, MIN_PCT, LACUNA);
    for (int i = 0; i < 20; i++) {
        if (i % 3 == 2) c.borda(ts + 50000, MIN_PCT, LACUNA);  // espúria
        ts += 960000;
        c.borda(ts, MIN_PCT, LACUNA);
    }
    uint32_t b[CAPTURA_TAM];
    const size_t n = c.copia(b);
    const float rpm = rpm_de_periodo(periodo_filtrado(b, n), static_cast<float>(CLK), 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 5000.0f, rpm);
    TEST_ASSERT_TRUE(c.rejeitadas() >= 6);
}

void roda_testes_captura() {
    RUN_TEST(test_primeira_borda_nao_gera_periodo);
    RUN_TEST(test_periodo_correto_no_estouro_do_contador);
    RUN_TEST(test_buffer_circular_de_8_mantem_ordem);
    RUN_TEST(test_rejeita_ruido_menor_que_30_por_cento);
    RUN_TEST(test_aceita_periodo_exatamente_no_limite);
    RUN_TEST(test_lacuna_longa_reinicia_o_historico);
    RUN_TEST(test_mediana3);
    RUN_TEST(test_filtro_constante);
    RUN_TEST(test_filtro_poucas_amostras);
    RUN_TEST(test_filtro_remove_pico_isolado);
    RUN_TEST(test_filtro_media_das_4_ultimas_medianas);
    RUN_TEST(test_rpm_de_periodo);
    RUN_TEST(test_rotacao_valida);
    RUN_TEST(test_pipeline_rpm_com_ruido);
}
