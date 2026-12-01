// Testes da Tabela 11 (códigos de LED do CMD) e dos padrões dos LEDs.
#include <unity.h>

#include "padroes_led.h"

using namespace logica;
using P = PadraoLed;

static void confere(uint8_t codigo, P verde, P amarelo, P vermelho) {
    const PadroesLeds p = leds_do_codigo(codigo);
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(verde), static_cast<int>(p.verde), "verde");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(amarelo), static_cast<int>(p.amarelo), "amarelo");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(vermelho), static_cast<int>(p.vermelho), "vermelho");
}

// ---------- Tabela 11: os 16 códigos ----------
static void test_codigo_0_tudo_apagado() { confere(0, P::APAGADO, P::APAGADO, P::APAGADO); }
static void test_codigo_1_verde_fixo() { confere(1, P::FIXO, P::APAGADO, P::APAGADO); }
static void test_codigo_2_amarelo_1hz() { confere(2, P::APAGADO, P::PISCA_1HZ, P::APAGADO); }
static void test_codigo_3_verde_alterna_com_amarelo_2hz() { confere(3, P::ALT_2HZ_A, P::ALT_2HZ_B, P::APAGADO); }
static void test_codigo_4_amarelo_fixo_vermelho_2hz() { confere(4, P::APAGADO, P::FIXO, P::PISCA_2HZ); }
static void test_codigo_5_amarelo_2hz_vermelho_fixo() { confere(5, P::APAGADO, P::PISCA_2HZ, P::FIXO); }
static void test_codigo_6_verde_0_5hz_amarelo_fixo() { confere(6, P::PISCA_0_5HZ, P::FIXO, P::APAGADO); }
static void test_codigo_7_amarelo_alterna_com_vermelho_1hz() { confere(7, P::APAGADO, P::ALT_1HZ_A, P::ALT_1HZ_B); }
static void test_codigo_8_vermelho_fixo() { confere(8, P::APAGADO, P::APAGADO, P::FIXO); }
static void test_codigo_9_verde_0_2hz() { confere(9, P::PISCA_0_2HZ, P::APAGADO, P::APAGADO); }
static void test_codigo_10_tres_leds_4hz() { confere(10, P::PISCA_4HZ, P::PISCA_4HZ, P::PISCA_4HZ); }

static void test_codigos_11_a_15_apagam_tudo() {
    for (uint8_t c = 11; c <= 15; c++) confere(c, P::APAGADO, P::APAGADO, P::APAGADO);
}

static void test_codigos_fora_da_faixa_apagam_tudo() {
    confere(16, P::APAGADO, P::APAGADO, P::APAGADO);
    confere(0xFF, P::APAGADO, P::APAGADO, P::APAGADO);
}

static void test_todos_os_16_codigos_tem_uma_resposta() {
    // 16 códigos: 11 definidos (0 a 10) e 5 apagados (11 a 15). Nenhum padrão fora do enum.
    int apagados = 0;
    for (uint8_t c = 0; c < LED_CODIGOS; c++) {
        const PadroesLeds p = leds_do_codigo(c);
        TEST_ASSERT_TRUE(static_cast<int>(p.verde) <= 10 && static_cast<int>(p.amarelo) <= 10 &&
                         static_cast<int>(p.vermelho) <= 10);
        if (p.verde == P::APAGADO && p.amarelo == P::APAGADO && p.vermelho == P::APAGADO) apagados++;
    }
    TEST_ASSERT_EQUAL(6, apagados);  // código 0 e os códigos 11 a 15
}

// ---------- Padrões no tempo ----------
static void test_fixo_e_apagado() {
    TEST_ASSERT_FALSE(led_aceso(P::APAGADO, 0));
    TEST_ASSERT_FALSE(led_aceso(P::APAGADO, 123456));
    TEST_ASSERT_TRUE(led_aceso(P::FIXO, 0));
    TEST_ASSERT_TRUE(led_aceso(P::FIXO, 987654));
}

static void test_pisca_1hz_2hz_4hz() {
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_1HZ, 0));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_1HZ, 499));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_1HZ, 500));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_1HZ, 1000));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_2HZ, 250));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_2HZ, 500));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_4HZ, 125));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_4HZ, 250));
}

static void test_pisca_0_5hz_periodo_de_2s() {
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_5HZ, 0));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_5HZ, 999));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_0_5HZ, 1000));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_0_5HZ, 1999));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_5HZ, 2000));
}

static void test_pisca_0_2hz_periodo_de_5s() {
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_2HZ, 0));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_2HZ, 2499));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_0_2HZ, 2500));
    TEST_ASSERT_FALSE(led_aceso(P::PISCA_0_2HZ, 4999));
    TEST_ASSERT_TRUE(led_aceso(P::PISCA_0_2HZ, 5000));
}

static void test_periodos_medidos_por_contagem_de_bordas() {
    // Conta as subidas em 10 s: 0,5 Hz -> 5, 0,2 Hz -> 2, 1 Hz -> 10, 2 Hz -> 20, 4 Hz -> 40
    struct Caso { P p; int subidas; };
    const Caso casos[] = {{P::PISCA_0_5HZ, 5}, {P::PISCA_0_2HZ, 2}, {P::PISCA_1HZ, 10}, {P::PISCA_2HZ, 20}, {P::PISCA_4HZ, 40}};
    for (const Caso& c : casos) {
        int subidas = 0;
        bool antes = led_aceso(c.p, 0);
        for (uint32_t t = 1; t < 10000; t++) {
            const bool agora = led_aceso(c.p, t);
            if (agora && !antes) subidas++;
            antes = agora;
        }
        TEST_ASSERT_EQUAL(c.subidas - 1, subidas);  // a subida de t = 0 não é contada
    }
}

static void test_alternancia_e_sempre_em_fase_oposta() {
    for (uint32_t t = 0; t < 10000; t++) {
        TEST_ASSERT_NOT_EQUAL(led_aceso(P::ALT_1HZ_A, t), led_aceso(P::ALT_1HZ_B, t));
        TEST_ASSERT_NOT_EQUAL(led_aceso(P::ALT_2HZ_A, t), led_aceso(P::ALT_2HZ_B, t));
    }
}

static void test_alternancia_tem_a_mesma_frequencia_do_pisca() {
    for (uint32_t t = 0; t < 4000; t++) {
        TEST_ASSERT_EQUAL(led_aceso(P::PISCA_1HZ, t), led_aceso(P::ALT_1HZ_A, t));
        TEST_ASSERT_EQUAL(led_aceso(P::PISCA_2HZ, t), led_aceso(P::ALT_2HZ_A, t));
    }
}

static void test_codigo_3_e_7_alternam_de_verdade() {
    const PadroesLeds c3 = leds_do_codigo(3);
    const PadroesLeds c7 = leds_do_codigo(7);
    for (uint32_t t = 0; t < 4000; t += 10) {
        // Código 3: exatamente um entre verde e amarelo aceso; vermelho sempre apagado
        TEST_ASSERT_NOT_EQUAL(led_aceso(c3.verde, t), led_aceso(c3.amarelo, t));
        TEST_ASSERT_FALSE(led_aceso(c3.vermelho, t));
        // Código 7: exatamente um entre amarelo e vermelho aceso; verde sempre apagado
        TEST_ASSERT_NOT_EQUAL(led_aceso(c7.amarelo, t), led_aceso(c7.vermelho, t));
        TEST_ASSERT_FALSE(led_aceso(c7.verde, t));
    }
}

static void test_codigo_10_tres_leds_juntos() {
    const PadroesLeds c = leds_do_codigo(10);
    for (uint32_t t = 0; t < 2000; t += 5) {
        TEST_ASSERT_EQUAL(led_aceso(c.verde, t), led_aceso(c.amarelo, t));
        TEST_ASSERT_EQUAL(led_aceso(c.amarelo, t), led_aceso(c.vermelho, t));
    }
}

void roda_testes_leds() {
    RUN_TEST(test_codigo_0_tudo_apagado);
    RUN_TEST(test_codigo_1_verde_fixo);
    RUN_TEST(test_codigo_2_amarelo_1hz);
    RUN_TEST(test_codigo_3_verde_alterna_com_amarelo_2hz);
    RUN_TEST(test_codigo_4_amarelo_fixo_vermelho_2hz);
    RUN_TEST(test_codigo_5_amarelo_2hz_vermelho_fixo);
    RUN_TEST(test_codigo_6_verde_0_5hz_amarelo_fixo);
    RUN_TEST(test_codigo_7_amarelo_alterna_com_vermelho_1hz);
    RUN_TEST(test_codigo_8_vermelho_fixo);
    RUN_TEST(test_codigo_9_verde_0_2hz);
    RUN_TEST(test_codigo_10_tres_leds_4hz);
    RUN_TEST(test_codigos_11_a_15_apagam_tudo);
    RUN_TEST(test_codigos_fora_da_faixa_apagam_tudo);
    RUN_TEST(test_todos_os_16_codigos_tem_uma_resposta);
    RUN_TEST(test_fixo_e_apagado);
    RUN_TEST(test_pisca_1hz_2hz_4hz);
    RUN_TEST(test_pisca_0_5hz_periodo_de_2s);
    RUN_TEST(test_pisca_0_2hz_periodo_de_5s);
    RUN_TEST(test_periodos_medidos_por_contagem_de_bordas);
    RUN_TEST(test_alternancia_e_sempre_em_fase_oposta);
    RUN_TEST(test_alternancia_tem_a_mesma_frequencia_do_pisca);
    RUN_TEST(test_codigo_3_e_7_alternam_de_verdade);
    RUN_TEST(test_codigo_10_tres_leds_juntos);
}
