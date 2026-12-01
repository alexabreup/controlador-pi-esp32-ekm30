// Testes unitários da lógica pura (env:native).
#include <unity.h>

#include "logica.h"

using namespace logica;

void setUp() {}
void tearDown() {}

// ---------- Mapa nível -> duty ----------
void test_nivel_zero_e_invalido_dao_zero() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, nivel_para_duty(0, 20, 35, 60, 95));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, nivel_para_duty(3, 20, 35, 60, 95));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, nivel_para_duty(-1, 20, 35, 60, 95));
}

void test_nivel_1_e_2_usam_calibracao() {
    TEST_ASSERT_EQUAL_FLOAT(20.0f, nivel_para_duty(1, 20, 35, 60, 95));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, nivel_para_duty(2, 20, 35, 60, 95));
}

void test_nivel_respeita_duty_max_e_teto() {
    TEST_ASSERT_EQUAL_FLOAT(30.0f, nivel_para_duty(2, 20, 50, 30, 95));   // duty_max
    TEST_ASSERT_EQUAL_FLOAT(95.0f, nivel_para_duty(2, 20, 99, 100, 95));  // teto absoluto
}

void test_limita_duty() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limita_duty(-5, 60, 95));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, limita_duty(80, 60, 95));
    TEST_ASSERT_EQUAL_FLOAT(95.0f, limita_duty(99, 200, 95));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limita_duty(10, -3, 95));
}

void test_quantiza_meio_por_cento() {
    TEST_ASSERT_EQUAL_FLOAT(20.5f, quantiza(20.4f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, quantiza(20.2f, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(12.3f, quantiza(12.3f, 0.0f));
}

void test_duty_para_contagem_12_bits() {
    TEST_ASSERT_EQUAL_UINT32(0, duty_para_contagem(0, 12));
    TEST_ASSERT_EQUAL_UINT32(4095, duty_para_contagem(100, 12));
    TEST_ASSERT_EQUAL_UINT32(2048, duty_para_contagem(50, 12));
    TEST_ASSERT_EQUAL_UINT32(0, duty_para_contagem(-4, 12));
}

void test_tensao_cursor() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, tensao_cursor(0, 4.9f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.225f, tensao_cursor(25, 4.9f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.45f, tensao_cursor(50, 4.9f));
}

// ---------- Rampa ----------
void test_rampa_sobe_limitada() {
    // 10 %/s, 20 ms -> 0,2 %
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.2f, rampa(0, 50, 0.02f, 10));
    // 1 s -> 10 %
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 10.0f, rampa(0, 50, 1.0f, 10));
}

void test_rampa_nao_ultrapassa_alvo() {
    TEST_ASSERT_EQUAL_FLOAT(20.0f, rampa(19.9f, 20, 1.0f, 10));
}

void test_rampa_desce_imediato() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rampa(35, 0, 0.02f, 10));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, rampa(35, 10, 0.02f, 10));
}

void test_rampa_de_0_a_35_leva_3_5_s() {
    float d = 0;
    int passos = 0;
    while (d < 35.0f && passos < 1000) {
        d = rampa(d, 35, 0.02f, 10);
        passos++;
    }
    TEST_ASSERT_INT_WITHIN(2, 175, passos);  // 3,5 s / 20 ms
}

// ---------- Rotação ----------
void test_rpm_ppr_1() {
    float hz = pulsos_para_hz(27, 0.25f);  // 27 pulsos em 250 ms
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 108.0f, hz);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6480.0f, hz_para_rpm(hz, 1));
}

void test_rpm_ppr_maior() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3240.0f, hz_para_rpm(108.0f, 2));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 810.0f, hz_para_rpm(108.0f, 8));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, hz_para_rpm(100.0f, 0));
}

void test_periodo() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10000.0f, hz_para_periodo_us(100.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, hz_para_periodo_us(0.0f));
}

void test_media_movel_4_janelas() {
    MediaMovel<4> m;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, m.adiciona(100));  // só 1 amostra
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 150.0f, m.adiciona(200));
    m.adiciona(300);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 250.0f, m.adiciona(400));
    // a janela desliza: sai o 100, entra 0 -> (200+300+400+0)/4
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 225.0f, m.adiciona(0));
    m.zera();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.media());
}

void test_media_movel_decai_a_zero() {
    MediaMovel<4> m;
    for (int i = 0; i < 4; i++) m.adiciona(100);
    for (int i = 0; i < 4; i++) m.adiciona(0);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.media());
}

// ---------- Falha: sem rotação ----------
void test_sem_rotacao_dispara_em_3s() {
    DetectorSemRotacao d;
    bool falha = false;
    for (int i = 0; i < 149; i++) falha = sem_rotacao(d, 20, 10, 0, true, 20, 3000);
    TEST_ASSERT_FALSE(falha);  // 2,98 s
    falha = sem_rotacao(d, 20, 10, 0, true, 20, 3000);
    TEST_ASSERT_TRUE(falha);   // 3,00 s
}

void test_sem_rotacao_zera_com_rpm_ou_duty_baixo_ou_rele_aberto() {
    DetectorSemRotacao d;
    sem_rotacao(d, 20, 10, 0, true, 2000, 3000);
    TEST_ASSERT_EQUAL_UINT32(2000, d.acum_ms);
    sem_rotacao(d, 20, 10, 500, true, 20, 3000);  // girando
    TEST_ASSERT_EQUAL_UINT32(0, d.acum_ms);
    sem_rotacao(d, 20, 10, 0, true, 2000, 3000);
    sem_rotacao(d, 10, 10, 0, true, 20, 3000);    // duty não é > 10 %
    TEST_ASSERT_EQUAL_UINT32(0, d.acum_ms);
    sem_rotacao(d, 20, 10, 0, true, 2000, 3000);
    sem_rotacao(d, 20, 10, 0, false, 20, 3000);   // relé aberto
    TEST_ASSERT_EQUAL_UINT32(0, d.acum_ms);
}

// ---------- Falha: sobre-rotação ----------
void test_sobre_rotacao() {
    TEST_ASSERT_FALSE(sobre_rotacao(7000, 7000));
    TEST_ASSERT_TRUE(sobre_rotacao(7000.5f, 7000));
    TEST_ASSERT_FALSE(sobre_rotacao(0, 7000));
}

// ---------- Regime 10 / 20 min ----------
void test_regime_dispara_aos_10_min_e_bloqueia_20() {
    Regime r;
    const uint32_t max = 600000, bloq = 1200000;
    bool estourou = false;
    for (uint32_t t = 0; t < max - 1000; t += 1000) estourou |= regime_passo(r, true, 1000, max, bloq);
    TEST_ASSERT_FALSE(estourou);
    TEST_ASSERT_EQUAL_UINT32(0, r.bloqueio_ms);
    TEST_ASSERT_TRUE(regime_passo(r, true, 1000, max, bloq));
    TEST_ASSERT_EQUAL_UINT32(bloq, r.bloqueio_ms);
    TEST_ASSERT_EQUAL_UINT32(0, r.ligado_ms);
}

void test_regime_bloqueio_decresce_e_libera() {
    Regime r;
    r.bloqueio_ms = 1500;
    regime_passo(r, false, 1000, 600000, 1200000);
    TEST_ASSERT_EQUAL_UINT32(500, r.bloqueio_ms);
    regime_passo(r, false, 1000, 600000, 1200000);
    TEST_ASSERT_EQUAL_UINT32(0, r.bloqueio_ms);
}

void test_regime_so_conta_com_motor_ligado() {
    Regime r;
    regime_passo(r, false, 5000, 600000, 1200000);
    TEST_ASSERT_EQUAL_UINT32(0, r.ligado_ms);
    regime_passo(r, true, 5000, 600000, 1200000);
    TEST_ASSERT_EQUAL_UINT32(5000, r.ligado_ms);
}

// ---------- Homem-morto ----------
void test_heartbeat_expira_em_2s() {
    TEST_ASSERT_FALSE(heartbeat_expirou(1999, 0, 2000));
    TEST_ASSERT_TRUE(heartbeat_expirou(2000, 0, 2000));
    TEST_ASSERT_FALSE(heartbeat_expirou(5400, 5000, 2000));
}

void test_heartbeat_overflow_de_millis() {
    // último heartbeat pouco antes do estouro de 32 bits
    TEST_ASSERT_FALSE(heartbeat_expirou(500, 0xFFFFFF00u, 2000));
    TEST_ASSERT_TRUE(heartbeat_expirou(2000, 0xFFFFFF00u, 2000));
}

// ---------- LEDs ----------
void test_pisca() {
    TEST_ASSERT_FALSE(pisca(0, 0));
    TEST_ASSERT_TRUE(pisca(0, 1));
    TEST_ASSERT_TRUE(pisca(499, 1));
    TEST_ASSERT_FALSE(pisca(500, 1));
    TEST_ASSERT_TRUE(pisca(1000, 1));
    TEST_ASSERT_FALSE(pisca(250, 2));
    TEST_ASSERT_FALSE(pisca(125, 4));
    TEST_ASSERT_TRUE(pisca(250, 4));
}

// Grupos de testes em outros arquivos da mesma suíte
void roda_testes_protocolo();
void roda_testes_captura();
void roda_testes_pi();
void roda_testes_determinismo();
void roda_testes_bomba();
void roda_testes_tempo_real();
void roda_testes_leds();
void roda_testes_velocidades();

int main(int, char**) {
    UNITY_BEGIN();
    roda_testes_bomba();
    roda_testes_tempo_real();
    roda_testes_leds();
    roda_testes_protocolo();
    roda_testes_captura();
    roda_testes_pi();
    roda_testes_determinismo();
    roda_testes_velocidades();
    RUN_TEST(test_nivel_zero_e_invalido_dao_zero);
    RUN_TEST(test_nivel_1_e_2_usam_calibracao);
    RUN_TEST(test_nivel_respeita_duty_max_e_teto);
    RUN_TEST(test_limita_duty);
    RUN_TEST(test_quantiza_meio_por_cento);
    RUN_TEST(test_duty_para_contagem_12_bits);
    RUN_TEST(test_tensao_cursor);
    RUN_TEST(test_rampa_sobe_limitada);
    RUN_TEST(test_rampa_nao_ultrapassa_alvo);
    RUN_TEST(test_rampa_desce_imediato);
    RUN_TEST(test_rampa_de_0_a_35_leva_3_5_s);
    RUN_TEST(test_rpm_ppr_1);
    RUN_TEST(test_rpm_ppr_maior);
    RUN_TEST(test_periodo);
    RUN_TEST(test_media_movel_4_janelas);
    RUN_TEST(test_media_movel_decai_a_zero);
    RUN_TEST(test_sem_rotacao_dispara_em_3s);
    RUN_TEST(test_sem_rotacao_zera_com_rpm_ou_duty_baixo_ou_rele_aberto);
    RUN_TEST(test_sobre_rotacao);
    RUN_TEST(test_regime_dispara_aos_10_min_e_bloqueia_20);
    RUN_TEST(test_regime_bloqueio_decresce_e_libera);
    RUN_TEST(test_regime_so_conta_com_motor_ligado);
    RUN_TEST(test_heartbeat_expira_em_2s);
    RUN_TEST(test_heartbeat_overflow_de_millis);
    RUN_TEST(test_pisca);
    return UNITY_END();
}
