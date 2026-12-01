// Testes do mapeamento das 13 posições (12 velocidades + Pulse) e da carga pesada.
#include <unity.h>

#include "velocidades.h"

using namespace logica;

constexpr uint8_t N_VEL = 12;        // velocidades do seletor
constexpr float RPM_MAX_MOTOR = 6600.0f;  // rpm do motor EKM30 (manual p. 7)
constexpr float V_MIN = 20.0f;      // V no motor na velocidade 1
constexpr float V_MAX = 40.0f;      // V no motor na velocidade 12/Pulse
constexpr uint32_t RENOVA_MS = 200;  // renovação do Pulse
constexpr uint32_t MAX_MS = 5000;    // duração máxima do Pulse
constexpr uint32_t CICLO_MS = 20;    // período do controle

// ---------- rpm_da_velocidade ----------

static void test_rpm_zero_desligado() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, rpm_da_velocidade(0, RPM_MAX_MOTOR, N_VEL));
}

static void test_rpm_velocidade_1() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, RPM_MAX_MOTOR / 12.0f,
                              rpm_da_velocidade(1, RPM_MAX_MOTOR, N_VEL));
}

static void test_rpm_velocidade_12() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, RPM_MAX_MOTOR, rpm_da_velocidade(12, RPM_MAX_MOTOR, N_VEL));
}

static void test_rpm_pulse_13() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, RPM_MAX_MOTOR, rpm_da_velocidade(13, RPM_MAX_MOTOR, N_VEL));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, RPM_MAX_MOTOR, rpm_da_velocidade(14, RPM_MAX_MOTOR, N_VEL));
}

static void test_rpm_monotonico_nas_13_posicoes() {
    float anterior = -1.0f;
    for (uint8_t v = 0; v <= 13; v++) {
        const float r = rpm_da_velocidade(v, RPM_MAX_MOTOR, N_VEL);
        TEST_ASSERT_TRUE(r >= anterior);
        anterior = r;
    }
}

// ---------- v_motor_da_velocidade ----------

static void test_tensao_zero_desligado() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v_motor_da_velocidade(0, V_MIN, V_MAX, N_VEL));
}

static void test_tensao_velocidade_1() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, V_MIN, v_motor_da_velocidade(1, V_MIN, V_MAX, N_VEL));
}

static void test_tensao_velocidade_12_e_pulse() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, V_MAX, v_motor_da_velocidade(12, V_MIN, V_MAX, N_VEL));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, V_MAX, v_motor_da_velocidade(13, V_MIN, V_MAX, N_VEL));
}

static void test_tensao_monotonica() {
    float anterior = -1.0f;
    for (uint8_t v = 0; v <= 13; v++) {
        const float t = v_motor_da_velocidade(v, V_MIN, V_MAX, N_VEL);
        TEST_ASSERT_TRUE(t >= anterior);
        anterior = t;
    }
}

// ---------- Pulse ----------

static void test_pulse_liga_na_renovacao() {
    PulseEstado p = {};
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::LIGOU), static_cast<int>(pulse_renova(p, 1000)));
    TEST_ASSERT_TRUE(p.ativo);
    TEST_ASSERT_EQUAL_UINT32(1000, p.renovado_ms);
    TEST_ASSERT_EQUAL_UINT32(0, p.ativo_ms);
    // Renovar de novo não conta como LIGOU
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::NENHUM), static_cast<int>(pulse_renova(p, 1100)));
    TEST_ASSERT_TRUE(p.ativo);
}

static void test_pulse_cai_sem_renovacao() {
    PulseEstado p = {};
    pulse_renova(p, 1000);
    // Ciclos de 20 ms: em 200 ms a 220 ms sem renovação, cai
    PulseEvento ev = PulseEvento::NENHUM;
    uint32_t t = 1000;
    for (int i = 0; i < 12 && ev == PulseEvento::NENHUM; i++) {
        t += CICLO_MS;
        ev = pulse_passo(p, t, CICLO_MS, RENOVA_MS, MAX_MS);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::CAIU), static_cast<int>(ev));
    TEST_ASSERT_FALSE(p.ativo);
}

static void test_pulse_mantido_com_renovacao_periodica() {
    PulseEstado p = {};
    pulse_renova(p, 0);
    // Renova a cada 200 ms: nunca cai por falta de renovação
    for (uint32_t bloco = 0; bloco < 10; bloco++) {
        for (int i = 0; i < 9; i++) {  // 9 ciclos = 180 ms < 200 ms
            const PulseEvento ev = pulse_passo(p, bloco * RENOVA_MS + (i + 1) * CICLO_MS, CICLO_MS,
                                               RENOVA_MS, MAX_MS);
            TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::NENHUM), static_cast<int>(ev));
        }
        pulse_renova(p, (bloco + 1) * RENOVA_MS);
    }
    TEST_ASSERT_TRUE(p.ativo);
}

static void test_pulse_expira_no_maximo() {
    PulseEstado p = {};
    pulse_renova(p, 0);
    PulseEvento ev = PulseEvento::NENHUM;
    uint32_t t = 0;
    for (int i = 0; i < 300 && ev == PulseEvento::NENHUM; i++) {  // até 6 s
        t += CICLO_MS;
        pulse_renova(p, t);  // mantém renovado: só o máximo pode derrubar
        ev = pulse_passo(p, t, CICLO_MS, RENOVA_MS, MAX_MS);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::CAIU), static_cast<int>(ev));
    TEST_ASSERT_FALSE(p.ativo);
    TEST_ASSERT_TRUE(p.ativo_ms >= MAX_MS);
}

static void test_pulse_solta_na_hora() {
    PulseEstado p = {};
    pulse_renova(p, 500);
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::CAIU), static_cast<int>(pulse_solta(p)));
    TEST_ASSERT_FALSE(p.ativo);
    // Soltar de novo não faz nada
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::NENHUM), static_cast<int>(pulse_solta(p)));
}

static void test_pulse_novo_pulso_zera_tempo() {
    PulseEstado p = {};
    pulse_renova(p, 0);
    for (int i = 0; i < 100; i++) pulse_passo(p, (i + 1) * CICLO_MS, CICLO_MS, RENOVA_MS, MAX_MS);
    TEST_ASSERT_TRUE(p.ativo_ms > 0);
    pulse_solta(p);
    TEST_ASSERT_EQUAL(static_cast<int>(PulseEvento::LIGOU), static_cast<int>(pulse_renova(p, 3000)));
    TEST_ASSERT_EQUAL_UINT32(0, p.ativo_ms);
}

// ---------- carga_pesada ----------

static void test_carga_pesada_acima_e_abaixo_do_limiar() {
    TEST_ASSERT_TRUE(carga_pesada(30.1f, 30.0f));
    TEST_ASSERT_TRUE(carga_pesada(100.0f, 30.0f));
    TEST_ASSERT_FALSE(carga_pesada(30.0f, 30.0f));   // no limiar: não é carga pesada
    TEST_ASSERT_FALSE(carga_pesada(29.9f, 30.0f));
    TEST_ASSERT_FALSE(carga_pesada(0.0f, 30.0f));
}

void roda_testes_velocidades() {
    RUN_TEST(test_rpm_zero_desligado);
    RUN_TEST(test_rpm_velocidade_1);
    RUN_TEST(test_rpm_velocidade_12);
    RUN_TEST(test_rpm_pulse_13);
    RUN_TEST(test_rpm_monotonico_nas_13_posicoes);
    RUN_TEST(test_tensao_zero_desligado);
    RUN_TEST(test_tensao_velocidade_1);
    RUN_TEST(test_tensao_velocidade_12_e_pulse);
    RUN_TEST(test_tensao_monotonica);
    RUN_TEST(test_pulse_liga_na_renovacao);
    RUN_TEST(test_pulse_cai_sem_renovacao);
    RUN_TEST(test_pulse_mantido_com_renovacao_periodica);
    RUN_TEST(test_pulse_expira_no_maximo);
    RUN_TEST(test_pulse_solta_na_hora);
    RUN_TEST(test_pulse_novo_pulso_zera_tempo);
    RUN_TEST(test_carga_pesada_acima_e_abaixo_do_limiar);
}
