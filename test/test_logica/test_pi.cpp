// Testes do PI, anti-windup e ff().
#include <unity.h>

#include "pi.h"

using namespace logica;

constexpr float TS = 0.02f;

static void test_proporcional_puro() {
    PIEstado s;
    const PIParametros p = {0.01f, 0.0f};
    // erro 500 rpm, ff 20 %: 20 + 0,01*500 = 25 %
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, pi_passo(s, p, 500.0f, 20.0f, 0.0f, 60.0f, TS));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 15.0f, pi_passo(s, p, -500.0f, 20.0f, 0.0f, 60.0f, TS));
}

static void test_integral_acumula_com_erro_constante() {
    PIEstado s;
    const PIParametros p = {0.0f, 0.1f};
    // erro 100 rpm: dI = 0,1*100*0,02 = 0,2 % por passo
    float u = 0;
    for (int i = 0; i < 10; i++) u = pi_passo(s, p, 100.0f, 10.0f, 0.0f, 60.0f, TS);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, s.integral);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 12.0f, u);
}

static void test_saida_saturada_no_maximo_e_no_minimo() {
    PIEstado s;
    const PIParametros p = {0.05f, 0.0f};
    TEST_ASSERT_EQUAL_FLOAT(60.0f, pi_passo(s, p, 5000.0f, 30.0f, 0.0f, 60.0f, TS));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pi_passo(s, p, -5000.0f, 30.0f, 0.0f, 60.0f, TS));
}

static void test_anti_windup_nao_acumula_saturado() {
    PIEstado s;
    const PIParametros p = {0.005f, 0.5f};
    // Erro grande e positivo com saída já no teto de 60 %: o integrador não pode crescer sem limite
    for (int i = 0; i < 2000; i++) pi_passo(s, p, 3000.0f, 55.0f, 0.0f, 60.0f, TS);
    // A integral parou assim que a saída chegou ao teto (55 + 15 já passa de 60 no 1º passo)
    TEST_ASSERT_TRUE(s.integral < 5.0f);
}

static void test_anti_windup_recupera_rapido() {
    PIEstado s;
    const PIParametros p = {0.005f, 0.5f};
    for (int i = 0; i < 2000; i++) pi_passo(s, p, 3000.0f, 55.0f, 0.0f, 60.0f, TS);
    // O erro inverte (rpm passou do alvo): a saída deve sair do teto em poucos passos
    float u = 60.0f;
    int passos = 0;
    while (u >= 60.0f && passos < 100) {
        u = pi_passo(s, p, -500.0f, 55.0f, 0.0f, 60.0f, TS);
        passos++;
    }
    TEST_ASSERT_TRUE(passos <= 3);
}

static void test_integra_quando_erro_tira_da_saturacao() {
    PIEstado s;
    s.integral = 10.0f;
    const PIParametros p = {0.0f, 1.0f};
    // saída (ff 55 + I 10 = 65) acima do teto 60, erro negativo: deve integrar (diminuir I)
    pi_passo(s, p, -100.0f, 55.0f, 0.0f, 60.0f, TS);
    TEST_ASSERT_TRUE(s.integral < 10.0f);
}

static void test_piso_integra_quando_erro_positivo() {
    PIEstado s;
    s.integral = -30.0f;
    const PIParametros p = {0.0f, 1.0f};
    // ff 10 + I -30 = -20 abaixo do piso 0, erro positivo: integra para subir
    pi_passo(s, p, 100.0f, 10.0f, 0.0f, 60.0f, TS);
    TEST_ASSERT_TRUE(s.integral > -30.0f);
}

static void test_rampa_como_limite_superior_congela_integral() {
    PIEstado s;
    const PIParametros p = {0.005f, 0.01f};
    // A rampa limita a subida a 0,2 % por passo, e a saída pedida (ff 30 %) é maior
    float duty = 0.0f;
    for (int i = 0; i < 50; i++) {
        duty = pi_passo(s, p, 3000.0f, 30.0f, 0.0f, duty + 0.2f, TS);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, duty);  // 50 passos de 0,2 %
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.integral);     // nada acumulou durante a rampa
}

static void test_pi_zera() {
    PIEstado s;
    s.integral = 12.0f;
    pi_zera(s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.integral);
}

static void test_u_max_menor_que_u_min() {
    PIEstado s;
    const PIParametros p = {0.01f, 0.01f};
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pi_passo(s, p, 100.0f, 10.0f, 0.0f, -5.0f, TS));
}

// ---------- ff() ----------
static void test_ff_interpolacao_linear() {
    const PontoFF t[] = {{1500.0f, 20.0f}, {3000.0f, 35.0f}, {5000.0f, 50.0f}};
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 20.0f, ff_duty(t, 3, 1500.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 27.5f, ff_duty(t, 3, 2250.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 35.0f, ff_duty(t, 3, 3000.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 42.5f, ff_duty(t, 3, 4000.0f));
}

static void test_ff_abaixo_e_acima_da_tabela() {
    const PontoFF t[] = {{1500.0f, 20.0f}, {3000.0f, 35.0f}};
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, ff_duty(t, 2, 750.0f));  // de (0,0) ao 1º ponto
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 35.0f, ff_duty(t, 2, 6000.0f)); // mantém o último
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ff_duty(t, 2, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ff_duty(t, 2, -10.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ff_duty(t, 0, 1000.0f));
}

static void test_ff_prepara_ordena_e_aceita() {
    PontoFF t[] = {{3000.0f, 35.0f}, {1500.0f, 20.0f}, {5000.0f, 50.0f}};
    TEST_ASSERT_EQUAL(3, ff_prepara(t, 3));
    TEST_ASSERT_EQUAL_FLOAT(1500.0f, t[0].rpm);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, t[2].rpm);
}

static void test_ff_prepara_funde_rpm_repetido() {
    PontoFF t[] = {{1500.0f, 20.0f}, {3000.0f, 33.0f}, {3000.0f, 35.0f}};
    TEST_ASSERT_EQUAL(2, ff_prepara(t, 3));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, t[1].duty);
}

static void test_ff_prepara_rejeita_invalidas() {
    PontoFF poucas[] = {{1500.0f, 20.0f}};
    TEST_ASSERT_EQUAL(0, ff_prepara(poucas, 1));
    PontoFF nao_monotona[] = {{1500.0f, 30.0f}, {3000.0f, 20.0f}};
    TEST_ASSERT_EQUAL(0, ff_prepara(nao_monotona, 2));
    PontoFF rpm_zero[] = {{0.0f, 0.0f}, {3000.0f, 20.0f}};
    TEST_ASSERT_EQUAL(0, ff_prepara(rpm_zero, 2));
    PontoFF duty_alto[] = {{1500.0f, 20.0f}, {3000.0f, 120.0f}};
    TEST_ASSERT_EQUAL(0, ff_prepara(duty_alto, 2));
}

// ---------- Malha fechada simulada (planta de 1ª ordem lenta + RC) ----------
struct Planta {
    float k;      // rpm/%
    float tau;    // s (motor + malha 1)
    float tau_rc; // s (filtro RC do cursor)
    float duty_filtrado = 0.0f;
    float rpm = 0.0f;
    void passo(float duty) {
        duty_filtrado += (duty - duty_filtrado) * TS / tau_rc;
        rpm += (k * duty_filtrado - rpm) * TS / tau;
    }
};

struct ResultadoSim {
    float rpm_final;
    float pico;
    float duty_max_visto;
};

static ResultadoSim simula(const PontoFF* ff, size_t n_ff, float alvo, float k_real, float seg) {
    Planta pl = {k_real, 0.5f, 0.047f};
    PIEstado s;
    const PIParametros p = {0.005f, 0.010f};
    float duty = 0.0f;
    ResultadoSim r = {0, 0, 0};
    const int passos = static_cast<int>(seg / TS);
    for (int i = 0; i < passos; i++) {
        const float u_max = duty + 10.0f * TS < 60.0f ? duty + 10.0f * TS : 60.0f;  // rampa 10 %/s
        duty = pi_passo(s, p, alvo - pl.rpm, ff_duty(ff, n_ff, alvo), 0.0f, u_max, TS);
        pl.passo(duty);
        if (pl.rpm > r.pico) r.pico = pl.rpm;
        if (duty > r.duty_max_visto) r.duty_max_visto = duty;
    }
    r.rpm_final = pl.rpm;
    return r;
}

static void test_malha_fechada_converge_com_ff_errado() {
    // ff diz 20 % -> 1500 rpm e 35 % -> 3000 rpm (100 rpm/%), mas a planta real tem 90 rpm/%
    const PontoFF ff[] = {{1500.0f, 20.0f}, {3000.0f, 35.0f}};
    const ResultadoSim r = simula(ff, 2, 3000.0f, 90.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, r.rpm_final);  // erro final < 0,5 %
    TEST_ASSERT_TRUE(r.pico < 3000.0f * 1.10f);             // overshoot < 10 %
}

static void test_malha_fechada_sem_ff_nao_explode() {
    const ResultadoSim r = simula(nullptr, 0, 3000.0f, 100.0f, 40.0f);
    TEST_ASSERT_FLOAT_WITHIN(30.0f, 3000.0f, r.rpm_final);
    TEST_ASSERT_TRUE(r.pico < 3000.0f * 1.25f);
}

static void test_malha_fechada_planta_inalcancavel_satura_sem_windup() {
    // Alvo 9000 rpm com planta de 100 rpm/% e teto 60 %: não alcança (6000), mas não pode divergir
    const PontoFF ff[] = {{1500.0f, 20.0f}, {3000.0f, 35.0f}};
    const ResultadoSim r = simula(ff, 2, 9000.0f, 100.0f, 30.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 60.0f, r.duty_max_visto);
    TEST_ASSERT_FLOAT_WITHIN(60.0f, 6000.0f, r.rpm_final);
}

void roda_testes_pi() {
    RUN_TEST(test_proporcional_puro);
    RUN_TEST(test_integral_acumula_com_erro_constante);
    RUN_TEST(test_saida_saturada_no_maximo_e_no_minimo);
    RUN_TEST(test_anti_windup_nao_acumula_saturado);
    RUN_TEST(test_anti_windup_recupera_rapido);
    RUN_TEST(test_integra_quando_erro_tira_da_saturacao);
    RUN_TEST(test_piso_integra_quando_erro_positivo);
    RUN_TEST(test_rampa_como_limite_superior_congela_integral);
    RUN_TEST(test_pi_zera);
    RUN_TEST(test_u_max_menor_que_u_min);
    RUN_TEST(test_ff_interpolacao_linear);
    RUN_TEST(test_ff_abaixo_e_acima_da_tabela);
    RUN_TEST(test_ff_prepara_ordena_e_aceita);
    RUN_TEST(test_ff_prepara_funde_rpm_repetido);
    RUN_TEST(test_ff_prepara_rejeita_invalidas);
    RUN_TEST(test_malha_fechada_converge_com_ff_errado);
    RUN_TEST(test_malha_fechada_sem_ff_nao_explode);
    RUN_TEST(test_malha_fechada_planta_inalcancavel_satura_sem_windup);
}
