// Testes do pulso da bomba peristáltica e da plausibilidade do SCT.
#include <unity.h>

#include "determinismo.h"
#include "pulso_bomba.h"

using namespace logica;

constexpr uint32_t CICLO_US = 20000;
constexpr uint32_t DOSE_MAX = 5000;

using Pedido = PulsoBomba::Pedido;
using Acao = PulsoBomba::Acao;

/**
 * Executa ciclos de 20 ms a partir de t_us até n ciclos, como o controle faria:
 * decide -> (liga | desliga) com o timestamp tirado junto do acionamento.
 * Devolve o instante do último ciclo executado.
 */
static int64_t roda(PulsoBomba& b, int64_t t_us, int ciclos, bool permitido) {
    for (int i = 0; i < ciclos; i++) {
        const Acao a = b.decide(permitido, t_us);
        if (a == Acao::LIGAR) b.ligou(t_us);
        else if (a == Acao::DESLIGAR) {
            if (permitido) b.desligou(t_us);
            else b.aborta(t_us);
        }
        t_us += CICLO_US;
    }
    return t_us;
}

static void test_dose_zero_e_ignorada() {
    PulsoBomba b;
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::IGNORADO_ZERO), static_cast<int>(b.pede(0, DOSE_MAX, true)));
    TEST_ASSERT_FALSE(b.ocupada());
    TEST_ASSERT_EQUAL_UINT32(0, b.rejeitadas());
    TEST_ASSERT_EQUAL_UINT32(0, b.negadas());
}

static void test_pulso_unico_de_100ms() {
    PulsoBomba b;
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::INICIADO), static_cast<int>(b.pede(100, DOSE_MAX, true)));
    roda(b, 0, 20, true);  // 400 ms de ciclos: o pulso liga em 0 e desliga em 100 ms
    TEST_ASSERT_FALSE(b.ligada());
    TEST_ASSERT_FALSE(b.ocupada());
    TEST_ASSERT_EQUAL_UINT32(1, b.iniciadas());
    TEST_ASSERT_EQUAL_UINT32(1, b.concluidas());
    TEST_ASSERT_EQUAL_UINT32(100, b.acumulado_ms());
}

static void test_executa_uma_vez_so() {
    PulsoBomba b;
    b.pede(60, DOSE_MAX, true);
    roda(b, 0, 100, true);  // 2 s de ciclos sem novo pedido
    TEST_ASSERT_EQUAL_UINT32(1, b.iniciadas());
    TEST_ASSERT_EQUAL_UINT32(60, b.acumulado_ms());
}

static void test_resolucao_de_20ms_pulso_real_maior_que_o_pedido() {
    PulsoBomba b;
    b.pede(90, DOSE_MAX, true);  // 90 ms não é múltiplo de 20 ms
    roda(b, 0, 20, true);
    TEST_ASSERT_EQUAL_UINT32(100, b.acumulado_ms());  // desliga no 1º ciclo com decorrido >= 90 ms
}

static void test_nao_desliga_antes_da_dose() {
    PulsoBomba b;
    b.pede(1000, DOSE_MAX, true);
    roda(b, 0, 49, true);  // até 960 ms: ainda ligada
    TEST_ASSERT_TRUE(b.ligada());
    roda(b, 49 * static_cast<int64_t>(CICLO_US), 2, true);
    TEST_ASSERT_FALSE(b.ligada());
}

static void test_dose_acima_do_maximo_e_limitada() {
    PulsoBomba b;
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::INICIADO), static_cast<int>(b.pede(9000, DOSE_MAX, true)));
    TEST_ASSERT_EQUAL_UINT32(1, b.limitadas());
    roda(b, 0, 400, true);  // 8 s
    TEST_ASSERT_EQUAL_UINT32(5000, b.acumulado_ms());
}

static void test_dose_max_zero_desativa_a_bomba() {
    PulsoBomba b;
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::IGNORADO_ZERO), static_cast<int>(b.pede(100, 0, true)));
    TEST_ASSERT_FALSE(b.ocupada());
}

static void test_dose_durante_pulso_pendente_e_rejeitada() {
    PulsoBomba b;
    b.pede(200, DOSE_MAX, true);  // pendente (ainda sem decide)
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::REJEITADO), static_cast<int>(b.pede(100, DOSE_MAX, true)));
    TEST_ASSERT_EQUAL_UINT32(1, b.rejeitadas());
}

static void test_dose_durante_pulso_em_andamento_e_rejeitada_e_nao_soma() {
    PulsoBomba b;
    b.pede(200, DOSE_MAX, true);
    int64_t t = roda(b, 0, 3, true);  // ligada, 60 ms de 200
    TEST_ASSERT_TRUE(b.ligada());
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::REJEITADO), static_cast<int>(b.pede(500, DOSE_MAX, true)));
    TEST_ASSERT_EQUAL_UINT32(1, b.rejeitadas());
    roda(b, t, 20, true);
    TEST_ASSERT_EQUAL_UINT32(200, b.acumulado_ms());  // a dose rejeitada não prolonga o pulso
    TEST_ASSERT_EQUAL_UINT32(1, b.iniciadas());
}

static void test_nova_dose_aceita_depois_do_pulso() {
    PulsoBomba b;
    b.pede(100, DOSE_MAX, true);
    int64_t t = roda(b, 0, 20, true);
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::INICIADO), static_cast<int>(b.pede(100, DOSE_MAX, true)));
    roda(b, t, 20, true);
    TEST_ASSERT_EQUAL_UINT32(2, b.iniciadas());
    TEST_ASSERT_EQUAL_UINT32(200, b.acumulado_ms());
}

static void test_nao_permitida_nega_a_dose() {
    PulsoBomba b;
    TEST_ASSERT_EQUAL(static_cast<int>(Pedido::NEGADO), static_cast<int>(b.pede(100, DOSE_MAX, false)));
    TEST_ASSERT_EQUAL_UINT32(1, b.negadas());
    roda(b, 0, 20, true);
    TEST_ASSERT_EQUAL_UINT32(0, b.iniciadas());
    TEST_ASSERT_EQUAL_UINT32(0, b.acumulado_ms());
}

static void test_perde_permissao_com_pulso_pendente_cancela() {
    PulsoBomba b;
    b.pede(100, DOSE_MAX, true);
    roda(b, 0, 1, false);  // a bomba deixou de ser permitida antes de ligar
    TEST_ASSERT_FALSE(b.ocupada());
    TEST_ASSERT_EQUAL_UINT32(0, b.iniciadas());
    TEST_ASSERT_EQUAL_UINT32(1, b.negadas());
}

static void test_perde_permissao_com_bomba_ligada_desliga_no_mesmo_ciclo() {
    PulsoBomba b;
    b.pede(1000, DOSE_MAX, true);
    int64_t t = roda(b, 0, 5, true);  // 5 ciclos: ligada desde 0, agora em t = 100 ms
    TEST_ASSERT_TRUE(b.ligada());
    // O primeiro ciclo sem permissão já pede DESLIGAR (e o chamador aborta)
    TEST_ASSERT_EQUAL(static_cast<int>(Acao::DESLIGAR), static_cast<int>(b.decide(false, t)));
    b.aborta(t);
    TEST_ASSERT_FALSE(b.ligada());
    TEST_ASSERT_EQUAL_UINT32(1, b.abortadas());
    TEST_ASSERT_EQUAL_UINT32(0, b.concluidas());
    TEST_ASSERT_EQUAL_UINT32(100, b.acumulado_ms());  // soma o tempo parcial real
}

static void test_aborta_sem_estar_ligada_nao_faz_nada() {
    PulsoBomba b;
    b.aborta(1000);
    TEST_ASSERT_EQUAL_UINT32(0, b.abortadas());
    TEST_ASSERT_EQUAL_UINT32(0, b.acumulado_ms());
}

static void test_acumulado_soma_tempo_real_em_us_sem_deriva() {
    PulsoBomba b;
    // 10 pulsos de 100,4 ms reais: a soma em us não perde as frações de ms
    for (int i = 0; i < 10; i++) {
        b.pede(100, DOSE_MAX, true);
        b.decide(true, 0);
        b.ligou(1000000LL * i);
        b.desligou(1000000LL * i + 100400);
    }
    TEST_ASSERT_EQUAL_UINT32(1004, b.acumulado_ms());
}

static void test_tempo_real_vem_dos_timestamps_do_acionamento() {
    PulsoBomba b;
    b.pede(100, DOSE_MAX, true);
    b.decide(true, 0);
    b.ligou(30);                 // timestamp tirado após o digitalWrite(ALTO)
    b.desligou(30 + 120000);     // o ciclo atrasou: o pulso real durou 120 ms
    TEST_ASSERT_EQUAL_UINT32(120, b.acumulado_ms());
}

static void test_acumulado_nunca_zera_e_so_cresce() {
    PulsoBomba b;
    uint32_t anterior = 0;
    int64_t t = 0;
    for (int i = 0; i < 5; i++) {
        b.pede(40, DOSE_MAX, true);
        t = roda(b, t, 10, true);
        TEST_ASSERT_TRUE(b.acumulado_ms() >= anterior);
        anterior = b.acumulado_ms();
    }
    TEST_ASSERT_EQUAL_UINT32(200, b.acumulado_ms());
    // pedidos negados, rejeitados ou zero não mexem no acumulado
    b.pede(0, DOSE_MAX, true);
    b.pede(100, DOSE_MAX, false);
    TEST_ASSERT_EQUAL_UINT32(200, b.acumulado_ms());
}

static void test_cancela_pendente() {
    PulsoBomba b;
    b.pede(100, DOSE_MAX, true);
    b.cancela_pendente();
    TEST_ASSERT_FALSE(b.ocupada());
    TEST_ASSERT_EQUAL_UINT32(1, b.negadas());
    b.cancela_pendente();  // sem pendente: nada
    TEST_ASSERT_EQUAL_UINT32(1, b.negadas());
}

// ---------- Plausibilidade do SCT ----------
constexpr float V_FUNDO = 3.3f;
constexpr float CONT_FUNDO = 4095.0f;
constexpr float NOMINAL = 1.65f;
constexpr float TOL = 0.5f;

static void test_sct_nivel_dc_nominal_e_plausivel() {
    TEST_ASSERT_FALSE(sct_invalido(2048.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 1.65f, nivel_dc_v(2048.0f, V_FUNDO, CONT_FUNDO));
}

static void test_sct_dentro_da_tolerancia() {
    TEST_ASSERT_FALSE(sct_invalido(2048.0f + 600.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));  // +0,48 V
    TEST_ASSERT_FALSE(sct_invalido(2048.0f - 600.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));  // -0,48 V
}

static void test_sct_fora_da_tolerancia() {
    TEST_ASSERT_TRUE(sct_invalido(2048.0f + 650.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));  // +0,52 V
    TEST_ASSERT_TRUE(sct_invalido(2048.0f - 650.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));  // -0,52 V
}

static void test_sct_desconectado_nos_extremos() {
    TEST_ASSERT_TRUE(sct_invalido(0.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));      // em 0 V
    TEST_ASSERT_TRUE(sct_invalido(4095.0f, V_FUNDO, CONT_FUNDO, NOMINAL, TOL));   // em 3,3 V
}

static void test_media_amostras() {
    const uint16_t a[4] = {2000, 2100, 2000, 2100};
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2050.0f, media_amostras(a, 4));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, media_amostras(a, 0));
}

static void test_nivel_dc_contagens_fundo_invalido() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, nivel_dc_v(2048.0f, V_FUNDO, 0.0f));
}

void roda_testes_bomba() {
    RUN_TEST(test_dose_zero_e_ignorada);
    RUN_TEST(test_pulso_unico_de_100ms);
    RUN_TEST(test_executa_uma_vez_so);
    RUN_TEST(test_resolucao_de_20ms_pulso_real_maior_que_o_pedido);
    RUN_TEST(test_nao_desliga_antes_da_dose);
    RUN_TEST(test_dose_acima_do_maximo_e_limitada);
    RUN_TEST(test_dose_max_zero_desativa_a_bomba);
    RUN_TEST(test_dose_durante_pulso_pendente_e_rejeitada);
    RUN_TEST(test_dose_durante_pulso_em_andamento_e_rejeitada_e_nao_soma);
    RUN_TEST(test_nova_dose_aceita_depois_do_pulso);
    RUN_TEST(test_nao_permitida_nega_a_dose);
    RUN_TEST(test_perde_permissao_com_pulso_pendente_cancela);
    RUN_TEST(test_perde_permissao_com_bomba_ligada_desliga_no_mesmo_ciclo);
    RUN_TEST(test_aborta_sem_estar_ligada_nao_faz_nada);
    RUN_TEST(test_acumulado_soma_tempo_real_em_us_sem_deriva);
    RUN_TEST(test_tempo_real_vem_dos_timestamps_do_acionamento);
    RUN_TEST(test_acumulado_nunca_zera_e_so_cresce);
    RUN_TEST(test_cancela_pendente);
    RUN_TEST(test_sct_nivel_dc_nominal_e_plausivel);
    RUN_TEST(test_sct_dentro_da_tolerancia);
    RUN_TEST(test_sct_fora_da_tolerancia);
    RUN_TEST(test_sct_desconectado_nos_extremos);
    RUN_TEST(test_nivel_dc_contagens_fundo_invalido);
    RUN_TEST(test_media_amostras);
}
