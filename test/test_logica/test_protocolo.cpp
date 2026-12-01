// Testes do protocolo UART (CRC, empacotamento, parser).
#include <string.h>
#include <unity.h>

#include "protocolo.h"

using namespace protocolo;

static Cmd cmd_exemplo() {
    Cmd c = {};
    c.seq = 0x12;
    c.t_mestre_ms = 0x01020304;
    c.rpm_alvo = 3000;
    c.dose_ms = 0xBEEF;
    c.flags = FLAG_RELE | FLAG_REARMAR | (5 << FLAG_LED_DESLOC);
    return c;
}

static Tel tel_exemplo() {
    Tel t = {};
    t.seq_eco = 0x34;
    t.t_escravo_ms = 0xA0B0C0D0;
    t.rpm = 6600;
    t.duty_x10 = 355;
    t.i_rms_ma = 1730;
    t.estado = 2;
    t.falhas = FALHA_SOBRECORRENTE | FALHA_PRAZO | FALHA_SCT_INVALIDO;
    t.jitter_max_us = 812;
    t.wcet_us = 430;
    t.quadros_perdidos = 7;
    t.bomba_ms_acum = 0x00012345;
    return t;
}

static void alimenta_tudo(Parser& p, const uint8_t* b, size_t n, uint32_t& us, Parser::Evento& ultimo) {
    for (size_t i = 0; i < n; i++) {
        us += 10;
        const Parser::Evento e = p.alimenta(b[i], us);
        if (e != Parser::Evento::NADA) ultimo = e;
    }
}

static void test_crc16_vetor_conhecido() {
    const uint8_t v[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16(v, sizeof(v)));
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, crc16(v, 0));
}

static void test_tamanhos() {
    uint8_t b[TAM_MAX];
    TEST_ASSERT_EQUAL(16, empacota_cmd(cmd_exemplo(), b));
    TEST_ASSERT_EQUAL(28, empacota_tel(tel_exemplo(), b));
}

static void test_cmd_little_endian_e_campos() {
    uint8_t b[TAM_CMD];
    empacota_cmd(cmd_exemplo(), b);
    TEST_ASSERT_EQUAL_HEX8(0xA5, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x5A, b[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01, b[2]);
    TEST_ASSERT_EQUAL_HEX8(0x12, b[3]);
    TEST_ASSERT_EQUAL_HEX8(0x04, b[4]);  // t_mestre LSB primeiro
    TEST_ASSERT_EQUAL_HEX8(0x01, b[7]);
    TEST_ASSERT_EQUAL_HEX8(3000 & 0xFF, b[8]);
    TEST_ASSERT_EQUAL_HEX8(3000 >> 8, b[9]);
    TEST_ASSERT_EQUAL_HEX8(0xEF, b[10]);
    TEST_ASSERT_EQUAL_HEX8(0xBE, b[11]);
    TEST_ASSERT_EQUAL_HEX8(0x55, b[12]);
    TEST_ASSERT_EQUAL_HEX8(0x00, b[13]);
    // CRC gravado little-endian ao final
    const uint16_t crc = crc16(b, 14);
    TEST_ASSERT_EQUAL_HEX8(crc & 0xFF, b[14]);
    TEST_ASSERT_EQUAL_HEX8(crc >> 8, b[15]);
}

static void test_cmd_ida_e_volta() {
    uint8_t b[TAM_CMD];
    const Cmd c = cmd_exemplo();
    empacota_cmd(c, b);
    Cmd d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK), static_cast<int>(desempacota_cmd(b, sizeof(b), d)));
    TEST_ASSERT_EQUAL_UINT8(c.seq, d.seq);
    TEST_ASSERT_EQUAL_UINT32(c.t_mestre_ms, d.t_mestre_ms);
    TEST_ASSERT_EQUAL_UINT16(c.rpm_alvo, d.rpm_alvo);
    TEST_ASSERT_EQUAL_UINT16(c.dose_ms, d.dose_ms);
    TEST_ASSERT_EQUAL_UINT8(c.flags, d.flags);
}

static void test_tel_ida_e_volta() {
    uint8_t b[TAM_TEL];
    const Tel t = tel_exemplo();
    empacota_tel(t, b);
    TEST_ASSERT_EQUAL_HEX8(0x81, b[2]);
    TEST_ASSERT_EQUAL_HEX8(0xD0, b[4]);
    Tel d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK), static_cast<int>(desempacota_tel(b, sizeof(b), d)));
    TEST_ASSERT_EQUAL_UINT8(t.seq_eco, d.seq_eco);
    TEST_ASSERT_EQUAL_UINT32(t.t_escravo_ms, d.t_escravo_ms);
    TEST_ASSERT_EQUAL_UINT16(t.rpm, d.rpm);
    TEST_ASSERT_EQUAL_UINT16(t.duty_x10, d.duty_x10);
    TEST_ASSERT_EQUAL_UINT16(t.i_rms_ma, d.i_rms_ma);
    TEST_ASSERT_EQUAL_UINT8(t.estado, d.estado);
    TEST_ASSERT_EQUAL_UINT8(t.falhas, d.falhas);
    TEST_ASSERT_EQUAL_UINT16(t.jitter_max_us, d.jitter_max_us);
    TEST_ASSERT_EQUAL_UINT16(t.wcet_us, d.wcet_us);
    TEST_ASSERT_EQUAL_UINT16(t.quadros_perdidos, d.quadros_perdidos);
    TEST_ASSERT_EQUAL_UINT32(t.bomba_ms_acum, d.bomba_ms_acum);
}

static void test_desempacota_rejeita_defeitos() {
    uint8_t b[TAM_CMD];
    empacota_cmd(cmd_exemplo(), b);
    Cmd d = {};

    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::TAMANHO), static_cast<int>(desempacota_cmd(b, 15, d)));

    uint8_t x[TAM_CMD];
    memcpy(x, b, sizeof(x));
    x[9] ^= 0x01;  // um bit errado
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::CRC), static_cast<int>(desempacota_cmd(x, sizeof(x), d)));

    memcpy(x, b, sizeof(x));
    x[0] = 0x00;
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::SINCRONIA), static_cast<int>(desempacota_cmd(x, sizeof(x), d)));

    // Um TEL não é um CMD
    uint8_t t[TAM_TEL];
    empacota_tel(tel_exemplo(), t);
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::TAMANHO), static_cast<int>(desempacota_cmd(t, sizeof(t), d)));
}

static void test_satura_u16() {
    TEST_ASSERT_EQUAL_UINT16(10, satura_u16(10));
    TEST_ASSERT_EQUAL_UINT16(65535, satura_u16(65535));
    TEST_ASSERT_EQUAL_UINT16(65535, satura_u16(70000));
}

static void test_parser_quadro_valido() {
    Parser p;
    uint8_t b[TAM_CMD];
    empacota_cmd(cmd_exemplo(), b);
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, b, sizeof(b), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CMD_OK), static_cast<int>(e));
    TEST_ASSERT_EQUAL(16, p.tamanho());
    Cmd d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK), static_cast<int>(desempacota_cmd(p.quadro(), p.tamanho(), d)));
    TEST_ASSERT_EQUAL_UINT16(3000, d.rpm_alvo);
}

static void test_parser_tel_valido() {
    Parser p;
    uint8_t b[TAM_TEL];
    empacota_tel(tel_exemplo(), b);
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, b, sizeof(b), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::TEL_OK), static_cast<int>(e));
    TEST_ASSERT_EQUAL(28, p.tamanho());
}

static void test_parser_ignora_lixo_antes() {
    Parser p;
    uint8_t b[TAM_CMD];
    empacota_cmd(cmd_exemplo(), b);
    const uint8_t lixo[] = {0x00, 0x11, 0xA5, 0xA5, 0x22};  // inclui A5 isolado e A5 A5
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, lixo, sizeof(lixo), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::NADA), static_cast<int>(e));
    alimenta_tudo(p, b, sizeof(b), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CMD_OK), static_cast<int>(e));
    TEST_ASSERT_TRUE(p.bytes_descartados() >= 4);
}

static void test_parser_crc_errado_e_recupera() {
    Parser p;
    uint8_t ruim[TAM_CMD], bom[TAM_CMD];
    empacota_cmd(cmd_exemplo(), ruim);
    ruim[8] ^= 0xFF;
    empacota_cmd(cmd_exemplo(), bom);
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, ruim, sizeof(ruim), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CRC_ERRO), static_cast<int>(e));
    e = Parser::Evento::NADA;
    alimenta_tudo(p, bom, sizeof(bom), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CMD_OK), static_cast<int>(e));
}

static void test_parser_tipo_desconhecido() {
    Parser p;
    const uint8_t q[] = {0xA5, 0x5A, 0x77};
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, q, sizeof(q), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::TIPO_ERRO), static_cast<int>(e));
}

static void test_parser_timeout_descarta_quadro_parcial() {
    Parser p;
    uint8_t b[TAM_CMD];
    empacota_cmd(cmd_exemplo(), b);
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, b, 9, us, e);  // metade do quadro e depois silêncio de 50 ms
    us += 50000;
    alimenta_tudo(p, b, sizeof(b), us, e);  // quadro completo novo
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CMD_OK), static_cast<int>(e));
}

// ---------- Golden frames (calculados por tools/gera_golden.py, independentes do firmware) ----------
// CMD: seq 0x12, t_mestre 0x01020304, rpm_alvo 3000, dose_ms 1500, flags 0x55
static const uint8_t GOLDEN_CMD[16] = {
    0xA5, 0x5A, 0x01, 0x12, 0x04, 0x03, 0x02, 0x01,
    0xB8, 0x0B, 0xDC, 0x05, 0x55, 0x00, 0x30, 0x8E,
};
// TEL: seq_eco 0x34, t 0xA0B0C0D0, rpm 6600, duty_x10 355, i 1730 mA, estado 2, falhas 0x54,
//      jitter 812, wcet 430, perdidos 7, bomba_ms_acum 0x00012345
static const uint8_t GOLDEN_TEL[28] = {
    0xA5, 0x5A, 0x81, 0x34, 0xD0, 0xC0, 0xB0, 0xA0,
    0xC8, 0x19, 0x63, 0x01, 0xC2, 0x06, 0x02, 0x54,
    0x2C, 0x03, 0xAE, 0x01, 0x07, 0x00, 0x45, 0x23,
    0x01, 0x00, 0xBD, 0x2E,
};

static void test_golden_cmd_empacotamento_e_decodificacao() {
    Cmd c = {};
    c.seq = 0x12;
    c.t_mestre_ms = 0x01020304;
    c.rpm_alvo = 3000;
    c.dose_ms = 1500;
    c.flags = 0x55;
    uint8_t b[TAM_CMD];
    empacota_cmd(c, b);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(GOLDEN_CMD, b, sizeof(GOLDEN_CMD));

    Cmd d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK), static_cast<int>(desempacota_cmd(GOLDEN_CMD, sizeof(GOLDEN_CMD), d)));
    TEST_ASSERT_EQUAL_UINT16(1500, d.dose_ms);
    TEST_ASSERT_EQUAL_UINT16(3000, d.rpm_alvo);
    TEST_ASSERT_EQUAL_HEX8(0x55, d.flags);
}

static void test_golden_tel_empacotamento_e_decodificacao() {
    Tel t = {};
    t.seq_eco = 0x34;
    t.t_escravo_ms = 0xA0B0C0D0;
    t.rpm = 6600;
    t.duty_x10 = 355;
    t.i_rms_ma = 1730;
    t.estado = 2;
    t.falhas = 0x54;
    t.jitter_max_us = 812;
    t.wcet_us = 430;
    t.quadros_perdidos = 7;
    t.bomba_ms_acum = 0x00012345;
    uint8_t b[TAM_TEL];
    TEST_ASSERT_EQUAL(28, empacota_tel(t, b));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(GOLDEN_TEL, b, sizeof(GOLDEN_TEL));

    Tel d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK), static_cast<int>(desempacota_tel(GOLDEN_TEL, sizeof(GOLDEN_TEL), d)));
    TEST_ASSERT_EQUAL_UINT32(74565, d.bomba_ms_acum);
    TEST_ASSERT_EQUAL_HEX8(FALHA_SCT_INVALIDO, d.falhas & FALHA_SCT_INVALIDO);
}

static void test_golden_bomba_ms_acum_little_endian_no_offset_22() {
    TEST_ASSERT_EQUAL_HEX8(0x45, GOLDEN_TEL[22]);
    TEST_ASSERT_EQUAL_HEX8(0x23, GOLDEN_TEL[23]);
    TEST_ASSERT_EQUAL_HEX8(0x01, GOLDEN_TEL[24]);
    TEST_ASSERT_EQUAL_HEX8(0x00, GOLDEN_TEL[25]);
}

static void test_golden_crc_confere() {
    TEST_ASSERT_EQUAL_HEX16(0x8E30, crc16(GOLDEN_CMD, 14));
    TEST_ASSERT_EQUAL_HEX16(0x2EBD, crc16(GOLDEN_TEL, 26));
}

static void test_tel_antigo_de_24_bytes_e_rejeitado() {
    // O TEL antigo (24 bytes) não vale mais: tamanho errado
    Tel d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::TAMANHO), static_cast<int>(desempacota_tel(GOLDEN_TEL, 24, d)));
}

static void test_parser_golden() {
    Parser p;
    uint32_t us = 0;
    Parser::Evento e = Parser::Evento::NADA;
    alimenta_tudo(p, GOLDEN_TEL, sizeof(GOLDEN_TEL), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::TEL_OK), static_cast<int>(e));
    e = Parser::Evento::NADA;
    alimenta_tudo(p, GOLDEN_CMD, sizeof(GOLDEN_CMD), us, e);
    TEST_ASSERT_EQUAL(static_cast<int>(Parser::Evento::CMD_OK), static_cast<int>(e));
}

// ---------- T23: corrente inválida = 0xFFFF (valor reservado) ----------
// Mesmo TEL do golden, seq_eco 0x35, falhas 0, i_rms_ma = 0xFFFF
static const uint8_t GOLDEN_TEL_I_INVALIDO[28] = {
    0xA5, 0x5A, 0x81, 0x35, 0xD0, 0xC0, 0xB0, 0xA0,
    0xC8, 0x19, 0x63, 0x01, 0xFF, 0xFF, 0x02, 0x00,
    0x2C, 0x03, 0xAE, 0x01, 0x07, 0x00, 0x45, 0x23,
    0x01, 0x00, 0x1B, 0xA7,
};

static void test_i_rms_para_tel_invalida_vira_ffff() {
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, i_rms_para_tel(false, 0));
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, i_rms_para_tel(false, 1730));
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, I_RMS_INVALIDO);
}

static void test_i_rms_para_tel_valida_passa_direto_e_satura_em_fffe() {
    TEST_ASSERT_EQUAL_UINT16(0, i_rms_para_tel(true, 0));       // 0 mA válido é diferente de inválido
    TEST_ASSERT_EQUAL_UINT16(1730, i_rms_para_tel(true, 1730));
    TEST_ASSERT_EQUAL_HEX16(0xFFFE, i_rms_para_tel(true, 0xFFFE));
    TEST_ASSERT_EQUAL_HEX16(0xFFFE, i_rms_para_tel(true, 0xFFFF));   // nunca gera o valor reservado
    TEST_ASSERT_EQUAL_HEX16(0xFFFE, i_rms_para_tel(true, 100000));
}

static void test_golden_tel_corrente_invalida() {
    Tel t = {};
    t.seq_eco = 0x35;
    t.t_escravo_ms = 0xA0B0C0D0;
    t.rpm = 6600;
    t.duty_x10 = 355;
    t.i_rms_ma = i_rms_para_tel(false, 1730);
    t.estado = 2;
    t.falhas = 0;
    t.jitter_max_us = 812;
    t.wcet_us = 430;
    t.quadros_perdidos = 7;
    t.bomba_ms_acum = 0x00012345;
    uint8_t b[TAM_TEL];
    empacota_tel(t, b);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(GOLDEN_TEL_I_INVALIDO, b, sizeof(GOLDEN_TEL_I_INVALIDO));

    Tel d = {};
    TEST_ASSERT_EQUAL(static_cast<int>(Resultado::OK),
                      static_cast<int>(desempacota_tel(GOLDEN_TEL_I_INVALIDO, sizeof(GOLDEN_TEL_I_INVALIDO), d)));
    TEST_ASSERT_EQUAL_HEX16(I_RMS_INVALIDO, d.i_rms_ma);
}

void roda_testes_protocolo() {
    RUN_TEST(test_crc16_vetor_conhecido);
    RUN_TEST(test_tamanhos);
    RUN_TEST(test_cmd_little_endian_e_campos);
    RUN_TEST(test_cmd_ida_e_volta);
    RUN_TEST(test_tel_ida_e_volta);
    RUN_TEST(test_desempacota_rejeita_defeitos);
    RUN_TEST(test_satura_u16);
    RUN_TEST(test_parser_quadro_valido);
    RUN_TEST(test_parser_tel_valido);
    RUN_TEST(test_parser_ignora_lixo_antes);
    RUN_TEST(test_parser_crc_errado_e_recupera);
    RUN_TEST(test_parser_tipo_desconhecido);
    RUN_TEST(test_parser_timeout_descarta_quadro_parcial);
    RUN_TEST(test_golden_cmd_empacotamento_e_decodificacao);
    RUN_TEST(test_golden_tel_empacotamento_e_decodificacao);
    RUN_TEST(test_golden_bomba_ms_acum_little_endian_no_offset_22);
    RUN_TEST(test_golden_crc_confere);
    RUN_TEST(test_tel_antigo_de_24_bytes_e_rejeitado);
    RUN_TEST(test_parser_golden);
    RUN_TEST(test_i_rms_para_tel_invalida_vira_ffff);
    RUN_TEST(test_i_rms_para_tel_valida_passa_direto_e_satura_em_fffe);
    RUN_TEST(test_golden_tel_corrente_invalida);
}
