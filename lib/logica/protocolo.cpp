#include "protocolo.h"

namespace protocolo {

namespace {

constexpr uint16_t CRC_POLINOMIO = 0x1021;
constexpr uint16_t CRC_INICIAL = 0xFFFF;
constexpr uint16_t CRC_BIT_ALTO = 0x8000;
constexpr uint8_t BITS_POR_BYTE = 8;
constexpr uint8_t BYTE_BITS = 8;

void grava16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>(v >> BYTE_BITS);
}

void grava32(uint8_t* p, uint32_t v) {
    for (uint8_t i = 0; i < 4; i++) p[i] = static_cast<uint8_t>(v >> (BYTE_BITS * i));
}

uint16_t le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << BYTE_BITS));
}

uint32_t le32(const uint8_t* p) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < 4; i++) v |= static_cast<uint32_t>(p[i]) << (BYTE_BITS * i);
    return v;
}

/** Coloca o CRC nos dois últimos bytes de um quadro de n bytes. */
void sela(uint8_t* q, size_t n) {
    grava16(q + n - 2, crc16(q, n - 2));
}

/** Confere cabeçalho, tipo e CRC. */
Resultado confere(const uint8_t* b, size_t n, size_t esperado, uint8_t tipo) {
    if (n != esperado) return Resultado::TAMANHO;
    if (b[0] != SINCRONIA_0 || b[1] != SINCRONIA_1) return Resultado::SINCRONIA;
    if (b[2] != tipo) return Resultado::TIPO;
    if (le16(b + n - 2) != crc16(b, n - 2)) return Resultado::CRC;
    return Resultado::OK;
}

}  // namespace

uint16_t crc16(const uint8_t* dados, size_t n) {
    uint16_t crc = CRC_INICIAL;
    for (size_t i = 0; i < n; i++) {
        crc ^= static_cast<uint16_t>(dados[i]) << BYTE_BITS;
        for (uint8_t b = 0; b < BITS_POR_BYTE; b++) {
            crc = (crc & CRC_BIT_ALTO) ? static_cast<uint16_t>((crc << 1) ^ CRC_POLINOMIO)
                                       : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

size_t empacota_cmd(const Cmd& c, uint8_t* o) {
    o[0] = SINCRONIA_0;
    o[1] = SINCRONIA_1;
    o[2] = TIPO_CMD;
    o[3] = c.seq;
    grava32(o + 4, c.t_mestre_ms);
    grava16(o + 8, c.rpm_alvo);
    grava16(o + 10, c.dose_ms);
    o[12] = c.flags;
    o[13] = 0;  // reservado
    sela(o, TAM_CMD);
    return TAM_CMD;
}

size_t empacota_tel(const Tel& t, uint8_t* o) {
    o[0] = SINCRONIA_0;
    o[1] = SINCRONIA_1;
    o[2] = TIPO_TEL;
    o[3] = t.seq_eco;
    grava32(o + 4, t.t_escravo_ms);
    grava16(o + 8, t.rpm);
    grava16(o + 10, t.duty_x10);
    grava16(o + 12, t.i_rms_ma);
    o[14] = t.estado;
    o[15] = t.falhas;
    grava16(o + 16, t.jitter_max_us);
    grava16(o + 18, t.wcet_us);
    grava16(o + 20, t.quadros_perdidos);
    grava32(o + 22, t.bomba_ms_acum);
    sela(o, TAM_TEL);
    return TAM_TEL;
}

Resultado desempacota_cmd(const uint8_t* b, size_t n, Cmd& out) {
    const Resultado r = confere(b, n, TAM_CMD, TIPO_CMD);
    if (r != Resultado::OK) return r;
    out.seq = b[3];
    out.t_mestre_ms = le32(b + 4);
    out.rpm_alvo = le16(b + 8);
    out.dose_ms = le16(b + 10);
    out.flags = b[12];
    return Resultado::OK;
}

Resultado desempacota_tel(const uint8_t* b, size_t n, Tel& out) {
    const Resultado r = confere(b, n, TAM_TEL, TIPO_TEL);
    if (r != Resultado::OK) return r;
    out.seq_eco = b[3];
    out.t_escravo_ms = le32(b + 4);
    out.rpm = le16(b + 8);
    out.duty_x10 = le16(b + 10);
    out.i_rms_ma = le16(b + 12);
    out.estado = b[14];
    out.falhas = b[15];
    out.jitter_max_us = le16(b + 16);
    out.wcet_us = le16(b + 18);
    out.quadros_perdidos = le16(b + 20);
    out.bomba_ms_acum = le32(b + 22);
    return Resultado::OK;
}

uint16_t i_rms_para_tel(bool corrente_valida, uint32_t i_rms_ma) {
    if (!corrente_valida) return I_RMS_INVALIDO;
    return i_rms_ma >= I_RMS_INVALIDO ? static_cast<uint16_t>(I_RMS_INVALIDO - 1U) : static_cast<uint16_t>(i_rms_ma);
}

uint16_t satura_u16(uint32_t v) {
    return v > 0xFFFFu ? static_cast<uint16_t>(0xFFFFu) : static_cast<uint16_t>(v);
}

Parser::Evento Parser::alimenta(uint8_t byte, uint32_t agora_us) {
    // Quadro parcial parado por muito tempo: descarta e recomeça
    if (idx_ > 0 && static_cast<uint32_t>(agora_us - ultimo_us_) > TIMEOUT_ENTRE_BYTES_US) {
        descartados_ += static_cast<uint32_t>(idx_);
        idx_ = 0;
    }
    ultimo_us_ = agora_us;

    switch (idx_) {
        case 0:
            if (byte == SINCRONIA_0) buf_[idx_++] = byte;
            else descartados_++;
            return Evento::NADA;
        case 1:
            if (byte == SINCRONIA_1) {
                buf_[idx_++] = byte;
            } else {
                descartados_++;
                idx_ = (byte == SINCRONIA_0) ? 1 : 0;  // pode ser um novo início
                if (idx_ == 1) buf_[0] = byte;
            }
            return Evento::NADA;
        case 2:
            if (byte == TIPO_CMD) tam_ = TAM_CMD;
            else if (byte == TIPO_TEL) tam_ = TAM_TEL;
            else {
                descartados_ += 3;
                idx_ = 0;
                return Evento::TIPO_ERRO;
            }
            buf_[idx_++] = byte;
            return Evento::NADA;
        default:
            break;
    }

    buf_[idx_++] = byte;
    if (idx_ < tam_) return Evento::NADA;

    // Quadro completo
    idx_ = 0;
    if (crc16(buf_, tam_ - 2) != le16(buf_ + tam_ - 2)) {
        descartados_ += static_cast<uint32_t>(tam_);
        return Evento::CRC_ERRO;
    }
    return buf_[2] == TIPO_CMD ? Evento::CMD_OK : Evento::TEL_OK;
}

}  // namespace protocolo
