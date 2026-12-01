/**
 * protocolo.h - Quadros binários da UART com o ESP32-S3 (funções PURAS).
 *
 * Little-endian, tamanho fixo, CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF,
 * sem reflexão, xorout 0) sobre todos os bytes, exceto o próprio CRC.
 *
 *   CMD (16 bytes, S3 -> nó):   A5 5A | 01 | seq | t_mestre_ms(4) | rpm_alvo(2) | dose_ms(2) | flags | rsv | crc(2)
 *   TEL (28 bytes, nó -> S3):   A5 5A | 81 | seq_eco | t_escravo_ms(4) | rpm(2) | duty_x10(2) | i_rms_ma(2)
 *                               | estado | falhas | jitter_max_us(2) | wcet_us(2) | quadros_perdidos(2)
 *                               | bomba_ms_acum(4) | crc(2)
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace protocolo {

constexpr uint8_t SINCRONIA_0 = 0xA5;
constexpr uint8_t SINCRONIA_1 = 0x5A;
constexpr uint8_t TIPO_CMD = 0x01;
constexpr uint8_t TIPO_TEL = 0x81;
constexpr size_t TAM_CMD = 16;
constexpr size_t TAM_TEL = 28;
constexpr size_t TAM_MAX = TAM_TEL;

// Bits do campo flags do CMD
constexpr uint8_t FLAG_RELE = 0x01;        // bit0: relé (liga a batedeira)
constexpr uint8_t FLAG_EMERGENCIA = 0x02;  // bit1: emergência
constexpr uint8_t FLAG_REARMAR = 0x04;     // bit2: rearmar
constexpr uint8_t FLAG_LED_DESLOC = 4;     // bits 4-7: padrão de LED pedido

// Bits do campo falhas do TEL
constexpr uint8_t FALHA_SEM_ROTACAO = 0x01;
constexpr uint8_t FALHA_SOBRE_ROTACAO = 0x02;
constexpr uint8_t FALHA_SOBRECORRENTE = 0x04;
constexpr uint8_t FALHA_COMUNICACAO = 0x08;
constexpr uint8_t FALHA_PRAZO = 0x10;
constexpr uint8_t FALHA_REGIME = 0x20;
constexpr uint8_t FALHA_SCT_INVALIDO = 0x40;  // bit6: informativo, não para o motor

struct Cmd {
    uint8_t seq;
    uint32_t t_mestre_ms;
    uint16_t rpm_alvo;
    uint16_t dose_ms;
    uint8_t flags;
};

struct Tel {
    uint8_t seq_eco;
    uint32_t t_escravo_ms;
    uint16_t rpm;
    uint16_t duty_x10;  // 0,1 %
    uint16_t i_rms_ma;
    uint8_t estado;
    uint8_t falhas;
    uint16_t jitter_max_us;
    uint16_t wcet_us;
    uint16_t quadros_perdidos;
    uint32_t bomba_ms_acum;  // ms reais com o MOSFET da bomba ligado (nunca zera até reiniciar)
};

enum class Resultado : uint8_t { OK, TAMANHO, SINCRONIA, TIPO, CRC };

/** CRC-16/CCITT-FALSE. crc16("123456789") = 0x29B1. */
uint16_t crc16(const uint8_t* dados, size_t n);

/** Empacota em out (>= TAM_CMD / TAM_TEL bytes). Devolve o número de bytes. */
size_t empacota_cmd(const Cmd& c, uint8_t* out);
size_t empacota_tel(const Tel& t, uint8_t* out);

/** Valida e decodifica um quadro completo. */
Resultado desempacota_cmd(const uint8_t* b, size_t n, Cmd& out);
Resultado desempacota_tel(const uint8_t* b, size_t n, Tel& out);

/**
 * Valor RESERVADO do campo i_rms_ma do TEL: corrente inválida (nenhuma janela de RMS nova em
 * CORRENTE_VALIDADE_MS). Medidas válidas saturam em 0xFFFE (65,534 A), nunca em 0xFFFF.
 */
constexpr uint16_t I_RMS_INVALIDO = 0xFFFF;

/** Valor do campo i_rms_ma do TEL: 0xFFFF se inválida; senão a medida em mA, saturada em 0xFFFE. */
uint16_t i_rms_para_tel(bool corrente_valida, uint32_t i_rms_ma);

/** Satura um valor em u16 (para jitter, WCET e contadores do TEL). */
uint16_t satura_u16(uint32_t v);

/**
 * Parser byte a byte. Sincroniza em A5 5A, descobre o tamanho pelo tipo,
 * valida o CRC e informa o resultado. Se passar mais de TIMEOUT_ENTRE_BYTES_US
 * entre bytes no meio de um quadro, descarta o quadro parcial.
 */
class Parser {
public:
    enum class Evento : uint8_t {
        NADA,       // ainda montando
        CMD_OK,     // quadro CMD válido em quadro()
        TEL_OK,     // quadro TEL válido em quadro()
        CRC_ERRO,   // quadro completo com CRC errado (descartado)
        TIPO_ERRO   // tipo desconhecido após a sincronia (descartado)
    };

    static constexpr uint32_t TIMEOUT_ENTRE_BYTES_US = 1000;

    Evento alimenta(uint8_t byte, uint32_t agora_us);

    /** Bytes do último quadro válido (tamanho em tamanho()). */
    const uint8_t* quadro() const { return buf_; }
    size_t tamanho() const { return tam_; }

    uint32_t bytes_descartados() const { return descartados_; }
    void zera() { idx_ = 0; tam_ = 0; descartados_ = 0; }

private:
    uint8_t buf_[TAM_MAX] = {};
    size_t idx_ = 0;
    size_t tam_ = 0;
    uint32_t ultimo_us_ = 0;
    uint32_t descartados_ = 0;
};

}  // namespace protocolo
