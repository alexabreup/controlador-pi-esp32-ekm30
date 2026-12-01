#!/usr/bin/env python3
"""Gera os golden frames do protocolo UART (independentes do firmware).

Usa struct + um CRC-16/CCITT-FALSE próprio. Cole a saída em test/test_logica/test_protocolo.cpp.
Layout: ver .kiro/specs/no-motor-ekm30/design.md, seção 8.
"""
import struct


def crc16_ccitt_false(dados: bytes) -> int:
    crc = 0xFFFF
    for b in dados:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def sela(corpo: bytes) -> bytes:
    return corpo + struct.pack("<H", crc16_ccitt_false(corpo))


def cmd(seq, t_mestre_ms, rpm_alvo, dose_ms, flags):
    # A5 5A | tipo 01 | seq | t_mestre(4) | rpm_alvo(2) | dose_ms(2) | flags | reservado | crc(2)
    return sela(struct.pack("<BBBBIHHBB", 0xA5, 0x5A, 0x01, seq, t_mestre_ms, rpm_alvo, dose_ms, flags, 0))


def tel(seq_eco, t_escravo_ms, rpm, duty_x10, i_rms_ma, estado, falhas, jitter_max_us, wcet_us,
        quadros_perdidos, bomba_ms_acum):
    # A5 5A | tipo 81 | seq_eco | t_escravo(4) | rpm | duty_x10 | i_rms_ma | estado | falhas
    #       | jitter | wcet | perdidos | bomba_ms_acum(4) | crc(2)  = 28 bytes
    return sela(struct.pack("<BBBBIHHHBBHHHI", 0xA5, 0x5A, 0x81, seq_eco, t_escravo_ms, rpm, duty_x10,
                            i_rms_ma, estado, falhas, jitter_max_us, wcet_us, quadros_perdidos,
                            bomba_ms_acum))


def c_array(nome, dados: bytes) -> str:
    linhas = []
    for i in range(0, len(dados), 8):
        linhas.append("    " + ", ".join(f"0x{b:02X}" for b in dados[i:i + 8]) + ",")
    return f"static const uint8_t {nome}[{len(dados)}] = {{\n" + "\n".join(linhas) + "\n};"


if __name__ == "__main__":
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    g_cmd = cmd(0x12, 0x01020304, 3000, 1500, 0x55)
    g_tel = tel(0x34, 0xA0B0C0D0, 6600, 355, 1730, 2, 0x54, 812, 430, 7, 0x00012345)
    assert len(g_cmd) == 16 and len(g_tel) == 28
    # Mesmo TEL com a corrente inválida: i_rms_ma = 0xFFFF (valor reservado)
    g_tel_i_inv = tel(0x35, 0xA0B0C0D0, 6600, 355, 0xFFFF, 2, 0x00, 812, 430, 7, 0x00012345)
    assert len(g_tel_i_inv) == 28
    print(c_array("GOLDEN_CMD", g_cmd))
    print(c_array("GOLDEN_TEL", g_tel))
    print(c_array("GOLDEN_TEL_I_INVALIDO", g_tel_i_inv))
