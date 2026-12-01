#!/usr/bin/env python3
"""Simulador do ESP32-S3 (mestre) para testar o nó do motor pela UART2.

Liga um adaptador USB-serial à UART2 do nó (GPIO16 = RX, GPIO17 = TX; GND comum) e:
  - envia CMD (16 bytes) a cada 50 ms;
  - valida cada TEL (28 bytes) recebido (tamanho, CRC-16, seq_eco);
  - mede o tempo de ida e volta de cada par CMD -> TEL;
  - grava um CSV com o tempo de ida e volta, os quadros perdidos e os CRC inválidos;
  - ao final imprime mínimo, média, máximo e percentil 99.

Exemplos:
  python tools/sim_mestre.py --porta COM5 --duracao 60 --csv rtt.csv
  python tools/sim_mestre.py --porta COM5 --rele --rpm 3000 --dose-ms 500 --dose-cada 100
  python tools/sim_mestre.py --autoteste        # sem hardware: confere CRC e quadros de referência

Protocolo (ver .kiro/specs/no-motor-ekm30/design.md, seção 8):
  CMD (16): A5 5A | 01 | seq | t_mestre_ms(u32) | rpm_alvo(u16) | dose_ms(u16) | flags | rsv | crc16
  TEL (28): A5 5A | 81 | seq_eco | t_escravo_ms(u32) | rpm(u16) | duty_x10(u16) | i_rms_ma(u16) | estado
            | falhas | jitter_max_us(u16) | wcet_us(u16) | quadros_perdidos(u16) | bomba_ms_acum(u32) | crc16
Tudo little-endian. CRC-16/CCITT-FALSE sobre todos os bytes, exceto o próprio CRC.

AVISO sobre a medição: o tempo de ida e volta inclui a latência do adaptador USB-serial no PC.
Em adaptadores FTDI ajuste o "latency timer" para 1 ms; o valor padrão (16 ms) esconde os 2 ms do nó.
"""
import argparse
import csv
import struct
import sys
import time

SINC = b"\xA5\x5A"
TIPO_CMD = 0x01
TIPO_TEL = 0x81
TAM_CMD = 16
TAM_TEL = 28

FLAG_RELE = 0x01
FLAG_EMERGENCIA = 0x02
FLAG_REARMAR = 0x04
FLAG_LED_DESLOC = 4

NOMES_ESTADO = {0: "DESLIGADO", 1: "PARTINDO", 2: "OPERANDO", 3: "CALIBRACAO", 4: "FALHA", 5: "EMERGENCIA"}
NOMES_FALHA = [(0x01, "SEM_ROTACAO"), (0x02, "SOBRE_ROTACAO"), (0x04, "SOBRECORRENTE"),
               (0x08, "COMUNICACAO"), (0x10, "PRAZO"), (0x20, "REGIME"), (0x40, "SCT_INVALIDO")]


def crc16(dados: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, sem reflexão, xorout 0."""
    crc = 0xFFFF
    for b in dados:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def empacota_cmd(seq, t_mestre_ms, rpm_alvo, dose_ms, flags) -> bytes:
    corpo = struct.pack("<BBBBIHHBB", 0xA5, 0x5A, TIPO_CMD, seq & 0xFF, t_mestre_ms & 0xFFFFFFFF,
                        rpm_alvo, dose_ms, flags, 0)
    return corpo + struct.pack("<H", crc16(corpo))


def decodifica_tel(q: bytes) -> dict:
    (_, _, tipo, seq_eco, t_esc, rpm, duty_x10, i_ma, estado, falhas, jitter, wcet, perdidos, bomba,
     _crc) = struct.unpack("<BBBBIHHHBBHHHIH", q)
    return {"seq_eco": seq_eco, "t_escravo_ms": t_esc, "rpm": rpm, "duty_pct": duty_x10 / 10.0,
            "i_rms_ma": i_ma, "i_rms_valida": i_ma != 0xFFFF, "estado": estado, "falhas": falhas, "jitter_max_us": jitter,
            "wcet_us": wcet, "quadros_perdidos": perdidos, "bomba_ms_acum": bomba}


class ParserTel:
    """Acumula bytes e extrai quadros TEL válidos. Conta CRC inválido e lixo."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_invalidos = 0
        self.tipo_invalidos = 0
        self.bytes_descartados = 0

    def alimenta(self, dados: bytes):
        """Devolve a lista de TEL decodificados (dicts) completos e válidos."""
        self.buf.extend(dados)
        saida = []
        while True:
            i = self.buf.find(SINC)
            if i < 0:
                # guarda só o último byte (pode ser o início de uma sincronia)
                if len(self.buf) > 1:
                    self.bytes_descartados += len(self.buf) - 1
                    del self.buf[:-1]
                break
            if i > 0:
                self.bytes_descartados += i
                del self.buf[:i]
            if len(self.buf) < 3:
                break
            if self.buf[2] != TIPO_TEL:
                self.tipo_invalidos += 1
                del self.buf[:2]
                continue
            if len(self.buf) < TAM_TEL:
                break
            quadro = bytes(self.buf[:TAM_TEL])
            if struct.unpack("<H", quadro[-2:])[0] != crc16(quadro[:-2]):
                self.crc_invalidos += 1
                del self.buf[:1]  # ressincroniza byte a byte
                continue
            saida.append(decodifica_tel(quadro))
            del self.buf[:TAM_TEL]
        return saida


def percentil(valores, p):
    """Percentil pelo método do posto mais próximo (nearest-rank)."""
    if not valores:
        return float("nan")
    v = sorted(valores)
    k = max(1, int(-(-p * len(v) // 100)))  # ceil(p*n/100)
    return v[min(k, len(v)) - 1]


def texto_falhas(mascara):
    return "+".join(n for b, n in NOMES_FALHA if mascara & b) or "-"


def autoteste():
    """Confere CRC, quadros de referência e o parser, sem hardware."""
    assert crc16(b"123456789") == 0x29B1, "vetor do CRC"
    golden_cmd = bytes([0xA5, 0x5A, 0x01, 0x12, 0x04, 0x03, 0x02, 0x01, 0xB8, 0x0B, 0xDC, 0x05, 0x55, 0x00, 0x30, 0x8E])
    assert empacota_cmd(0x12, 0x01020304, 3000, 1500, 0x55) == golden_cmd, "CMD de referência"
    golden_tel = bytes([0xA5, 0x5A, 0x81, 0x34, 0xD0, 0xC0, 0xB0, 0xA0, 0xC8, 0x19, 0x63, 0x01, 0xC2, 0x06, 0x02, 0x54,
                        0x2C, 0x03, 0xAE, 0x01, 0x07, 0x00, 0x45, 0x23, 0x01, 0x00, 0xBD, 0x2E])
    assert len(golden_tel) == TAM_TEL
    p = ParserTel()
    # lixo + TEL partido em dois pedaços + TEL com CRC errado + TEL bom
    ruim = bytearray(golden_tel)
    ruim[10] ^= 0xFF
    q = p.alimenta(b"\x00\x11" + golden_tel[:10])
    assert q == []
    q = p.alimenta(golden_tel[10:] + bytes(ruim) + golden_tel)
    assert len(q) == 2, f"esperava 2 TEL válidos, veio {len(q)}"
    assert q[0]["i_rms_valida"] and q[0]["i_rms_ma"] == 1730
    assert q[0]["bomba_ms_acum"] == 74565 and q[0]["rpm"] == 6600 and q[0]["seq_eco"] == 0x34
    assert q[0]["falhas"] == 0x54 and p.crc_invalidos >= 1
    assert percentil([1, 2, 3, 4, 5, 6, 7, 8, 9, 10], 99) == 10
    print("autoteste OK: CRC, CMD de referência, TEL de referência (28 bytes) e parser")


def main():
    ap = argparse.ArgumentParser(description="Simulador do ESP32-S3 mestre (UART2 do nó do motor)")
    ap.add_argument("--porta", help="porta serial, ex.: COM5 ou /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--periodo-ms", type=float, default=50.0, help="período do CMD (padrão 50 ms)")
    ap.add_argument("--duracao", type=float, default=30.0, help="duração do ensaio em segundos")
    ap.add_argument("--rpm", type=int, default=0, help="rpm_alvo do CMD")
    ap.add_argument("--rele", action="store_true", help="pede o relé fechado (liga a batedeira)")
    ap.add_argument("--rearmar", action="store_true", help="envia um pulso de rearmar no início")
    ap.add_argument("--emergencia", action="store_true", help="liga o bit de emergência")
    ap.add_argument("--led", type=int, default=0, help="código de LED, 0 a 15 (Tabela 11 da monografia), nos bits 4-7 de flags")
    ap.add_argument("--dose-ms", type=int, default=0, help="dose_ms enviada em alguns CMD")
    ap.add_argument("--dose-cada", type=int, default=100, help="envia a dose a cada N CMD (padrão 100)")
    ap.add_argument("--corrompe-cada", type=int, default=0, help="corrompe o CRC de 1 em N CMD (testa a contagem de CRC do nó)")
    ap.add_argument("--csv", default="sim_mestre.csv", help="arquivo CSV de saída")
    ap.add_argument("--autoteste", action="store_true", help="roda a verificação interna e sai")
    a = ap.parse_args()

    if a.autoteste:
        autoteste()
        return 0
    if not a.porta:
        ap.error("informe --porta (ou use --autoteste)")

    try:
        import serial  # pyserial
    except ImportError:
        print("Instale o pyserial: pip install pyserial", file=sys.stderr)
        return 2

    try:
        ser = serial.Serial(a.porta, a.baud, timeout=0, write_timeout=1)
    except serial.SerialException as erro:
        print(f"Não foi possível abrir {a.porta}: {erro}", file=sys.stderr)
        return 2
    ser.reset_input_buffer()
    periodo_ns = int(a.periodo_ms * 1e6)
    prazo_perda_ns = 3 * periodo_ns

    parser = ParserTel()
    pendentes = {}      # seq -> instante do envio (ns)
    rtts_us = []
    linhas = []
    enviados = recebidos = perdidos = seq_inesperada = corrompidos = 0
    ultimo_tel = None
    seq = 0
    t0 = time.perf_counter_ns()
    proximo = t0
    fim = t0 + int(a.duracao * 1e9)

    print(f"Simulando o S3 em {a.porta} a {a.baud} bps, CMD a cada {a.periodo_ms:g} ms por {a.duracao:g} s...")
    try:
        while True:
            agora = time.perf_counter_ns()
            if agora >= fim:
                break

            # 1) Envia o CMD na hora certa
            if agora >= proximo:
                flags = (FLAG_RELE if a.rele else 0) | (FLAG_EMERGENCIA if a.emergencia else 0)
                flags |= (FLAG_REARMAR if (a.rearmar and enviados < 3) else 0) | ((a.led & 0x0F) << FLAG_LED_DESLOC)
                dose = a.dose_ms if (a.dose_ms and enviados > 0 and enviados % a.dose_cada == 0) else 0
                quadro = bytearray(empacota_cmd(seq, (agora - t0) // 1_000_000, a.rpm, dose, flags))
                if a.corrompe_cada and enviados > 0 and enviados % a.corrompe_cada == 0:
                    quadro[-1] ^= 0xFF  # CRC errado de propósito: o nó deve descartar e contar
                    corrompidos += 1
                    pendentes_chave = None
                else:
                    pendentes_chave = seq
                # descarta pendentes antigos: sem resposta = perdido
                for s_antiga in [s for s, t in pendentes.items() if agora - t > prazo_perda_ns]:
                    del pendentes[s_antiga]
                    perdidos += 1
                    linhas.append([s_antiga, "", "", "perdido", "", "", "", "", "", "", "", "", ""])
                ser.write(bytes(quadro))
                t_envio = time.perf_counter_ns()
                if pendentes_chave is not None:
                    pendentes[pendentes_chave] = t_envio
                enviados += 1
                seq = (seq + 1) & 0xFF
                proximo += periodo_ns
                continue

            # 2) Lê o que chegou
            dados = ser.read(ser.in_waiting or 1)
            if dados:
                t_rx = time.perf_counter_ns()
                for tel in parser.alimenta(dados):
                    t_env = pendentes.pop(tel["seq_eco"], None)
                    if t_env is None:
                        seq_inesperada += 1
                        continue
                    rtt_us = (t_rx - t_env) / 1000.0
                    rtts_us.append(rtt_us)
                    recebidos += 1
                    ultimo_tel = tel
                    linhas.append([tel["seq_eco"], f"{(t_env - t0) / 1e9:.6f}", f"{rtt_us:.1f}", "ok", tel["rpm"],
                                   tel["duty_pct"], (tel["i_rms_ma"] if tel["i_rms_valida"] else "invalida"), NOMES_ESTADO.get(tel["estado"], tel["estado"]),
                                   texto_falhas(tel["falhas"]), tel["jitter_max_us"], tel["wcet_us"],
                                   tel["quadros_perdidos"], tel["bomba_ms_acum"]])
            else:
                # espera curta sem ocupar a CPU, mas sem passar do próximo envio
                folga = proximo - time.perf_counter_ns()
                if folga > 2_000_000:
                    time.sleep(0.0005)
    except KeyboardInterrupt:
        print("\nInterrompido pelo usuário.")
    finally:
        ser.close()

    with open(a.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["seq", "t_envio_s", "rtt_us", "resultado", "rpm", "duty_pct", "i_rms_ma", "estado", "falhas",
                    "jitter_max_us", "wcet_us", "quadros_perdidos_no", "bomba_ms_acum"])
        w.writerows(linhas)

    print("\n==== Resultado ====")
    print(f"CMD enviados            : {enviados} ({corrompidos} com CRC corrompido de propósito)")
    print(f"TEL válidos recebidos   : {recebidos}")
    print(f"CMD sem resposta (perdidos): {perdidos}")
    print(f"CRC inválidos nos TEL   : {parser.crc_invalidos}")
    print(f"Tipo inválido / lixo    : {parser.tipo_invalidos} / {parser.bytes_descartados} bytes")
    print(f"TEL com seq_eco inesperada : {seq_inesperada}")
    if rtts_us:
        print(f"Ida e volta (us)        : min {min(rtts_us):.0f} | média {sum(rtts_us) / len(rtts_us):.0f} | "
              f"máx {max(rtts_us):.0f} | p99 {percentil(rtts_us, 99):.0f}")
    else:
        print("Ida e volta (us)        : sem amostras (confira porta, GND comum e cruzamento TX/RX)")
    if ultimo_tel:
        print(f"Último TEL              : estado {NOMES_ESTADO.get(ultimo_tel['estado'])}, falhas {texto_falhas(ultimo_tel['falhas'])}, "
              f"jitter máx {ultimo_tel['jitter_max_us']} us, WCET {ultimo_tel['wcet_us']} us, "
              f"bomba {ultimo_tel['bomba_ms_acum']} ms, corrente {ultimo_tel['i_rms_ma'] if ultimo_tel['i_rms_valida'] else 'INVALIDA (0xFFFF)'}, CMD perdidos (visto pelo nó) {ultimo_tel['quadros_perdidos']}")
    print(f"CSV gravado em          : {a.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
