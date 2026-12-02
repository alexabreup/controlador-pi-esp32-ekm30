#!/usr/bin/env python3
"""Diagnostico do sinal de rotacao (CON1 / GPIO27) do no do motor EKM30.

Uso:  python tools/diag_con1.py --porta COM4 [--baud 115200]

Executa a sequencia abaixo, pedindo confirmacao ANTES de cada passo com motor,
e grava toda a saida serial em logs/diag_con1_<data-hora>.txt:

  SEMMOTOR:ON, LIGA, espera 3 s, CAL:ON, DUTY:0, CON1, STATUS,
  DUTY:30, espera 4 s, CON1, STATUS,
  DUTY:60, espera 4 s, CON1, STATUS,
  DUTY:0, CAL:OFF, DESLIGA, SEMMOTOR:OFF.

Em cada duty pergunta a tensao DC no GPIO27 (multimetro portatil, contra o GND do
DevKit) e se a velocidade do motor mudou. Ctrl+C ou resposta 'n' leva ao estado seguro
(DUTY:0, DESLIGA).
"""
import argparse
import os
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("Falta o pyserial: pip install pyserial")


class Diag:
    def __init__(self, porta, baud, arquivo):
        self.ser = serial.Serial()
        self.ser.port = porta
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        self.ser.dtr = False  # evita reset do DevKit ao abrir a porta
        self.ser.rts = False
        self.ser.open()
        self.log = open(arquivo, "w", encoding="utf-8")

    def anota(self, texto):
        linha = f"[{datetime.now().strftime('%H:%M:%S')}] {texto}"
        print(linha)
        self.log.write(linha + "\n")
        self.log.flush()

    def le(self, segundos):
        """Le a serial por 'segundos', grava tudo e ecoa so as linhas que nao sao telemetria CSV."""
        fim = time.time() + segundos
        buf = b""
        while time.time() < fim:
            buf += self.ser.read(512)
            while b"\n" in buf:
                linha, buf = buf.split(b"\n", 1)
                txt = linha.decode("utf-8", "replace").rstrip()
                if not txt:
                    continue
                self.log.write(txt + "\n")
                if not txt[:1].isdigit():  # linhas de telemetria comecam por numero (ms)
                    print(txt)
        self.log.flush()

    def cmd(self, comando, espera=1.0):
        self.anota(f">>> {comando}")
        self.ser.write((comando + "\n").encode())
        self.le(espera)

    def pergunta(self, texto):
        resp = input(texto + " ").strip()
        self.log.write(f"[RESPOSTA] {texto} {resp}\n")
        self.log.flush()
        return resp

    def confirma(self, texto):
        return self.pergunta(texto + " [s/N]").lower() in ("s", "sim")

    def estado_seguro(self):
        self.anota("--- estado seguro ---")
        for c in ("DUTY:0", "DESLIGA"):
            self.ser.write((c + "\n").encode())
            self.le(0.5)

    def passo_duty(self, duty):
        if not self.confirma(f"Vai aplicar DUTY:{duty} no motor REAL (energizado). Confirma?"):
            raise KeyboardInterrupt
        self.cmd(f"DUTY:{duty}", 4.0)
        self.cmd("CON1", 1.0)
        self.cmd("STATUS", 1.0)
        v = self.pergunta(f"Duty {duty}%: tensao DC no GPIO27 contra o GND do DevKit (V)?")
        m = self.pergunta(f"Duty {duty}%: a velocidade do motor mudou? (s/n)")
        return v, m


def main():
    ap = argparse.ArgumentParser(description="Diagnostico do CON1 / GPIO27")
    ap.add_argument("--porta", required=True, help="porta serial, ex.: COM4")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()

    os.makedirs("logs", exist_ok=True)
    arq = os.path.join("logs", f"diag_con1_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt")
    d = Diag(a.porta, a.baud, arq)
    d.anota(f"Log em {arq}")
    resultados = {}
    try:
        d.le(1.0)
        d.cmd("STATUS", 1.0)
        if not d.confirma("Rede ligada, chave da maquina em 0, pessoa junto ao interruptor. "
                          "Vai enviar SEMMOTOR:ON e LIGA (fecha o relé K1). Confirma?"):
            return
        d.cmd("SEMMOTOR:ON")
        d.cmd("LIGA", 3.0)
        d.cmd("CAL:ON")
        d.cmd("DUTY:0")
        d.cmd("CON1", 1.0)
        d.cmd("STATUS", 1.0)
        v = d.pergunta("Duty 0%: tensao DC no GPIO27 contra o GND do DevKit (V)?")
        resultados[0] = (v, "-")
        for duty in (30, 60):
            resultados[duty] = d.passo_duty(duty)
        d.cmd("DUTY:0")
    except KeyboardInterrupt:
        d.anota("Interrompido pelo usuario.")
    finally:
        d.estado_seguro()
        d.cmd("CAL:OFF")
        d.cmd("SEMMOTOR:OFF")
        d.cmd("STATUS", 1.0)
        d.anota("Resumo (duty: tensao GPIO27 / velocidade mudou): " + str(resultados))
        if 30 in resultados and 60 in resultados and resultados[60][1].lower().startswith("n"):
            d.anota("ATENCAO: sem mudanca de velocidade entre 30 e 60%: o canal 1 (U2 e cursor do VR1) "
                    "tambem tem problema.")
        d.ser.close()
        d.log.close()
        print("Log salvo em", arq)


if __name__ == "__main__":
    main()
