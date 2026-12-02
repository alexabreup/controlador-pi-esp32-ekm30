"""Testes de aceitação do banco de provas (baixa tensão). DevKit COM4, banco S3 COM6.

Uso: python tools/teste_aceitacao.py   (feche monitores seriais antes)
Pré-requisitos de fiação: GPIO25->GPIO5, GPIO13 (D13)->GPIO7, GPIO6->GPIO27 e GND comum.
"""
import re
import sys
import time

import serial

DEV, BANCO = "COM4", "COM6"
res = []


def abre(p):
    s = serial.Serial(p, 115200, timeout=0.05)
    s.reset_input_buffer()
    return s


def le(s, seg):
    fim, out = time.time() + seg, []
    while time.time() < fim:
        l = s.readline()
        if l:
            out.append(l.decode(errors="replace").strip())
    return out


def cmd(s, txt, seg=0.6):
    s.write((txt + "\n").encode())
    return le(s, seg)


def tel_dev(dev):
    """Última linha CSV de telemetria do DevKit: ms,estado,modo,rele,nivel,rpm_alvo,rpm,duty,...,falhas"""
    linhas = [l for l in le(dev, 0.6) if re.match(r"^\d+,[A-Z]+,(LOCAL|REMOTO),", l)]
    if not linhas:
        return None
    c = linhas[-1].split(",")
    return {"estado": c[1], "modo": c[2], "rele": int(c[3]), "alvo": float(c[5]), "rpm": float(c[6]),
            "duty": float(c[7]), "hz": float(c[9]), "falhas": c[14] if len(c) > 14 else ""}


def status_banco(b):
    return "\n".join(cmd(b, "STATUS", 0.5))


def ok(nome, cond, info=""):
    res.append((nome, cond))
    print(("PASS " if cond else "FALHA ") + nome + (" | " + info if info else ""))


def espera(dev, pred, seg):
    fim, t = time.time() + seg, None
    while time.time() < fim:
        t = tel_dev(dev)
        if t and pred(t):
            return t
    return t


def main():
    dev, b = abre(DEV), abre(BANCO)

    # 1) Reset: tudo parado
    dev.setDTR(False); dev.setRTS(True); time.sleep(0.2); dev.setRTS(False)   # reset do DevKit
    b.write(b"FALHA:LIMPA\nPWM_INPUT:DIRETO\nDAQ:OFF\n")
    time.sleep(6)
    le(dev, 0.5)
    cmd(dev, "MODO:LOCAL", 0.8)
    t = espera(dev, lambda x: True, 3)
    sb = status_banco(b)
    print(sb)
    ok("1 DevKit parado apos reset", t is not None and t["estado"] == "DESLIGADO" and t["duty"] == 0 and t["rele"] == 0
       and t["alvo"] == 0, str(t))
    ok("1 banco desenergizado e PWM=0", "DESENERGIZADA" in sb and "SEM SINAL" in sb.upper(), "")

    # 2) LIGA e NIVEL:1
    cmd(dev, "LIGA")
    t = espera(dev, lambda x: x["estado"] == "OPERANDO", 6)
    ok("2 DevKit OPERANDO (rele fechado)", t is not None and t["estado"] == "OPERANDO" and t["rele"] == 1, str(t))
    cmd(dev, "NIVEL:1")
    t = espera(dev, lambda x: x["rpm"] > 1200, 15)
    sb = status_banco(b)
    print(sb)
    ok("2 banco PWM_DIRETO valido", "ENTRADA=PWM_DIRETO (valida)" in sb, "")
    ok("2 banco OPERANDO (energizado)", "PLACA OPERANDO" in sb, "")
    m = re.search(r"OP=([\d.]+) Hz", sb)
    ok("2 OP no GPIO6", m is not None and float(m.group(1)) > 5, m.group(0) if m else "")
    ok("2 DevKit rpm valida no GPIO27 (~1500)", t is not None and 1200 < t["rpm"] < 1800 and t["estado"] == "OPERANDO", str(t))

    # 3) NIVEL:2
    cmd(dev, "NIVEL:2")
    t = espera(dev, lambda x: abs(x["rpm"] - 3000) < 200, 20)
    ok("3 NIVEL:2 ~3000 rpm sem SEM_ROTACAO", t is not None and t["estado"] == "OPERANDO" and abs(t["rpm"] - 3000) < 200
       and "SEM_ROTACAO" not in t["falhas"], str(t))

    # 4) DAQ a 20 Hz
    b.reset_input_buffer()
    b.write(b"DAQ:ON\n")
    linhas = [l for l in le(b, 3.0) if l.startswith("DAQ,")]
    b.write(b"DAQ:OFF\n")
    le(b, 0.3)
    campos_ok = bool(linhas) and all(len(l.split(",")) == 14 for l in linhas)
    if len(linhas) >= 2:
        ts = [int(l.split(",")[1]) for l in linhas]
        hz = (len(ts) - 1) * 1000.0 / (ts[-1] - ts[0])
    else:
        hz = 0
    print(linhas[-1] if linhas else "sem DAQ")
    ok("4 DAQ a 20 Hz com 14 campos", campos_ok and 18.0 <= hz <= 22.0, f"{len(linhas)} linhas, {hz:.2f} Hz")

    # 5) OP desligado: SEM_ROTACAO
    cmd(b, "FALHA:OP_ABERTO")
    t = espera(dev, lambda x: x["estado"] == "FALHA", 8)
    ok("5 SEM_ROTACAO com OP ausente", t is not None and t["estado"] == "FALHA" and "SEM_ROTACAO" in t["falhas"], str(t))

    # 6) OP de volta e rearme
    cmd(b, "FALHA:LIMPA")
    time.sleep(1.0)
    cmd(dev, "REARMA")
    t = espera(dev, lambda x: x["estado"] == "DESLIGADO", 3)
    ok("6 rearme volta a DESLIGADO", t is not None and t["estado"] == "DESLIGADO" and t["falhas"] == "", str(t))
    cmd(dev, "LIGA")
    espera(dev, lambda x: x["estado"] == "OPERANDO", 6)
    cmd(dev, "NIVEL:1")
    t = espera(dev, lambda x: x["rpm"] > 1200, 15)
    ok("6 volta a girar apos rearme", t is not None and t["estado"] == "OPERANDO" and t["rpm"] > 1200, str(t))
    cmd(dev, "DESLIGA")
    t = espera(dev, lambda x: x["estado"] == "DESLIGADO" and x["rele"] == 0, 4)
    ok("6 DESLIGA para tudo", t is not None and t["duty"] == 0 and t["rele"] == 0, str(t))

    print("\nSTATS DevKit:")
    print("\n".join(l for l in cmd(dev, "STATS", 0.8) if l.startswith("STATS")))
    falhas = [n for n, c in res if not c]
    print(f"\n{len(res) - len(falhas)}/{len(res)} PASS")
    sys.exit(1 if falhas else 0)


if __name__ == "__main__":
    main()
