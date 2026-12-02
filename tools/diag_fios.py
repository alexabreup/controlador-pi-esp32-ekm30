"""Diagnóstico de fiação DevKit (COM4) -> banco S3 (COM6): GPIO13 (D13)->GPIO7, GPIO25->GPIO5, GPIO6->GPIO27."""
import re
import time

import serial

dev = serial.Serial("COM4", 115200, timeout=0.05)
b = serial.Serial("COM6", 115200, timeout=0.05)


def le(s, seg):
    fim, out = time.time() + seg, []
    while time.time() < fim:
        l = s.readline()
        if l:
            out.append(l.decode(errors="replace").strip())
    return out


def envia(s, t, seg=0.5):
    s.write((t + "\n").encode())
    return le(s, seg)


def ultima_tel():
    l = [x for x in le(dev, 0.4) if re.match(r"^\d+,[A-Z]+,(LOCAL|REMOTO),", x)]
    return l[-1] if l else "?"


envia(b, "FALHA:LIMPA")
envia(dev, "REARMA")
envia(dev, "DESLIGA", 1.0)
time.sleep(1.5)
print("DevKit:", ultima_tel())
print(envia(dev, "SEMMOTOR:ON", 0.6))
envia(dev, "LIGA")
for _ in range(16):
    t = ultima_tel()
    if ",OPERANDO," in t:
        break
print("DevKit:", t)
envia(dev, "NIVEL:1")
for i in range(8):
    time.sleep(0.4)
    print("DevKit:", ultima_tel())
    for l in envia(b, "STATUS", 0.4):
        if "GPIO7" in l or "ENTRADA" in l or "PLACA" in l:
            print("  banco:", l)
envia(dev, "DESLIGA", 1.5)
print(envia(dev, "SEMMOTOR:OFF", 0.6))
print("DevKit:", ultima_tel())
