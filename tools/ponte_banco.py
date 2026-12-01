"""Ponte PC: leva o DAQ do banco de provas (COM6) e o estado LPA do supervisor (COM14) ao aplicativo do DevKit.

O aplicativo é servido pelo DevKit (http://192.168.4.1) e não enxerga as portas seriais do PC. Esta ponte
lê as linhas e as envia por HTTP. Os dados só são EXIBIDOS: nada daqui entra no controle do DevKit.

Uso:  python tools/ponte_banco.py [--banco COM6] [--supervisor COM14] [--url http://192.168.4.1]
O PC precisa estar na rede do DevKit (AP EKM30-Bancada). Use --banco "" ou --supervisor "" para omitir uma porta.
Não rode junto com pio upload/monitor: a porta serial só aceita um programa por vez.
"""
import argparse
import json
import math
import threading
import time
import urllib.request

import serial


def numero(txt):
    """Converte texto em float; 'nan' vira None (ausente)."""
    try:
        v = float(txt)
    except ValueError:
        return None
    return None if math.isnan(v) else v


def envia(url, corpo):
    req = urllib.request.Request(url, data=json.dumps(corpo).encode(), headers={"Content-Type": "application/json"})
    try:
        urllib.request.urlopen(req, timeout=1.0).read()
        return True
    except Exception as e:  # rede fora, DevKit reiniciando etc.
        print(f"[ponte] falha ao enviar {url}: {e}")
        return False


def laco_banco(porta, url, parar):
    # DAQ,timestamp_ms,pwm,cursor,entrada,rpm,op_level,op_hz,vcc_real,vcc_eq,v_motor_eq,ppr,energizada,falha
    with serial.Serial(porta, 115200, timeout=0.2) as s:
        s.write(b"DAQ:ON\n")
        ultimo = 0.0
        while not parar.is_set():
            linha = s.readline().decode(errors="replace").strip()
            if not linha.startswith("DAQ,"):
                continue
            c = linha.split(",")
            if len(c) != 14 or time.time() - ultimo < 0.2:  # envia a ~5 Hz: o DevKit só mostra o último
                continue
            ultimo = time.time()
            corpo = {
                "cursor": numero(c[3]) or 0.0, "entrada": c[4], "rpm_sim": numero(c[5]) or 0.0,
                "op": int(c[6]), "op_hz": numero(c[7]) or 0.0, "vcc_real": numero(c[8]) or 0.0,
                "vcc_eq": numero(c[9]) or 0.0, "v_motor_eq": numero(c[10]) or 0.0,
                "ppr": int(c[11]), "energ": int(c[12]), "falha": c[13],
            }
            pwm = numero(c[2])
            if pwm is not None:
                corpo["pwm"] = pwm
            envia(url + "/api/daq", corpo)
        s.write(b"DAQ:OFF\n")


def laco_supervisor(porta, url, parar):
    # LPA,ms,estado,mu_p,lam_p,mu_q,lam_q,T,dev_ok,uart_sem_retorno,cmd,tel,crc,timeouts
    with serial.Serial(porta, 115200, timeout=0.5) as s:
        s.write(b"LPA:ON\n")
        while not parar.is_set():
            linha = s.readline().decode(errors="replace").strip()
            if not linha.startswith("LPA,"):
                continue
            c = linha.split(",")
            if len(c) != 13:
                continue
            corpo = {"estado": int(c[2]), "dev_ok": int(c[8])}
            for chave, i in (("mu_p", 3), ("lam_p", 4), ("mu_q", 5), ("lam_q", 6), ("temp", 7)):
                v = numero(c[i])
                if v is not None:
                    corpo[chave] = v
            envia(url + "/api/lpa", corpo)
        s.write(b"LPA:OFF\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--banco", default="COM6")
    ap.add_argument("--supervisor", default="COM14")
    ap.add_argument("--url", default="http://192.168.4.1")
    a = ap.parse_args()
    parar = threading.Event()
    fios = []
    if a.banco:
        fios.append(threading.Thread(target=laco_banco, args=(a.banco, a.url, parar), daemon=True))
    if a.supervisor:
        fios.append(threading.Thread(target=laco_supervisor, args=(a.supervisor, a.url, parar), daemon=True))
    for f in fios:
        f.start()
    print(f"[ponte] ativa (banco={a.banco or '-'}, supervisor={a.supervisor or '-'}, url={a.url}). Ctrl+C para sair.")
    try:
        while any(f.is_alive() for f in fios):
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    parar.set()
    for f in fios:
        f.join(timeout=2)


if __name__ == "__main__":
    main()
