"""Ponte USB temporaria entre o S3 e o DevKit."""
import serial
import time

S3 = "COM14"
DEVKIT = "COM4"

with serial.Serial(S3, 115200, timeout=0.1) as s3, serial.Serial(DEVKIT, 115200, timeout=0.1) as devkit:
    print(f"ponte USB ativa: {S3} <-> {DEVKIT}")
    while True:
        linha = s3.readline()
        if linha:
            texto = linha.decode(errors="replace").strip()
            print(f"S3: {texto}")
            if texto == "USB_PING":
                devkit.write(b"USB_PING\n")
                devkit.flush()
        resposta = devkit.readline()
        if resposta:
            print(f"DevKit: {resposta.decode(errors='replace').strip()}")
        time.sleep(0.001)
