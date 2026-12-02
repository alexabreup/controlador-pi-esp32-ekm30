"""Servidor local USB-Web para o aplicativo Electrolux EKM30.

Serve a interface web de `data/` em http://127.0.0.1:8080 e conecta o WebSocket (/ws)
e as rotas /api/* diretamente ao ESP32 DevKit V1 pela porta serial USB (ex.: COM4),
sem precisar trocar a rede Wi-Fi do PC.

Uso:
    python tools/app_usb.py [--porta COM4] [--http 8080] [--sem-navegador]
"""

import argparse
import base64
import hashlib
import http.server
import json
import mimetypes
import os
import re
import socketserver
import struct
import threading
import time
import webbrowser
from pathlib import Path

import serial
import serial.tools.list_ports

ROOT = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT / "data"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

ESTADO_IDS = {
    "DESLIGADO": 0,
    "PARTINDO": 1,
    "OPERANDO": 2,
    "CALIBRACAO": 3,
    "FALHA": 4,
    "EMERGENCIA": 5,
}


def detectar_porta_devkit():
    """Encontra automaticamente o ESP32 DevKit V1 (CP210x ou CH340)."""
    portas = list(serial.tools.list_ports.comports())
    for p in portas:
        desc = f"{p.description} {p.hwid}".upper()
        if "10C4:EA60" in desc or "CP210" in desc:
            return p.device
    for p in portas:
        desc = f"{p.description} {p.hwid}".upper()
        if "1A86:7523" in desc or "CH340" in desc:
            return p.device
    return portas[0].device if portas else "COM4"


def leds_por_estado(estado, bloqueio_s):
    """Espelha o padrão local de LEDs do firmware [verde, amarelo, vermelho]."""
    if estado == "EMERGENCIA":
        return [0, 0, 4]
    if estado == "FALHA":
        return [0, 0, 1]
    if estado == "CALIBRACAO":
        return [0, 3, 0]
    if estado == "PARTINDO":
        return [0, 1, 0]
    if estado == "OPERANDO":
        return [2, 0, 0]
    if bloqueio_s > 0:
        return [0, 3, 0]
    return [1, 0, 0]


class PonteUSB:
    def __init__(self, porta, baud=115200):
        self.porta = porta
        self.baud = baud
        self.lock = threading.Lock()
        self.ser = None
        self.parar = threading.Event()
        self.ws_clientes = set()
        self.ws_lock = threading.Lock()
        self.hist_buf = []
        self.hist_coletando = False
        self.hist_evento = threading.Event()
        self.aviso_ate = 0.0

        self.st = {
            "t": 0,
            "estado": "DESLIGADO",
            "estado_id": 0,
            "falhas": 0,
            "causa": "",
            "aviso": "",
            "emerg": False,
            "sem_motor": False,
            "modo": "LOCAL",
            "rele": False,
            "malha": False,
            "nivel": 0,
            "rpm_alvo": 0.0,
            "rpm": 0.0,
            "rot_valida": False,
            "hz": 0.0,
            "periodo_us": 0.0,
            "bordas_s": 0.0,
            "duty": 0.0,
            "duty_alvo": 0.0,
            "v_cursor": 0.0,
            "integral": 0.0,
            "i_rms": 0.0,
            "i_valida": False,
            "i_sim": False,
            "pi_sat": False,
            "ff": 0.0,
            "dc_v": 1.65,
            "sct_inv": False,
            "adc_taxa_hz": 0.0,
            "adc_bruta_hz": 0.0,
            "adc_n": 0,
            "t_ligado_s": 0.0,
            "bloqueio_s": 0.0,
            "leds": [1, 0, 0],
            "ppr": 1,
            "duty_max": 60.0,
            "rpm_max": 7000.0,
            "i_max": 5.0,
            "kp": 0.005,
            "ki": 0.01,
            "duty_v1": 20.0,
            "duty_v2": 35.0,
            "rpm_v1": 1500.0,
            "rpm_v2": 3000.0,
            "v1_prov": True,
            "v2_prov": True,
            "ff_n": 0,
            "grav_pend": False,
            "pontos_cal": 0,
            "ensaio": 0,
            "ensaio_n": 0,
            "pontos": [],
            "det": {
                "ok": False, "jmin": 0, "jmed": 0, "jmax": 0, "wcet": 0,
                "atraso": 0, "perd": 0, "ciclos": 0, "perd_tot": 0,
                "wcet_tot": 0, "jmin_tot": 0, "jmax_tot": 0, "pulados": 0,
            },
            "uart": {
                "cmd": 0, "crc": 0, "tipo": 0, "rep": 0, "perd": 0,
                "tel": 0, "resp": 0, "resp_max": 0, "resp_late": 0,
                "bytes": 0, "desc": 0, "err": 0, "idade_ms": -1, "timeout_ms": 150,
            },
            "bomba": {
                "on": False, "ms": 0, "dose": 0, "conc": 0,
                "abort": 0, "rej": 0, "neg": 0, "lim": 0,
            },
            "disparo": "TIMER_HW",
            "rede": "USB",
            "ip": porta,
        }
        self.daq_ext = None
        self.daq_ts = 0.0
        self.lpa_ext = None
        self.lpa_ts = 0.0

    def iniciar(self):
        self.ser = serial.Serial(self.porta, self.baud, timeout=0.15)
        time.sleep(0.25)
        self.escrever_linha("STATUS")
        self.escrever_linha("STATS")
        threading.Thread(target=self._loop_leitura, daemon=True).start()
        threading.Thread(target=self._loop_poll, daemon=True).start()

    def fechar(self):
        self.parar.set()
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

    def escrever_linha(self, texto):
        with self.lock:
            if not self.ser or not self.ser.is_open:
                return False
            try:
                self.ser.write((texto + "\n").encode("ascii", errors="ignore"))
                self.ser.flush()
            except Exception:
                return False  # a thread de leitura detecta a queda e reabre a porta
            return True

    def snapshot_json(self):
        with self.lock:
            if self.aviso_ate and time.time() > self.aviso_ate:
                self.st["aviso"] = ""
                self.aviso_ate = 0.0
            out = json.loads(json.dumps(self.st))
            agora = time.time()
            if self.daq_ext is not None:
                d = dict(self.daq_ext)
                d["idade_ms"] = int((agora - self.daq_ts) * 1000)
                out["daq"] = d
            if self.lpa_ext is not None:
                l = dict(self.lpa_ext)
                l["idade_ms"] = int((agora - self.lpa_ts) * 1000)
                out["lpa"] = l
            return json.dumps(out, separators=(",", ":"))

    def processar_cmd_json(self, payload):
        cmd = str(payload.get("cmd", "")).strip()
        val = payload.get("valor", 0)
        if cmd == "hb":
            return True, ""

        mapa = {
            "liga": lambda _: "LIGA",
            "desliga": lambda _: "DESLIGA",
            "nivel": lambda v: f"NIVEL:{int(round(float(v)))}",
            "rpm": lambda v: f"RPM:{float(v):.1f}",
            "duty": lambda v: f"DUTY:{float(v):.1f}",
            "cal": lambda v: "CAL:ON" if float(v) > 0 else "CAL:OFF",
            "salva_v1": lambda _: "SALVA:V1",
            "salva_v2": lambda _: "SALVA:V2",
            "ponto": lambda _: "PONTO",
            "ff_salva": lambda _: "FF:SALVA",
            "ff_limpa": lambda _: "FF:LIMPA",
            "ppr": lambda v: f"PPR:{int(round(float(v)))}",
            "duty_max": lambda v: f"DUTY_MAX:{float(v):.1f}",
            "rpm_max": lambda v: f"RPM_MAX:{float(v):.0f}",
            "i_max": lambda v: f"IMAX:{float(v):.2f}",
            "kp": lambda v: f"KP:{float(v):.5f}",
            "ki": lambda v: f"KI:{float(v):.5f}",
            "emerg": lambda _: "EMERG",
            "rearma": lambda _: "REARMA",
            "sem_motor": lambda v: "SEMMOTOR:ON" if float(v) > 0 else "SEMMOTOR:OFF",
            "modo": lambda v: "MODO:REMOTO" if float(v) > 0 else "MODO:LOCAL",
            "dose": lambda v: f"DOSE:{int(round(float(v)))}",
            "degrau": lambda v: f"DEGRAU:{float(v):.0f}",
            "stats_zera": lambda _: "STATS:ZERA",
        }
        if cmd not in mapa:
            return False, f"comando desconhecido: {cmd}"

        try:
            linha = mapa[cmd](val)
        except Exception:
            return False, "valor invalido"

        ok = self.escrever_linha(linha)
        if ok:
            if cmd == "duty":
                with self.lock:
                    self.st["duty_alvo"] = float(val)
            # Atualiza parâmetros após comandos de configuração
            if cmd not in ("duty", "emerg"):
                threading.Timer(0.15, lambda: self.escrever_linha("STATUS")).start()
            return True, "ok"
        return False, "porta USB fechada"

    def obter_histograma_csv(self):
        self.hist_buf = []
        self.hist_coletando = True
        self.hist_evento.clear()
        self.escrever_linha("STATS:HIST")
        self.hist_evento.wait(timeout=2.0)
        self.hist_coletando = False
        if not self.hist_buf:
            return None
        return "\n".join(self.hist_buf) + "\n"

    def registrar_ws(self, conn):
        with self.ws_lock:
            self.ws_clientes.add(conn)
        self._enviar_ws_um(conn, self.snapshot_json())

    def remover_ws(self, conn):
        with self.ws_lock:
            self.ws_clientes.discard(conn)

    def _enviar_ws_um(self, conn, texto):
        dados = texto.encode("utf-8")
        n = len(dados)
        if n < 126:
            cab = struct.pack("!BB", 0x81, n)
        elif n < 65536:
            cab = struct.pack("!BBH", 0x81, 126, n)
        else:
            cab = struct.pack("!BBQ", 0x81, 127, n)
        try:
            conn.sendall(cab + dados)
        except Exception:
            self.remover_ws(conn)

    def broadcast_telemetria(self):
        msg = self.snapshot_json()
        with self.ws_lock:
            alvos = list(self.ws_clientes)
        for c in alvos:
            self._enviar_ws_um(c, msg)

    def _loop_poll(self):
        tick = 0
        while not self.parar.is_set():
            time.sleep(2.0)
            if self.parar.is_set():
                break
            self.escrever_linha("STATUS")
            tick += 1
            if tick % 2 == 0:
                self.escrever_linha("STATS")

    def _reabrir_porta(self):
        """A USB caiu (reset do DevKit ou ruido do motor): fecha e tenta reabrir a cada 1 s."""
        with self.lock:
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
        print(f"[app_usb] porta {self.porta} perdida; tentando reabrir...", flush=True)
        while not self.parar.is_set():
            time.sleep(1.0)
            try:
                novo = serial.Serial(self.porta, self.baud, timeout=0.15)
            except Exception:
                continue
            with self.lock:
                self.ser = novo
            print(f"[app_usb] porta {self.porta} reaberta", flush=True)
            time.sleep(0.25)
            self.escrever_linha("STATUS")
            return

    def _loop_leitura(self):
        while not self.parar.is_set():
            try:
                if self.ser is None or not self.ser.is_open:
                    raise serial.SerialException("porta fechada")
                raw = self.ser.readline()
            except Exception:
                self._reabrir_porta()
                continue
            if not raw:
                continue
            linha = raw.decode("utf-8", errors="replace").strip()
            if not linha:
                continue
            # Diagnóstico: reinício do ESP32 aparece no terminal do app
            if any(k in linha for k in ("rst:", "Brownout", "Guru Meditation", "ets ", "Backtrace", "ERRO")):
                print(f"[app_usb] DevKit: {linha}", flush=True)
            try:
                self._tratar_linha(linha)
            except Exception as exc:  # uma linha malformada não pode matar a thread de leitura
                print(f"[app_usb] linha ignorada ({exc}): {linha[:120]}", flush=True)

    def _tratar_linha(self, linha):
        # Histograma CSV
        if self.hist_coletando:
            if linha.startswith("classe,jitter_inicio_us"):
                self.hist_buf = [linha]
                return
            if self.hist_buf and re.match(r"^\d+,-?\d+,-?\d+,\d+$", linha):
                self.hist_buf.append(linha)
                if len(self.hist_buf) >= 65:
                    self.hist_evento.set()
                return

        # 1) Linha CSV 4 Hz: ms,estado,modo,rele,nivel,rpm_alvo,rpm,duty,v_cursor,hz,periodo_us,i_rms_a,t_ligado_s,bloqueio_s,falhas
        if re.match(r"^\d+,[A-Z]+,(LOCAL|REMOTO),", linha):
            c = linha.split(",")
            if len(c) >= 15:
                with self.lock:
                    est_nome = c[1]
                    i_txt = c[11].lower()
                    i_val = i_txt not in ("nan", "inf", "-inf", "")
                    i_num = float(c[11]) if i_val else 0.0
                    duty = float(c[7])
                    hz = float(c[9])
                    bloq = float(c[13])
                    self.st["t"] = int(c[0])
                    self.st["estado"] = est_nome
                    self.st["estado_id"] = ESTADO_IDS.get(est_nome, 0)
                    self.st["modo"] = c[2]
                    self.st["rele"] = c[3] == "1"
                    self.st["nivel"] = int(c[4])
                    self.st["rpm_alvo"] = float(c[5])
                    self.st["rpm"] = float(c[6])
                    self.st["duty"] = duty
                    if est_nome != "CALIBRACAO":
                        self.st["duty_alvo"] = duty
                    self.st["v_cursor"] = float(c[8])
                    self.st["hz"] = hz
                    self.st["periodo_us"] = float(c[10])
                    self.st["bordas_s"] = round(hz)
                    self.st["i_rms"] = i_num
                    self.st["i_valida"] = i_val
                    self.st["t_ligado_s"] = float(c[12])
                    self.st["bloqueio_s"] = bloq
                    self.st["causa"] = c[14]
                    self.st["emerg"] = est_nome == "EMERGENCIA"
                    self.st["leds"] = leds_por_estado(est_nome, bloq)
                self.broadcast_telemetria()
            return

        # 2) AVISO
        if linha.startswith("AVISO:"):
            with self.lock:
                self.st["aviso"] = linha[6:].strip()
                self.aviso_ate = time.time() + 6.0
            return

        # 3) STATUS (3 linhas)
        if linha.startswith("STATUS:"):
            with self.lock:
                self.st["malha"] = "[PI]" in linha
                self.st["sem_motor"] = "[TESTE SEM MOTOR]" in linha
                self.st["rot_valida"] = "(invalida)" not in linha
            return

        m = re.search(r"Kp=([\d.]+)\s+Ki=([\d.]+)\s+ppr=(\d+)\s+duty_max=([\d.]+)%\s+rpm_max=([\d.]+)\s+i_max=([\d.]+)A", linha)
        if m:
            with self.lock:
                self.st["kp"] = float(m.group(1))
                self.st["ki"] = float(m.group(2))
                self.st["ppr"] = int(m.group(3))
                self.st["duty_max"] = float(m.group(4))
                self.st["rpm_max"] = float(m.group(5))
                self.st["i_max"] = float(m.group(6))
                self.st["grav_pend"] = "[GRAVACAO PENDENTE" in linha
            return

        m = re.search(r"V1=([\d.]+)rpm/([\d.]+)%(.*?)V2=([\d.]+)rpm/([\d.]+)%(.*?)ff=(\d+)", linha)
        if m:
            with self.lock:
                self.st["rpm_v1"] = float(m.group(1))
                self.st["duty_v1"] = float(m.group(2))
                self.st["v1_prov"] = "provisorio" in m.group(3)
                self.st["rpm_v2"] = float(m.group(4))
                self.st["duty_v2"] = float(m.group(5))
                self.st["v2_prov"] = "provisorio" in m.group(6)
                self.st["ff_n"] = int(m.group(7))
            return

        # 4) STATS
        m = re.search(r"jitter min/med/max = (-?\d+)/(-?\d+)/(-?\d+) us, atraso max = (\d+) us, WCET = (\d+) us, prazos perdidos = (\d+)", linha)
        if m:
            with self.lock:
                d = self.st["det"]
                d["ok"] = True
                d["jmin"], d["jmed"], d["jmax"] = int(m.group(1)), int(m.group(2)), int(m.group(3))
                d["atraso"], d["wcet"], d["perd"] = int(m.group(4)), int(m.group(5)), int(m.group(6))
            return

        if linha.startswith("STATS disparo do controle:"):
            with self.lock:
                self.st["disparo"] = linha.split(":", 1)[1].strip()
            return

        m = re.search(r"ciclos=(\d+) jitter min/max=(-?\d+)/(-?\d+) us WCET=(\d+) us prazos perdidos=(\d+) ciclos pulados=(\d+)", linha)
        if m:
            with self.lock:
                d = self.st["det"]
                d["ciclos"], d["jmin_tot"], d["jmax_tot"] = int(m.group(1)), int(m.group(2)), int(m.group(3))
                d["wcet_tot"], d["perd_tot"], d["pulados"] = int(m.group(4)), int(m.group(5)), int(m.group(6))
            return

        m = re.search(r"bytes_rx=(\d+) descartados=(\d+) erros_uart=(\d+)", linha)
        if m:
            with self.lock:
                u = self.st["uart"]
                u["bytes"], u["desc"], u["err"] = int(m.group(1)), int(m.group(2)), int(m.group(3))
            return

        m = re.search(r"cmd=(\d+) crc=(\d+) tipo=(\d+) rep=(\d+) perdidos=(\d+) tel=(\d+) resp=(\d+) us \(max (\d+), >2ms: (\d+)\)", linha)
        if m:
            with self.lock:
                u = self.st["uart"]
                u["cmd"], u["crc"], u["tipo"], u["rep"], u["perd"], u["tel"] = [int(m.group(i)) for i in range(1, 7)]
                u["resp"], u["resp_max"], u["resp_late"] = int(m.group(7)), int(m.group(8)), int(m.group(9))
            return

        m = re.search(r"acumulado=(\d+) ms, doses=(\d+) concluidas=(\d+) abortadas=(\d+) rejeitadas=(\d+) negadas=(\d+) limitadas=(\d+)", linha)
        if m:
            with self.lock:
                b = self.st["bomba"]
                b["ms"], b["dose"], b["conc"], b["abort"], b["rej"], b["neg"], b["lim"] = [int(m.group(i)) for i in range(1, 8)]
                b["on"] = "[LIGADA]" in linha
            return

        m = re.search(r"adc_taxa_hz=([\d.]+) Hz efetiva.*bruta ([\d.]+) Hz.*N=(\d+)", linha)
        if m:
            with self.lock:
                self.st["adc_taxa_hz"] = float(m.group(1))
                self.st["adc_bruta_hz"] = float(m.group(2))
                self.st["adc_n"] = int(m.group(3))
            return


def ler_frame_ws(conn):
    """Lê um frame WebSocket RFC 6455 (texto/ping/close)."""
    def recvn(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)

    hdr = recvn(2)
    if not hdr:
        return None, None
    opcode = hdr[0] & 0x0F
    masked = (hdr[1] & 0x80) != 0
    length = hdr[1] & 0x7F
    if length == 126:
        ext = recvn(2)
        if not ext:
            return None, None
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = recvn(8)
        if not ext:
            return None, None
        length = struct.unpack("!Q", ext)[0]
    mask = recvn(4) if masked else b""
    if masked and not mask:
        return None, None
    payload = recvn(length) if length > 0 else b""
    if payload is None:
        return None, None
    if masked:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return opcode, payload


def criar_handler(ponte):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, code, obj):
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _ler_json(self):
            n = int(self.headers.get("Content-Length", "0") or "0")
            if n <= 0 or n > 65536:
                return None
            try:
                return json.loads(self.rfile.read(n).decode("utf-8"))
            except Exception:
                return None

        def do_GET(self):
            path = self.path.split("?", 1)[0]

            # Upgrade WebSocket em /ws
            if path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
                key = self.headers.get("Sec-WebSocket-Key", "")
                accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
                resp = (
                    "HTTP/1.1 101 Switching Protocols\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
                )
                self.connection.sendall(resp.encode("ascii"))
                ponte.registrar_ws(self.connection)
                try:
                    while True:
                        op, payload = ler_frame_ws(self.connection)
                        if op is None or op == 0x8:
                            break
                        if op == 0x9:  # ping -> pong
                            self.connection.sendall(struct.pack("!BB", 0x8A, len(payload)) + payload)
                            continue
                        if op == 0x1:  # texto JSON
                            try:
                                j = json.loads(payload.decode("utf-8"))
                            except Exception:
                                continue
                            cmd = j.get("cmd", "")
                            ok, msg = ponte.processar_cmd_json(j)
                            if cmd != "hb":
                                ack = json.dumps({"ack": cmd, "ok": ok, "msg": msg})
                                ponte._enviar_ws_um(self.connection, ack)
                except Exception:
                    pass
                finally:
                    ponte.remover_ws(self.connection)
                return

            if path == "/api/status":
                body = ponte.snapshot_json().encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/hist":
                csv = ponte.obter_histograma_csv()
                if not csv:
                    self.send_error(404, "Histograma indisponivel")
                    return
                body = csv.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/degrau.csv":
                self.send_error(404, "Download de degrau requer acesso HTTP direto ao ESP32")
                return

            # Arquivos estáticos de data/
            rel = "index.html" if path in ("", "/") else path.lstrip("/")
            alvo = (DATA_DIR / rel).resolve()
            if not str(alvo).startswith(str(DATA_DIR.resolve())) or not alvo.is_file():
                self.send_error(404, "Nao encontrado")
                return
            mime, _ = mimetypes.guess_type(str(alvo))
            body = alvo.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", mime or "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            dados = self._ler_json()
            if dados is None:
                self._json(400, {"ok": False, "msg": "json invalido"})
                return
            if path == "/api/cmd":
                ok, msg = ponte.processar_cmd_json(dados)
                self._json(200 if ok else 400, {"ok": ok, "msg": msg})
                return
            if path == "/api/daq":
                with ponte.lock:
                    ponte.daq_ext = dados
                    ponte.daq_ts = time.time()
                self._json(200, {"ok": True, "msg": "ok"})
                return
            if path == "/api/lpa":
                with ponte.lock:
                    ponte.lpa_ext = dados
                    ponte.lpa_ts = time.time()
                self._json(200, {"ok": True, "msg": "ok"})
                return
            if path == "/api/wifi":
                self._json(400, {"ok": False, "msg": "Configuracao Wi-Fi exige acesso pela rede do ESP32 (192.168.4.1)"})
                return
            self._json(404, {"ok": False, "msg": "rota desconhecida"})

    return Handler


class ThreadedTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser(description="Acesso ao aplicativo Electrolux EKM30 via cabo USB.")
    ap.add_argument("--porta", default="", help="Porta COM do ESP32 DevKit V1 (ex.: COM4). Vazio = auto.")
    ap.add_argument("--http", type=int, default=8080, help="Porta HTTP local (padrão: 8080).")
    ap.add_argument("--sem-navegador", action="store_true", help="Não abre o navegador automaticamente.")
    args = ap.parse_args()

    porta = args.porta or detectar_porta_devkit()
    ponte = PonteUSB(porta)
    ponte.iniciar()

    url = f"http://127.0.0.1:{args.http}"
    srv = ThreadedTCPServer(("127.0.0.1", args.http), criar_handler(ponte))
    print(f"[EKM30 USB] Conectado ao DevKit V1 em {porta} (115200 bps)")
    print(f"[EKM30 USB] Aplicativo disponivel em {url}")

    if not args.sem_navegador:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        ponte.fechar()


if __name__ == "__main__":
    main()
