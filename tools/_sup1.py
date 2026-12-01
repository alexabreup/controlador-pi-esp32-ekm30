p = 'test/supervisor_s3/src/main.cpp'
s = open(p, encoding='utf-8').read()

def sub(a, b, cnt=1):
    global s
    assert s.count(a) == cnt, (a, s.count(a))
    s = s.replace(a, b)

sub("uint8_t g_nivel = 1;", "uint8_t g_nivel = 0;  // inicia parado: rpm_alvo = 0 até LIGA e NIVEL:n")
sub("uint32_t g_tel_crc_erro = 0;\n",
"""uint32_t g_tel_crc_erro = 0;
uint32_t g_bytes_rx = 0;          // bytes brutos lidos da UART1
uint32_t g_bytes_descartados = 0; // bytes fora de quadro (lixo antes de A5 5A, tipo inválido)
uint32_t g_tel_timeouts = 0;      // vezes em que o TEL deixou de chegar por mais de TEL_TIMEOUT_MS
bool g_lpa_serial = false;        // LPA:ON liga as linhas LPA,... (1 Hz) para a ponte do aplicativo
""")
sub("""    while (Serial1.available()) {
        const uint8_t b = (uint8_t)Serial1.read();
        if (g_rx_idx == 0) { if (b == 0xA5) g_rx[g_rx_idx++] = b; continue; }
        if (g_rx_idx == 1) { if (b == 0x5A) g_rx[g_rx_idx++] = b; else g_rx_idx = (b == 0xA5) ? 1 : 0; continue; }
        if (g_rx_idx == 2) { if (b == 0x81) g_rx[g_rx_idx++] = b; else g_rx_idx = 0; continue; }
        g_rx[g_rx_idx++] = b;
        if (g_rx_idx == cfg::TAM_TEL) { g_rx_idx = 0; processa_tel(); }
    }
    if (g_dev_ok && (millis() - g_tel_ultimo_ms) > cfg::TEL_TIMEOUT_MS) g_dev_ok = false;""",
"""    while (Serial1.available()) {
        const uint8_t b = (uint8_t)Serial1.read();
        g_bytes_rx++;
        if (g_rx_idx == 0) { if (b == 0xA5) g_rx[g_rx_idx++] = b; else g_bytes_descartados++; continue; }
        if (g_rx_idx == 1) {
            if (b == 0x5A) g_rx[g_rx_idx++] = b;
            else { g_bytes_descartados++; g_rx_idx = (b == 0xA5) ? 1 : 0; }
            continue;
        }
        if (g_rx_idx == 2) {
            if (b == 0x81) g_rx[g_rx_idx++] = b;
            else { g_bytes_descartados += 3; g_rx_idx = 0; }
            continue;
        }
        g_rx[g_rx_idx++] = b;
        if (g_rx_idx == cfg::TAM_TEL) { g_rx_idx = 0; processa_tel(); }
    }
    // Timeout do TEL: registra uma vez por interrupção (o diagnóstico continua; nada aqui para o motor)
    if (g_dev_ok && (millis() - g_tel_ultimo_ms) > cfg::TEL_TIMEOUT_MS) { g_dev_ok = false; g_tel_timeouts++; }""")
sub("    if (g_tel_crc_erro",  "    if (g_tel_crc_erro", 0) if False else None
open(p, 'w', encoding='utf-8', newline='\n').write(s)
print('ok')
