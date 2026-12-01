#include "web.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/timers.h>
#include <string.h>

#include "bomba.h"
#include "config.h"
#include "controle.h"
#include "corrente.h"
#include "ensaio.h"
#include "persist.h"
#include "pwm_vr1.h"
#include "remoto.h"
#include "seguranca.h"

namespace web {

namespace {

constexpr char TIPO_JSON[] = "application/json";
constexpr char TIPO_CSV[] = "text/csv";
constexpr float MS_POR_S = 1000.0f;

struct Estado {
    AsyncWebServer servidor{cfg::WEB_PORTA};
    AsyncWebSocket ws{cfg::WS_CAMINHO};
    bool modo_sta = false;
    uint32_t ultima_telemetria_ms = 0;
    TimerHandle_t timer_reinicio = nullptr;
};

Estado& estado() {
    static Estado e;
    return e;
}

// ---------------------------------------------------------------------------
// Dados externos só para EXIBIÇÃO (nunca entram no controle): última amostra do DAQ do banco de provas
// (COM6) e último estado do supervisor LPA (COM14). Chegam por POST de tools/ponte_banco.py.
// ---------------------------------------------------------------------------
struct DaqExterno {
    bool tem = false;
    uint32_t recebido_ms = 0;
    float pwm = NAN, cursor = 0, rpm_sim = 0, op_hz = 0, vcc_real = 0, vcc_eq = 0, v_motor_eq = 0;
    bool op_nivel = false, energizada = false;
    uint8_t ppr = 1;
    char entrada[16] = "";
    char falha[24] = "";
};

struct LpaExterno {
    bool tem = false;
    uint32_t recebido_ms = 0;
    float mu_p = NAN, lam_p = NAN, mu_q = NAN, lam_q = NAN, temp = NAN;
    uint8_t estado = 0;
    bool dev_ok = false;
};

struct Externos {
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    DaqExterno daq;
    LpaExterno lpa;
};

Externos& externos() {
    static Externos e;
    return e;
}

const char* NOMES_LPA[] = {"NIVEL0", "P_RISCO", "PQ_RISCO", "Q_CRITICO", "Q_CONTRADICAO", "P_CONTRADICAO",
                           "P_CRITICO", "FALHA"};

// ---------------------------------------------------------------------------
// JSON de telemetria
// ---------------------------------------------------------------------------

void montar_status(JsonDocument& d) {
    const seguranca::Status st = seguranca::status();
    const persist::Parametros p = persist::obter();
    const controle::Estatisticas es = controle::estatisticas();
    const remoto::Contadores u = remoto::contadores();
    const corrente::Medida cor = corrente::ler();
    char falhas[96];
    seguranca::texto_falhas(st.falhas, falhas, sizeof(falhas));

    d["t"] = millis();
    d["estado"] = seguranca::nome_estado(st.estado);
    d["estado_id"] = static_cast<uint8_t>(st.estado);
    d["falhas"] = st.falhas;
    d["causa"] = falhas;
    d["aviso"] = st.aviso != nullptr ? st.aviso : "";
    d["emerg"] = st.estado == seguranca::Estado::EMERGENCIA;
    d["sem_motor"] = st.sem_motor;
    d["modo"] = st.modo_remoto ? "REMOTO" : "LOCAL";
    d["web_override_remoto"] = st.web_override_remoto;
    d["rele"] = st.rele_fechado;
    d["malha"] = st.malha_fechada;
    d["nivel"] = st.nivel;
    d["pulse"] = st.pulse_ativo;
    d["rpm_alvo"] = st.rpm_alvo;
    d["rpm"] = st.rpm;
    d["rot_valida"] = st.rot_valida;
    d["hz"] = st.hz;
    d["periodo_us"] = st.periodo_us;
    d["bordas_s"] = st.bordas_por_s;
    d["duty"] = st.duty_atual;
    d["duty_alvo"] = st.duty_alvo;
    d["v_cursor"] = pwm_vr1::tensao_cursor(st.duty_atual);
    d["integral"] = st.integral;
    d["i_rms"] = st.i_rms_a;
    d["i_valida"] = cor.valida;
    d["i_sim"] = cor.simulada;       // true: corrente e DC do SCT SIMULADOS (BANCO_DE_PROVAS)
    d["pi_sat"] = st.pi_saturado;
    d["ff"] = st.ff_duty;
    d["dc_v"] = cor.dc_v;
    d["sct_inv"] = cor.valida && cor.sct_invalido;
    d["adc_taxa_hz"] = cor.adc_taxa_hz;
    d["adc_bruta_hz"] = cor.adc_taxa_bruta_hz;
    d["adc_n"] = cor.janela_n;
    d["t_ligado_s"] = static_cast<float>(st.ligado_ms) / MS_POR_S;
    d["bloqueio_s"] = static_cast<float>(st.bloqueio_ms) / MS_POR_S;
    JsonArray l = d["leds"].to<JsonArray>();
    for (uint8_t i = 0; i < 3; i++) l.add(st.leds[i]);

    d["ppr"] = p.ppr;
    d["duty_max"] = p.duty_max;
    d["rpm_max"] = p.rpm_max;
    d["i_max"] = p.i_max_a;
    d["kp"] = p.kp;
    d["ki"] = p.ki;
    d["duty_v1"] = p.duty_v1;
    d["duty_v2"] = p.duty_v2;
    d["rpm_v1"] = p.rpm_v1;
    d["rpm_v2"] = p.rpm_v2;
    d["v1_prov"] = !p.v1_calibrada;
    d["v2_prov"] = !p.v2_calibrada;
    d["ff_n"] = p.ff_n;
    d["grav_pend"] = persist::ha_pendentes();  // há parâmetros só na RAM, esperando o estado DESLIGADO
    d["pontos_cal"] = st.pontos_cal;
    d["ensaio"] = st.ensaio;
    d["ensaio_n"] = st.ensaio_amostras;
    if (st.pontos_cal > 0) {
        JsonArray pts = d["pontos"].to<JsonArray>();
        for (uint8_t i = 0; i < st.pontos_cal; i++) {
            JsonArray par = pts.add<JsonArray>();
            par.add(st.pontos[i].duty);
            par.add(st.pontos[i].rpm);
        }
    }

    JsonObject det = d["det"].to<JsonObject>();
    det["ok"] = es.tem_janela;
    det["jmin"] = es.janela.jitter_min_us;
    det["jmed"] = es.janela.jitter_medio_us;
    det["jmax"] = es.janela.jitter_max_us;
    det["wcet"] = es.janela.wcet_us;
    det["atraso"] = es.janela.atraso_max_us;
    det["perd"] = es.janela.prazos_perdidos;
    det["ciclos"] = es.ciclos_total;
    det["perd_tot"] = es.prazos_perdidos_total;
    det["wcet_tot"] = es.wcet_total_us;
    det["jmin_tot"] = es.jitter_min_total_us;
    det["jmax_tot"] = es.jitter_max_total_us;
    det["pulados"] = es.ciclos_pulados;

    JsonObject uart = d["uart"].to<JsonObject>();
    uart["cmd"] = u.cmd_ok;
    uart["crc"] = u.crc_erro;
    uart["tipo"] = u.tipo_erro;
    uart["rep"] = u.seq_repetida;
    uart["perd"] = u.cmd_perdidos;
    uart["tel"] = u.tel_enviados;
    uart["resp"] = u.resp_ultima_us;
    uart["resp_max"] = u.resp_max_us;
    uart["resp_late"] = u.resp_acima_prazo;
    uart["bytes"] = u.bytes_rx;
    uart["desc"] = u.bytes_descartados;
    uart["err"] = u.erros_uart;
    {
        const remoto::UltimoCmd ult = remoto::ler();
        // ms desde o último CMD válido (-1 = nenhum CMD desde o boot). Acima de 150 ms = timeout de comunicação.
        uart["idade_ms"] = ult.recebido ? static_cast<int32_t>(millis() - ult.t_rx_ms) : -1;
        uart["timeout_ms"] = cfg::UART_PRAZO_CMD_MS;
    }

    {
        Externos& ex = externos();
        DaqExterno dq;
        LpaExterno lp;
        portENTER_CRITICAL(&ex.trava);
        dq = ex.daq;
        lp = ex.lpa;
        portEXIT_CRITICAL(&ex.trava);
        const uint32_t agora = millis();
        if (dq.tem) {
            JsonObject o = d["daq"].to<JsonObject>();
            o["idade_ms"] = agora - dq.recebido_ms;
            if (!isnan(dq.pwm)) o["pwm"] = dq.pwm;
            o["cursor"] = dq.cursor;
            o["entrada"] = dq.entrada;
            o["rpm_sim"] = dq.rpm_sim;
            o["op"] = dq.op_nivel ? 1 : 0;
            o["op_hz"] = dq.op_hz;
            o["vcc_real"] = dq.vcc_real;
            o["vcc_eq"] = dq.vcc_eq;
            o["v_motor_eq"] = dq.v_motor_eq;
            o["ppr"] = dq.ppr;
            o["energ"] = dq.energizada;
            o["falha"] = dq.falha;
        }
        if (lp.tem) {
            JsonObject o = d["lpa"].to<JsonObject>();
            o["idade_ms"] = agora - lp.recebido_ms;
            if (!isnan(lp.mu_p)) o["mu_p"] = lp.mu_p;
            if (!isnan(lp.lam_p)) o["lam_p"] = lp.lam_p;
            if (!isnan(lp.mu_q)) o["mu_q"] = lp.mu_q;
            if (!isnan(lp.lam_q)) o["lam_q"] = lp.lam_q;
            if (!isnan(lp.temp)) o["temp"] = lp.temp;
            o["estado"] = lp.estado < 8 ? NOMES_LPA[lp.estado] : "?";
            o["estado_id"] = lp.estado;
            o["dev_ok"] = lp.dev_ok;
        }
    }

    const bomba::Info bi = bomba::ler();
    JsonObject bm = d["bomba"].to<JsonObject>();
    bm["on"] = bi.ligada;
    bm["ms"] = bi.acumulado_ms;
    bm["dose"] = bi.iniciadas;
    bm["conc"] = bi.concluidas;
    bm["abort"] = bi.abortadas;
    bm["rej"] = bi.rejeitadas;
    bm["neg"] = bi.negadas;
    bm["lim"] = bi.limitadas;

    d["disparo"] = controle::disparo();
    d["rede"] = estado().modo_sta ? "STA" : "AP";
    d["ip"] = estado().modo_sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
}

// ---------------------------------------------------------------------------
// Interpretação de comandos JSON (WebSocket e REST)
// ---------------------------------------------------------------------------

bool valida_faixa(float v, float minimo, float maximo) {
    return v >= minimo && v <= maximo;
}

/** Converte {"cmd":"...","valor":x} em comando para a fila. msg recebe o motivo de erro. */
bool processar_comando(JsonVariantConst j, const char*& msg) {
    msg = "";
    const char* cmd = j["cmd"] | "";
    const float valor = j["valor"] | 0.0f;

    if (strcmp(cmd, "hb") == 0) {
        seguranca::heartbeat();
        return true;
    }

    struct Mapa {
        const char* nome;
        seguranca::TipoCmd tipo;
    };
    static const Mapa mapa[] = {
        {"liga", seguranca::TipoCmd::LIGA},           {"desliga", seguranca::TipoCmd::DESLIGA},
        {"nivel", seguranca::TipoCmd::NIVEL},         {"pulse", seguranca::TipoCmd::PULSE},
        {"rpm", seguranca::TipoCmd::RPM},
        {"duty", seguranca::TipoCmd::DUTY},           {"cal", seguranca::TipoCmd::CAL},
        {"salva_v1", seguranca::TipoCmd::SALVA_V1},   {"salva_v2", seguranca::TipoCmd::SALVA_V2},
        {"ppr", seguranca::TipoCmd::PPR},             {"duty_max", seguranca::TipoCmd::DUTY_MAX},
        {"rpm_max", seguranca::TipoCmd::RPM_MAX},     {"i_max", seguranca::TipoCmd::I_MAX},
        {"kp", seguranca::TipoCmd::KP},               {"ki", seguranca::TipoCmd::KI},
        {"emerg", seguranca::TipoCmd::EMERG},         {"rearma", seguranca::TipoCmd::REARMA},
        {"sem_motor", seguranca::TipoCmd::SEM_MOTOR}, {"modo", seguranca::TipoCmd::MODO},
        {"dose", seguranca::TipoCmd::DOSE},           {"degrau", seguranca::TipoCmd::DEGRAU},       {"ponto", seguranca::TipoCmd::PONTO},
        {"ff_salva", seguranca::TipoCmd::FF_SALVA},   {"ff_limpa", seguranca::TipoCmd::FF_LIMPA},
        {"stats_zera", seguranca::TipoCmd::STATS_ZERA},
        {"devolve_s3", seguranca::TipoCmd::DEVOLVE_S3},
    };

    seguranca::Comando c = {seguranca::TipoCmd::LIGA, valor, true};
    bool achou = false;
    for (const Mapa& m : mapa) {
        if (strcmp(cmd, m.nome) == 0) {
            c.tipo = m.tipo;
            achou = true;
            break;
        }
    }
    if (!achou) {
        msg = "comando desconhecido";
        return false;
    }

    // Validação de faixa na borda (a segurança valida de novo)
    if (c.tipo == seguranca::TipoCmd::NIVEL && !valida_faixa(valor, 0, cfg::NIVEL_MAX)) {
        msg = "nivel fora da faixa";
        return false;
    }
    if ((c.tipo == seguranca::TipoCmd::RPM || c.tipo == seguranca::TipoCmd::DEGRAU) &&
        !valida_faixa(valor, 0, cfg::RPM_MAX_ABS)) {
        msg = "rpm fora da faixa";
        return false;
    }
    if (c.tipo == seguranca::TipoCmd::DOSE && !valida_faixa(valor, 0, 65535)) {
        msg = "dose fora da faixa";
        return false;
    }
    if (c.tipo == seguranca::TipoCmd::DUTY && !valida_faixa(valor, 0, cfg::DUTY_TETO_ABSOLUTO)) {
        msg = "duty fora da faixa";
        return false;
    }
    if (!seguranca::enviar(c)) {
        msg = "fila cheia";
        return false;
    }
    return true;
}

void responde_json(AsyncWebServerRequest* r, int codigo, bool ok, const char* msg) {
    JsonDocument d;
    d["ok"] = ok;
    d["msg"] = msg;
    String s;
    serializeJson(d, s);
    r->send(codigo, TIPO_JSON, s);
}

// ---------------------------------------------------------------------------
// Corpo de POST (acumulado em _tempObject, liberado pela biblioteca)
// ---------------------------------------------------------------------------

void acumula_corpo(AsyncWebServerRequest* r, uint8_t* dados, size_t len, size_t indice, size_t total) {
    if (total == 0 || total > cfg::WEB_CORPO_MAX) return;  // o handler responderá 400
    if (indice == 0) r->_tempObject = calloc(total + 1, 1);
    if (r->_tempObject == nullptr) return;
    memcpy(static_cast<uint8_t*>(r->_tempObject) + indice, dados, len);
}

const char* corpo(AsyncWebServerRequest* r) {
    return static_cast<const char*>(r->_tempObject);
}

// ---------------------------------------------------------------------------
// WebSocket
// ---------------------------------------------------------------------------

void envia_status_a(AsyncWebSocketClient* cliente) {
    JsonDocument d;
    montar_status(d);
    String s;
    serializeJson(d, s);
    cliente->text(s);
}

void ao_evento_ws(AsyncWebSocket*, AsyncWebSocketClient* cliente, AwsEventType tipo, void* arg,
                  uint8_t* dados, size_t len) {
    if (tipo == WS_EVT_CONNECT) {
        envia_status_a(cliente);
        return;
    }
    if (tipo != WS_EVT_DATA) return;

    const AwsFrameInfo* info = static_cast<const AwsFrameInfo*>(arg);
    // Aceita apenas mensagens de texto completas em um único quadro
    if (!info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT) return;

    JsonDocument entrada;
    if (deserializeJson(entrada, reinterpret_cast<const char*>(dados), len) != DeserializationError::Ok) {
        return;
    }
    const char* msg = "";
    const bool ok = processar_comando(entrada.as<JsonVariantConst>(), msg);
    const char* cmd = entrada["cmd"] | "";
    if (strcmp(cmd, "hb") == 0 && ok) return;  // heartbeat não gera resposta

    JsonDocument ack;
    ack["ack"] = cmd;
    ack["ok"] = ok;
    ack["msg"] = msg;
    String s;
    serializeJson(ack, s);
    cliente->text(s);
}

// ---------------------------------------------------------------------------
// Wi-Fi
// ---------------------------------------------------------------------------

/** Tenta a rede local salva na NVS. Espera no máximo WIFI_STA_TIMEOUT_MS (só no setup). */
bool conectar_sta() {
    char ssid[cfg::WIFI_SSID_MAX + 1];
    char senha[cfg::WIFI_SENHA_MAX + 1];
    if (!persist::ler_wifi(ssid, sizeof(ssid), senha, sizeof(senha))) return false;

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, senha);
    const uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < cfg::WIFI_STA_TIMEOUT_MS) {
        delay(100);  // permitido: só no setup
    }
    if (WiFi.status() != WL_CONNECTED) {
        WiFi.disconnect(true);
        return false;
    }
    if (MDNS.begin(cfg::MDNS_NOME)) MDNS.addService("http", "tcp", cfg::WEB_PORTA);
    return true;
}

void iniciar_ap() {
    const IPAddress ip(cfg::AP_IP[0], cfg::AP_IP[1], cfg::AP_IP[2], cfg::AP_IP[3]);
    const IPAddress mascara(cfg::AP_MASCARA[0], cfg::AP_MASCARA[1], cfg::AP_MASCARA[2],
                            cfg::AP_MASCARA[3]);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(ip, ip, mascara);
    WiFi.softAP(cfg::AP_SSID, cfg::AP_SENHA);
}

void ao_timer_reinicio(TimerHandle_t) {
    ESP.restart();
}

// ---------------------------------------------------------------------------
// Rotas HTTP
// ---------------------------------------------------------------------------

void registra_rotas() {
    Estado& e = estado();

    e.ws.onEvent(ao_evento_ws);
    e.servidor.addHandler(&e.ws);

    e.servidor.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r) {
        JsonDocument d;
        montar_status(d);
        AsyncResponseStream* resp = r->beginResponseStream(TIPO_JSON);
        serializeJson(d, *resp);
        r->send(resp);
    });

    // Histograma do desvio do período de controle (jitter) para exportar em CSV
    e.servidor.on("/api/hist", HTTP_GET, [](AsyncWebServerRequest* r) {
        const controle::Estatisticas es = controle::estatisticas();
        AsyncResponseStream* resp = r->beginResponseStream(TIPO_CSV);
        resp->print("classe,jitter_inicio_us,jitter_fim_us,ciclos\n");
        for (size_t i = 0; i < logica::HIST_CLASSES; i++) {
            const int32_t ini = cfg::HIST_ORIGEM_US + static_cast<int32_t>(i) * cfg::HIST_LARGURA_US;
            resp->printf("%u,%ld,%ld,%lu\n", static_cast<unsigned>(i), static_cast<long>(ini),
                         static_cast<long>(ini + cfg::HIST_LARGURA_US), static_cast<unsigned long>(es.hist[i]));
        }
        r->send(resp);
    });

    // Resposta ao degrau de rpm (50 Hz, 10 s), disponível quando o ensaio termina
    e.servidor.on("/api/degrau.csv", HTTP_GET, [](AsyncWebServerRequest* r) {
        if (ensaio::fase() != ensaio::Fase::PRONTO) {
            r->send(404, "text/plain", "sem ensaio pronto");
            return;
        }
        AsyncResponseStream* resp = r->beginResponseStream(TIPO_CSV);
        resp->print("t_ms,rpm_alvo,rpm,duty_pct,i_rms_ma\n");
        const size_t n = ensaio::quantas();
        for (size_t i = 0; i < n; i++) {
            const ensaio::Amostra a = ensaio::obter(i);
            const long t_ms = (static_cast<long>(i) - static_cast<long>(cfg::ENSAIO_PRE_AMOSTRAS)) *
                              static_cast<long>(cfg::CONTROLE_PERIODO_MS);
            resp->printf("%ld,%u,%u,%.2f,%u\n", t_ms, a.rpm_alvo, a.rpm, a.duty_x100 / 100.0f, a.i_rms_ma);
        }
        r->send(resp);
    });

    e.servidor.on(
        "/api/cmd", HTTP_POST,
        [](AsyncWebServerRequest* r) {
            const char* c = corpo(r);
            if (c == nullptr) return responde_json(r, 400, false, "corpo invalido");
            JsonDocument d;
            if (deserializeJson(d, c) != DeserializationError::Ok) {
                return responde_json(r, 400, false, "json invalido");
            }
            const char* msg = "";
            const bool ok = processar_comando(d.as<JsonVariantConst>(), msg);
            responde_json(r, ok ? 200 : 400, ok, msg);
        },
        nullptr, acumula_corpo);

    // Amostra do DAQ do banco de provas (COM6), enviada por tools/ponte_banco.py. Só exibição.
    e.servidor.on(
        "/api/daq", HTTP_POST,
        [](AsyncWebServerRequest* r) {
            const char* c = corpo(r);
            if (c == nullptr) return responde_json(r, 400, false, "corpo invalido");
            JsonDocument d;
            if (deserializeJson(d, c) != DeserializationError::Ok) return responde_json(r, 400, false, "json invalido");
            DaqExterno x;
            x.tem = true;
            x.recebido_ms = millis();
            x.pwm = d["pwm"].is<float>() ? d["pwm"].as<float>() : NAN;
            x.cursor = d["cursor"] | 0.0f;
            x.rpm_sim = d["rpm_sim"] | 0.0f;
            x.op_hz = d["op_hz"] | 0.0f;
            x.vcc_real = d["vcc_real"] | 0.0f;
            x.vcc_eq = d["vcc_eq"] | 0.0f;
            x.v_motor_eq = d["v_motor_eq"] | 0.0f;
            x.op_nivel = (d["op"] | 0) != 0;
            x.energizada = (d["energ"] | 0) != 0;
            x.ppr = static_cast<uint8_t>(d["ppr"] | 1);
            strlcpy(x.entrada, d["entrada"] | "", sizeof(x.entrada));
            strlcpy(x.falha, d["falha"] | "", sizeof(x.falha));
            Externos& ex = externos();
            portENTER_CRITICAL(&ex.trava);
            ex.daq = x;
            portEXIT_CRITICAL(&ex.trava);
            responde_json(r, 200, true, "ok");
        },
        nullptr, acumula_corpo);

    // Estado do supervisor LPA (COM14), enviado por tools/ponte_banco.py. Só exibição.
    e.servidor.on(
        "/api/lpa", HTTP_POST,
        [](AsyncWebServerRequest* r) {
            const char* c = corpo(r);
            if (c == nullptr) return responde_json(r, 400, false, "corpo invalido");
            JsonDocument d;
            if (deserializeJson(d, c) != DeserializationError::Ok) return responde_json(r, 400, false, "json invalido");
            LpaExterno x;
            x.tem = true;
            x.recebido_ms = millis();
            x.mu_p = d["mu_p"].is<float>() ? d["mu_p"].as<float>() : NAN;
            x.lam_p = d["lam_p"].is<float>() ? d["lam_p"].as<float>() : NAN;
            x.mu_q = d["mu_q"].is<float>() ? d["mu_q"].as<float>() : NAN;
            x.lam_q = d["lam_q"].is<float>() ? d["lam_q"].as<float>() : NAN;
            x.temp = d["temp"].is<float>() ? d["temp"].as<float>() : NAN;
            x.estado = static_cast<uint8_t>(d["estado"] | 0);
            x.dev_ok = (d["dev_ok"] | 0) != 0;
            Externos& ex = externos();
            portENTER_CRITICAL(&ex.trava);
            ex.lpa = x;
            portEXIT_CRITICAL(&ex.trava);
            responde_json(r, 200, true, "ok");
        },
        nullptr, acumula_corpo);

    // Salva (ou apaga, com ssid vazio) as credenciais da rede local e reinicia
    e.servidor.on(
        "/api/wifi", HTTP_POST,
        [](AsyncWebServerRequest* r) {
            const char* c = corpo(r);
            if (c == nullptr) return responde_json(r, 400, false, "corpo invalido");
            JsonDocument d;
            if (deserializeJson(d, c) != DeserializationError::Ok) {
                return responde_json(r, 400, false, "json invalido");
            }
            const char* ssid = d["ssid"] | "";
            const char* senha = d["pass"] | "";
            if (strlen(ssid) > cfg::WIFI_SSID_MAX || strlen(senha) > cfg::WIFI_SENHA_MAX) {
                return responde_json(r, 400, false, "ssid ou senha longos demais");
            }
            // Política de flash: só grava com a máquina desligada e o relé aberto
            if (!persist::salvar_wifi(ssid, senha, seguranca::gravacao_liberada())) {
                return responde_json(r, 409, false, "so com a maquina desligada");
            }
            responde_json(r, 200, true, "salvo; reiniciando");
            xTimerStart(estado().timer_reinicio, 0);
        },
        nullptr, acumula_corpo);

    // Interface (LittleFS)
    e.servidor.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");

    e.servidor.onNotFound([](AsyncWebServerRequest* r) { r->send(404, "text/plain", "404"); });
}

}  // namespace

void iniciar() {
    Estado& e = estado();

    WiFi.persistent(false);  // a biblioteca de Wi-Fi não grava configuração na flash em operação

    if (!LittleFS.begin(false)) {
        Serial.println(F("ERRO: LittleFS nao montado. Rode: pio run -t uploadfs"));
    }

    e.timer_reinicio = xTimerCreate("reinicio", pdMS_TO_TICKS(cfg::REINICIO_ATRASO_MS), pdFALSE,
                                    nullptr, ao_timer_reinicio);

    e.modo_sta = conectar_sta();
    if (!e.modo_sta) iniciar_ap();

    registra_rotas();
    e.servidor.begin();

    Serial.printf("Web: modo %s, IP %s\n", e.modo_sta ? "STA" : "AP",
                  (e.modo_sta ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str());
}

void passo(uint32_t agora_ms) {
    Estado& e = estado();
    if (agora_ms - e.ultima_telemetria_ms < cfg::TELEMETRIA_PERIODO_MS) return;
    e.ultima_telemetria_ms = agora_ms;

    e.ws.cleanupClients();
    if (e.ws.count() == 0) return;

    JsonDocument d;
    montar_status(d);
    static char buffer[cfg::JSON_BUFFER];  // estático: fora da pilha da tarefa de telemetria
    const size_t n = serializeJson(d, buffer, sizeof(buffer));
    e.ws.textAll(buffer, n);
}

}  // namespace web
