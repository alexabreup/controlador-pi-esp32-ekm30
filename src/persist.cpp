#include "persist.h"

#include <Arduino.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "config.h"
#include "logica.h"
#include "politica_flash.h"

namespace persist {

namespace {

// Bits de "pendente de gravação"
constexpr uint32_t P_DUTY_V1 = 1u << 0;
constexpr uint32_t P_DUTY_V2 = 1u << 1;
constexpr uint32_t P_RPM_V1 = 1u << 2;
constexpr uint32_t P_RPM_V2 = 1u << 3;
constexpr uint32_t P_V1_CAL = 1u << 4;
constexpr uint32_t P_V2_CAL = 1u << 5;
constexpr uint32_t P_DUTY_MAX = 1u << 6;
constexpr uint32_t P_RPM_MAX = 1u << 7;
constexpr uint32_t P_I_MAX = 1u << 8;
constexpr uint32_t P_KP = 1u << 9;
constexpr uint32_t P_KI = 1u << 10;
constexpr uint32_t P_PPR = 1u << 11;
constexpr uint32_t P_MODO = 1u << 12;
constexpr uint32_t P_FF = 1u << 13;

struct Estado {
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;  // protege p e pendentes (curta, sem bloquear)
    SemaphoreHandle_t mutex_nvs = nullptr;               // serializa o acesso à NVS (só núcleo 0)
    Parametros p = {};
    logica::Pendencias pendencias;  // bits pendentes de gravação (política: só grava em DESLIGADO)
    Preferences prefs;
};

Estado& estado() {
    static Estado e;
    return e;
}

bool duty_valido(float d) {
    return d > 0.0f && d <= cfg::DUTY_TETO_ABSOLUTO;
}

/** Altera a RAM sob seção crítica e marca pendências. */
template <typename F>
void altera(uint32_t bits, F&& f) {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    f(e.p);
    e.pendencias.marca(bits);
    portEXIT_CRITICAL(&e.trava);
}

}  // namespace

void iniciar() {
    Estado& e = estado();
    e.mutex_nvs = xSemaphoreCreateMutex();
    e.prefs.begin(cfg::NVS_ESPACO, false);

    Parametros p = {};
    p.duty_v1 = e.prefs.getFloat(cfg::NVS_DUTY_V1, cfg::DUTY_V1_PADRAO);
    p.duty_v2 = e.prefs.getFloat(cfg::NVS_DUTY_V2, cfg::DUTY_V2_PADRAO);
    p.rpm_v1 = e.prefs.getFloat(cfg::NVS_RPM_V1, cfg::RPM_V1_PADRAO);
    p.rpm_v2 = e.prefs.getFloat(cfg::NVS_RPM_V2, cfg::RPM_V2_PADRAO);
    p.duty_max = e.prefs.getFloat(cfg::NVS_DUTY_MAX, cfg::DUTY_MAX_PADRAO);
    p.rpm_max = e.prefs.getFloat(cfg::NVS_RPM_MAX, cfg::RPM_MAX_PADRAO);
    p.i_max_a = e.prefs.getFloat(cfg::NVS_I_MAX, cfg::I_MAX_PADRAO_A);
    p.kp = e.prefs.getFloat(cfg::NVS_KP, cfg::KP_PADRAO);
    p.ki = e.prefs.getFloat(cfg::NVS_KI, cfg::KI_PADRAO);
    p.ppr = e.prefs.getUChar(cfg::NVS_PPR, cfg::PPR_PADRAO);
    p.v1_calibrada = e.prefs.getBool(cfg::NVS_V1_CAL, false);
    p.v2_calibrada = e.prefs.getBool(cfg::NVS_V2_CAL, false);
    p.modo_remoto = e.prefs.getBool(cfg::NVS_MODO, cfg::MODO_REMOTO_PADRAO);

    // Tabela ff()
    uint8_t n = e.prefs.getUChar(cfg::NVS_FF_N, 0);
    if (n >= cfg::FF_PONTOS_MIN && n <= cfg::FF_PONTOS_MAX &&
        e.prefs.getBytes(cfg::NVS_FF_TAB, p.ff, n * sizeof(logica::PontoFF)) == n * sizeof(logica::PontoFF)) {
        p.ff_n = logica::ff_prepara(p.ff, n) == n ? n : 0;  // descarta tabela corrompida
    }

    // Proteção contra NVS corrompida
    if (p.ppr < 1 || p.ppr > cfg::PPR_MAX) p.ppr = cfg::PPR_PADRAO;
    p.duty_max = logica::limita(p.duty_max, 0.0f, cfg::DUTY_TETO_ABSOLUTO);
    p.rpm_max = logica::limita(p.rpm_max, cfg::RPM_MAX_MIN, cfg::RPM_MAX_ABS);
    p.i_max_a = logica::limita(p.i_max_a, 0.1f, cfg::I_MAX_ABS_A);
    p.kp = logica::limita(p.kp, 0.0f, cfg::GANHO_MAX);
    p.ki = logica::limita(p.ki, 0.0f, cfg::GANHO_MAX);

    portENTER_CRITICAL(&e.trava);
    e.p = p;
    e.pendencias = logica::Pendencias();
    portEXIT_CRITICAL(&e.trava);
}

bool ha_pendentes() {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    const bool ha = e.pendencias.ha();
    portEXIT_CRITICAL(&e.trava);
    return ha;
}

Parametros obter() {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    const Parametros p = e.p;
    portEXIT_CRITICAL(&e.trava);
    return p;
}

bool definir_ppr(float ppr) {
    if (ppr < 1.0f || ppr > static_cast<float>(cfg::PPR_MAX)) return false;
    altera(P_PPR, [ppr](Parametros& p) { p.ppr = static_cast<uint8_t>(ppr + 0.5f); });
    return true;
}

bool definir_duty_max(float duty_max) {
    if (duty_max <= 0.0f || duty_max > cfg::DUTY_TETO_ABSOLUTO) return false;
    altera(P_DUTY_MAX, [duty_max](Parametros& p) { p.duty_max = duty_max; });
    return true;
}

bool definir_rpm_max(float rpm_max) {
    if (rpm_max < cfg::RPM_MAX_MIN || rpm_max > cfg::RPM_MAX_ABS) return false;
    altera(P_RPM_MAX, [rpm_max](Parametros& p) { p.rpm_max = rpm_max; });
    return true;
}

bool definir_i_max(float i_max_a) {
    if (i_max_a < 0.1f || i_max_a > cfg::I_MAX_ABS_A) return false;
    altera(P_I_MAX, [i_max_a](Parametros& p) { p.i_max_a = i_max_a; });
    return true;
}

bool definir_kp(float kp) {
    if (kp < 0.0f || kp > cfg::GANHO_MAX) return false;
    altera(P_KP, [kp](Parametros& p) { p.kp = kp; });
    return true;
}

bool definir_ki(float ki) {
    if (ki < 0.0f || ki > cfg::GANHO_MAX) return false;
    altera(P_KI, [ki](Parametros& p) { p.ki = ki; });
    return true;
}

void definir_modo_remoto(bool remoto) {
    altera(P_MODO, [remoto](Parametros& p) { p.modo_remoto = remoto; });
}

bool salvar_v1(float duty, float rpm) {
    if (!duty_valido(duty) || rpm <= 0.0f || rpm > cfg::RPM_MAX_ABS) return false;
    altera(P_DUTY_V1 | P_RPM_V1 | P_V1_CAL, [duty, rpm](Parametros& p) {
        p.duty_v1 = duty;
        p.rpm_v1 = rpm;
        p.v1_calibrada = true;
    });
    return true;
}

bool salvar_v2(float duty, float rpm) {
    if (!duty_valido(duty) || rpm <= 0.0f || rpm > cfg::RPM_MAX_ABS) return false;
    altera(P_DUTY_V2 | P_RPM_V2 | P_V2_CAL, [duty, rpm](Parametros& p) {
        p.duty_v2 = duty;
        p.rpm_v2 = rpm;
        p.v2_calibrada = true;
    });
    return true;
}

bool salvar_ff(const logica::PontoFF* tabela, size_t n) {
    if (n < cfg::FF_PONTOS_MIN || n > cfg::FF_PONTOS_MAX) return false;
    altera(P_FF, [tabela, n](Parametros& p) {
        for (size_t i = 0; i < n; i++) p.ff[i] = tabela[i];
        p.ff_n = static_cast<uint8_t>(n);
    });
    return true;
}

void limpa_ff() {
    altera(P_FF, [](Parametros& p) { p.ff_n = 0; });
}

void gravar_pendentes(bool liberado) {
    Estado& e = estado();

    Parametros p;
    uint32_t bits;
    portENTER_CRITICAL(&e.trava);
    bits = e.pendencias.retira(liberado);  // 0 e tudo continua pendente se a gravação não estiver liberada
    p = e.p;
    portEXIT_CRITICAL(&e.trava);
    if (bits == 0) return;

    xSemaphoreTake(e.mutex_nvs, portMAX_DELAY);
    if (bits & P_DUTY_V1) e.prefs.putFloat(cfg::NVS_DUTY_V1, p.duty_v1);
    if (bits & P_DUTY_V2) e.prefs.putFloat(cfg::NVS_DUTY_V2, p.duty_v2);
    if (bits & P_RPM_V1) e.prefs.putFloat(cfg::NVS_RPM_V1, p.rpm_v1);
    if (bits & P_RPM_V2) e.prefs.putFloat(cfg::NVS_RPM_V2, p.rpm_v2);
    if (bits & P_V1_CAL) e.prefs.putBool(cfg::NVS_V1_CAL, p.v1_calibrada);
    if (bits & P_V2_CAL) e.prefs.putBool(cfg::NVS_V2_CAL, p.v2_calibrada);
    if (bits & P_DUTY_MAX) e.prefs.putFloat(cfg::NVS_DUTY_MAX, p.duty_max);
    if (bits & P_RPM_MAX) e.prefs.putFloat(cfg::NVS_RPM_MAX, p.rpm_max);
    if (bits & P_I_MAX) e.prefs.putFloat(cfg::NVS_I_MAX, p.i_max_a);
    if (bits & P_KP) e.prefs.putFloat(cfg::NVS_KP, p.kp);
    if (bits & P_KI) e.prefs.putFloat(cfg::NVS_KI, p.ki);
    if (bits & P_PPR) e.prefs.putUChar(cfg::NVS_PPR, p.ppr);
    if (bits & P_MODO) e.prefs.putBool(cfg::NVS_MODO, p.modo_remoto);
    if (bits & P_FF) {
        e.prefs.putUChar(cfg::NVS_FF_N, p.ff_n);
        if (p.ff_n > 0) e.prefs.putBytes(cfg::NVS_FF_TAB, p.ff, p.ff_n * sizeof(logica::PontoFF));
    }
    xSemaphoreGive(e.mutex_nvs);
}

bool ler_wifi(char* ssid, size_t tam_ssid, char* senha, size_t tam_senha) {
    Estado& e = estado();
    xSemaphoreTake(e.mutex_nvs, portMAX_DELAY);
    ssid[0] = '\0';
    senha[0] = '\0';
    bool ok = false;
    if (e.prefs.isKey(cfg::NVS_WIFI_SSID)) {
        e.prefs.getString(cfg::NVS_WIFI_SSID, ssid, tam_ssid);
        e.prefs.getString(cfg::NVS_WIFI_SENHA, senha, tam_senha);
        ok = ssid[0] != '\0';
    }
    xSemaphoreGive(e.mutex_nvs);
    return ok;
}

bool salvar_wifi(const char* ssid, const char* senha, bool liberado) {
    if (!liberado) return false;  // política de flash: nada de escrita com a máquina ligada
    Estado& e = estado();
    xSemaphoreTake(e.mutex_nvs, portMAX_DELAY);
    if (ssid == nullptr || ssid[0] == '\0') {
        e.prefs.remove(cfg::NVS_WIFI_SSID);
        e.prefs.remove(cfg::NVS_WIFI_SENHA);
    } else {
        e.prefs.putString(cfg::NVS_WIFI_SSID, ssid);
        e.prefs.putString(cfg::NVS_WIFI_SENHA, senha != nullptr ? senha : "");
    }
    xSemaphoreGive(e.mutex_nvs);
    return true;
}

}  // namespace persist
