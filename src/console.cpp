#include "console.h"

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "bomba.h"
#include "config.h"
#include "controle.h"
#include "corrente.h"
#include "persist.h"
#include "pwm_vr1.h"
#include "remoto.h"
#include "seguranca.h"

namespace console {

namespace {

constexpr char CABECALHO[] =
    "ms,estado,modo,rele,nivel,rpm_alvo,rpm,duty,v_cursor,hz,periodo_us,i_rms_a,t_ligado_s,bloqueio_s,falhas";
constexpr float MS_POR_S = 1000.0f;

struct Estado {
    char linha[cfg::SERIAL_LINHA_MAX + 1] = {};
    size_t tam = 0;
    uint32_t ultima_telemetria_ms = 0;
    const char* ultimo_aviso = nullptr;
};

Estado& estado() {
    static Estado e;
    return e;
}

void imprime_cabecalho() {
    Serial.print(F("# "));
    Serial.println(CABECALHO);
}

void imprime_telemetria(uint32_t agora_ms) {
    const seguranca::Status st = seguranca::status();
    char falhas[96];
    seguranca::texto_falhas(st.falhas, falhas, sizeof(falhas));
    Serial.printf("%lu,%s,%s,%d,%u,%.0f,%.0f,%.1f,%.3f,%.1f,%.0f,%.2f,%.1f,%.1f,%s\n",
                  static_cast<unsigned long>(agora_ms), seguranca::nome_estado(st.estado),
                  st.modo_remoto ? "REMOTO" : "LOCAL", st.rele_fechado ? 1 : 0, st.nivel, st.rpm_alvo,
                  st.rpm, st.duty_atual, pwm_vr1::tensao_cursor(st.duty_atual), st.hz, st.periodo_us,
                  st.corr_valida ? st.i_rms_a : NAN, st.ligado_ms / MS_POR_S, st.bloqueio_ms / MS_POR_S, falhas);
}

void imprime_status() {
    const seguranca::Status st = seguranca::status();
    const persist::Parametros p = persist::obter();
    char falhas[96];
    seguranca::texto_falhas(st.falhas, falhas, sizeof(falhas));
    Serial.printf("STATUS: estado=%s modo=%s falhas=%s rele=%d nivel=%u rpm_alvo=%.0f rpm=%.0f%s duty=%.1f%% I=%.2fA%s%s%s\n",
                  seguranca::nome_estado(st.estado), st.modo_remoto ? "REMOTO" : "LOCAL", falhas,
                  st.rele_fechado ? 1 : 0, st.nivel, st.rpm_alvo, st.rpm, st.rot_valida ? "" : " (invalida)",
                  st.duty_atual, st.i_rms_a, st.malha_fechada ? " [PI]" : "",
                  st.pulse_ativo ? " [PULSE]" : "",
                  st.sem_motor ? " [TESTE SEM MOTOR]" : "");
    if (st.web_override_remoto) Serial.println(F("        Comando local ativo: CMDs do S3 ignorados (use DEVOLVE_S3)"));
    Serial.printf("        Kp=%.4f Ki=%.4f ppr=%u duty_max=%.1f%% rpm_max=%.0f i_max=%.1fA%s\n", p.kp, p.ki, p.ppr,
                  p.duty_max, p.rpm_max, p.i_max_a,
                  persist::ha_pendentes() ? " [GRAVACAO PENDENTE: grava ao voltar a DESLIGADO]" : "");
    Serial.printf("        V1=%.0frpm/%.1f%%%s V2=%.0frpm/%.1f%%%s ff=%u pontos bloqueio=%.0fs\n", p.rpm_v1,
                  p.duty_v1, p.v1_calibrada ? "" : " (provisorio)", p.rpm_v2, p.duty_v2,
                  p.v2_calibrada ? "" : " (provisorio)", p.ff_n, st.bloqueio_ms / MS_POR_S);
}

void imprime_stats() {
    const controle::Estatisticas e = controle::estatisticas();
    const remoto::Contadores u = remoto::contadores();
    const corrente::Medida cor = corrente::ler();
    if (e.tem_janela) {
        Serial.printf("STATS janela 10 s: jitter min/med/max = %ld/%ld/%ld us, atraso max = %lu us, WCET = %lu us, prazos perdidos = %lu\n",
                      static_cast<long>(e.janela.jitter_min_us), static_cast<long>(e.janela.jitter_medio_us),
                      static_cast<long>(e.janela.jitter_max_us), static_cast<unsigned long>(e.janela.atraso_max_us),
                      static_cast<unsigned long>(e.janela.wcet_us), static_cast<unsigned long>(e.janela.prazos_perdidos));
    } else {
        Serial.println(F("STATS janela 10 s: ainda sem janela fechada"));
    }
    Serial.printf("STATS disparo do controle: %s\n", controle::disparo());
    Serial.printf("STATS total: ciclos=%lu jitter min/max=%ld/%ld us WCET=%lu us prazos perdidos=%lu ciclos pulados=%lu\n",
                  static_cast<unsigned long>(e.ciclos_total), static_cast<long>(e.jitter_min_total_us),
                  static_cast<long>(e.jitter_max_total_us), static_cast<unsigned long>(e.wcet_total_us),
                  static_cast<unsigned long>(e.prazos_perdidos_total), static_cast<unsigned long>(e.ciclos_pulados));
    Serial.printf("STATS UART bruto: bytes_rx=%lu descartados=%lu erros_uart=%lu\n",
                  static_cast<unsigned long>(u.bytes_rx), static_cast<unsigned long>(u.bytes_descartados),
                  static_cast<unsigned long>(u.erros_uart));
    Serial.printf("STATS UART: cmd=%lu crc=%lu tipo=%lu rep=%lu perdidos=%lu tel=%lu resp=%lu us (max %lu, >2ms: %lu)\n",
                  static_cast<unsigned long>(u.cmd_ok), static_cast<unsigned long>(u.crc_erro),
                  static_cast<unsigned long>(u.tipo_erro), static_cast<unsigned long>(u.seq_repetida),
                  static_cast<unsigned long>(u.cmd_perdidos), static_cast<unsigned long>(u.tel_enviados),
                  static_cast<unsigned long>(u.resp_ultima_us), static_cast<unsigned long>(u.resp_max_us),
                  static_cast<unsigned long>(u.resp_acima_prazo));
    const bomba::Info bi = bomba::ler();
    Serial.printf("STATS BOMBA: acumulado=%lu ms, doses=%lu concluidas=%lu abortadas=%lu rejeitadas=%lu negadas=%lu limitadas=%lu%s\n",
                  static_cast<unsigned long>(bi.acumulado_ms), static_cast<unsigned long>(bi.iniciadas),
                  static_cast<unsigned long>(bi.concluidas), static_cast<unsigned long>(bi.abortadas),
                  static_cast<unsigned long>(bi.rejeitadas), static_cast<unsigned long>(bi.negadas),
                  static_cast<unsigned long>(bi.limitadas), bi.ligada ? " [LIGADA]" : "");
    Serial.printf("STATS ADC: adc_taxa_hz=%.1f Hz efetiva (esperado %lu), bruta %.0f Hz (esperado %lu), N=%lu por janela de RMS, %lu janelas\n",
                  cor.adc_taxa_hz, static_cast<unsigned long>(cfg::ADC_TAXA_HZ), cor.adc_taxa_bruta_hz,
                  static_cast<unsigned long>(cfg::ADC_TAXA_BRUTA_HZ), static_cast<unsigned long>(cor.janela_n),
                  static_cast<unsigned long>(cor.janelas));
}

void imprime_histograma() {
    const controle::Estatisticas e = controle::estatisticas();
    Serial.println(F("classe,jitter_inicio_us,jitter_fim_us,ciclos"));
    for (size_t i = 0; i < logica::HIST_CLASSES; i++) {
        const int32_t ini = cfg::HIST_ORIGEM_US + static_cast<int32_t>(i) * cfg::HIST_LARGURA_US;
        Serial.printf("%u,%ld,%ld,%lu\n", static_cast<unsigned>(i), static_cast<long>(ini),
                      static_cast<long>(ini + cfg::HIST_LARGURA_US), static_cast<unsigned long>(e.hist[i]));
    }
}

void envia(seguranca::TipoCmd tipo, float valor) {
    const seguranca::Comando c = {tipo, valor, false};
    if (!seguranca::enviar(c)) Serial.println(F("ERRO: fila de comandos cheia"));
}

/** Interpreta uma linha (já em maiúsculas). */
void executa(char* linha) {
    char* sep = strchr(linha, ':');
    const char* arg = "";
    if (sep != nullptr) {
        *sep = '\0';
        arg = sep + 1;
    }
    const float valor = static_cast<float>(atof(arg));
    const bool tem_arg = sep != nullptr;
    using T = seguranca::TipoCmd;

    if (strcmp(linha, "STATUS") == 0) imprime_status();
    else if (strcmp(linha, "HEADER") == 0) imprime_cabecalho();
    else if (strcmp(linha, "STATS") == 0 && strcmp(arg, "ZERA") == 0) envia(T::STATS_ZERA, 0);
    else if (strcmp(linha, "STATS") == 0 && strcmp(arg, "HIST") == 0) imprime_histograma();
    else if (strcmp(linha, "STATS") == 0) imprime_stats();
    else if (strcmp(linha, "LIGA") == 0) envia(T::LIGA, 0);
    else if (strcmp(linha, "DESLIGA") == 0) envia(T::DESLIGA, 0);
    else if (strcmp(linha, "NIVEL") == 0 && tem_arg) envia(T::NIVEL, valor);
    else if (strcmp(linha, "PULSE") == 0 && strcmp(arg, "ON") == 0) envia(T::PULSE, 1);
    else if (strcmp(linha, "PULSE") == 0 && strcmp(arg, "OFF") == 0) envia(T::PULSE, 0);
    else if (strcmp(linha, "RPM") == 0 && tem_arg) envia(T::RPM, valor);
    else if (strcmp(linha, "DEGRAU") == 0 && tem_arg) envia(T::DEGRAU, valor);
    else if (strcmp(linha, "DOSE") == 0 && tem_arg) envia(T::DOSE, valor);
    else if (strcmp(linha, "DUTY") == 0 && tem_arg) envia(T::DUTY, valor);
    else if (strcmp(linha, "CAL") == 0 && strcmp(arg, "ON") == 0) envia(T::CAL, 1);
    else if (strcmp(linha, "CAL") == 0 && strcmp(arg, "OFF") == 0) envia(T::CAL, 0);
    else if (strcmp(linha, "SALVA") == 0 && strcmp(arg, "V1") == 0) envia(T::SALVA_V1, 0);
    else if (strcmp(linha, "SALVA") == 0 && strcmp(arg, "V2") == 0) envia(T::SALVA_V2, 0);
    else if (strcmp(linha, "PONTO") == 0) envia(T::PONTO, 0);
    else if (strcmp(linha, "FF") == 0 && strcmp(arg, "SALVA") == 0) envia(T::FF_SALVA, 0);
    else if (strcmp(linha, "FF") == 0 && strcmp(arg, "LIMPA") == 0) envia(T::FF_LIMPA, 0);
    else if (strcmp(linha, "KP") == 0 && tem_arg) envia(T::KP, valor);
    else if (strcmp(linha, "KI") == 0 && tem_arg) envia(T::KI, valor);
    else if (strcmp(linha, "PPR") == 0 && tem_arg) envia(T::PPR, valor);
    else if (strcmp(linha, "DUTY_MAX") == 0 && tem_arg) envia(T::DUTY_MAX, valor);
    else if (strcmp(linha, "RPM_MAX") == 0 && tem_arg) envia(T::RPM_MAX, valor);
    else if (strcmp(linha, "IMAX") == 0 && tem_arg) envia(T::I_MAX, valor);
    else if (strcmp(linha, "MODO") == 0 && strcmp(arg, "LOCAL") == 0) envia(T::MODO, 0);
    else if (strcmp(linha, "MODO") == 0 && strcmp(arg, "REMOTO") == 0) envia(T::MODO, 1);
    else if (strcmp(linha, "DEVOLVE_S3") == 0) envia(T::DEVOLVE_S3, 0);
    else if (strcmp(linha, "EMERG") == 0) envia(T::EMERG, 0);
    else if (strcmp(linha, "REARMA") == 0) envia(T::REARMA, 0);
    else if (strcmp(linha, "SEMMOTOR") == 0 && strcmp(arg, "ON") == 0) envia(T::SEM_MOTOR, 1);
    else if (strcmp(linha, "SEMMOTOR") == 0 && strcmp(arg, "OFF") == 0) envia(T::SEM_MOTOR, 0);
    else Serial.println(F("ERRO: comando desconhecido"));
}

void le_serial() {
    Estado& e = estado();
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\n' || ch == '\r') {
            if (e.tam > 0) {
                e.linha[e.tam] = '\0';
                executa(e.linha);
                e.tam = 0;
            }
        } else if (e.tam < cfg::SERIAL_LINHA_MAX) {
            e.linha[e.tam++] = static_cast<char>(toupper(ch));
        } else {
            e.tam = 0;  // linha longa demais: descarta
        }
    }
}

}  // namespace

void iniciar() {
    imprime_cabecalho();
}

void passo(uint32_t agora_ms) {
    Estado& e = estado();
    le_serial();

    // Mostra no console os avisos da segurança (ex.: comando recusado)
    const char* aviso = seguranca::status().aviso;
    if (aviso != nullptr && aviso != e.ultimo_aviso) {
        Serial.print(F("AVISO: "));
        Serial.println(aviso);
    }
    e.ultimo_aviso = aviso;

    if (agora_ms - e.ultima_telemetria_ms >= cfg::TELEMETRIA_PERIODO_MS) {
        e.ultima_telemetria_ms = agora_ms;
        imprime_telemetria(agora_ms);
    }
}

}  // namespace console
