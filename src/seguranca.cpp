#include "seguranca.h"

#include <Arduino.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

#include "bomba.h"
#include "config.h"
#include "controle.h"
#include "corrente.h"
#include "determinismo.h"
#include "ensaio.h"
#include "leds.h"
#include "logica.h"
#include "persist.h"
#include "pi.h"
#include "politica_flash.h"
#include "pwm_vr1.h"
#include "rele.h"
#include "remoto.h"
#include "rotacao.h"
#include "velocidades.h"

namespace seguranca {

namespace {

using leds::Cor;
using leds::Padrao;

constexpr float TS = cfg::PI_TS_S;                 // s - período da malha 2
constexpr float RAMPA_POR_CICLO = cfg::RAMPA_SUBIDA_PCT_S * cfg::PI_TS_S;  // % por ciclo
constexpr float DUTY_RAMPA_EPS = 0.1f;             // % - diferença que ainda conta como rampa
constexpr float RPM_TRANSIENTE_PCT = 0.05f;        // fora de 5 % do alvo = transiente (LED amarelo)
constexpr uint32_t MS_POR_S = 1000;

struct Interno {
    QueueHandle_t fila = nullptr;
    std::atomic<uint32_t> ultimo_hb_ms{0};

    Estado estado = Estado::DESLIGADO;
    uint8_t falhas = 0;          // máscara travada até REARMA
    bool exige_hb = false;
    bool sem_motor = false;      // teste de bancada sem motor (zera no reinício)
    uint8_t nivel = 0;
    float rpm_alvo = 0.0f;
    bool malha_fechada = false;
    bool pi_saturado = false;
    float ff_duty = 0.0f;
    logica::PulseEstado pulse = {};  // posição 13 (Pulse momentâneo)

    const char* aviso = nullptr;
    uint32_t aviso_ate_ms = 0;

    int64_t ultimo_us = 0;
    uint32_t resto_us = 0;
    bool primeiro = true;
    uint8_t ciclos_corrente = 0;

    logica::DetectorSemRotacao det_sem_rot;
    logica::Regime regime;
    logica::PIEstado pi;

    // Calibração do ff() e ensaio de degrau
    logica::PontoFF pontos[cfg::FF_PONTOS_MAX] = {};
    uint8_t n_pontos = 0;
    float alvo_anterior = 0.0f;   // rpm antes do degrau (restaurado ao final)
    float alvo_degrau = 0.0f;

    // Modo REMOTO (S3)
    bool comm_armada = false;     // já chegou um CMD novo neste modo
    uint32_t cmd_visto = 0;
    bool rearmar_anterior = false;
    bool exige_rele_baixo = true;     // pós-boot: ignora "relé pedido" até o S3 pedir "relé aberto" uma vez
    bool web_override_remoto = false; // override de bancada até trocar para LOCAL/reiniciar
    uint8_t led_pedido = 0;

    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    Status snapshot = {};
};

Interno& s() {
    static Interno i;
    return i;
}

void avisa(const char* texto, uint32_t agora_ms) {
    s().aviso = texto;
    s().aviso_ate_ms = agora_ms + cfg::AVISO_DURACAO_MS;
}

bool em_operacao(Estado e) {
    return e == Estado::PARTINDO || e == Estado::OPERANDO || e == Estado::CALIBRACAO;
}

bool em_parada_travada(Estado e) {
    return e == Estado::FALHA || e == Estado::EMERGENCIA;
}

void zera_malha() {
    s().rpm_alvo = 0.0f;
    s().nivel = 0;
    s().pulse = logica::PulseEstado{};  // Pulse também cai
    logica::pi_zera(s().pi);
    s().malha_fechada = false;
}

/** Desligamento ordenado: duty 0 -> 0,5 s -> abre o relé. */
void desligar_ordenado() {
    pwm_vr1::zerar_imediato();
    bomba::desliga_imediato();
    rele::iniciar_desligamento();
    s().estado = Estado::DESLIGADO;
    zera_malha();
}

/** Desligamento imediato (homem-morto): duty 0 e relé aberto na hora. */
void desligar_imediato() {
    pwm_vr1::zerar_imediato();
    bomba::desliga_imediato();
    rele::abrir_imediato();
    s().estado = Estado::DESLIGADO;
    zera_malha();
}

/** Toda FALHA: duty 0 e relé aberto neste mesmo ciclo; causa registrada; sai só por REARMA. */
void entrar_em_falha(uint8_t mascara) {
    pwm_vr1::zerar_imediato();
    bomba::desliga_imediato();
    rele::abrir_imediato();
    s().estado = Estado::FALHA;
    s().falhas = static_cast<uint8_t>(s().falhas | mascara);
    zera_malha();
}

void entrar_em_emergencia() {
    pwm_vr1::zerar_imediato();
    bomba::desliga_imediato();
    rele::abrir_imediato();
    s().estado = Estado::EMERGENCIA;
    zera_malha();
}

void rearmar(uint32_t agora_ms) {
    Interno& d = s();
    d.estado = Estado::DESLIGADO;
    d.falhas = 0;
    d.det_sem_rot = logica::DetectorSemRotacao();
    zera_malha();
    avisa("Rearmado", agora_ms);
}

/** Inicia a partida segura se for permitido. */
void liga(bool da_web, uint32_t agora_ms) {
    Interno& d = s();
    if (em_parada_travada(d.estado)) {
        avisa("Em falha ou emergencia: rearme antes de ligar", agora_ms);
    } else if (d.estado != Estado::DESLIGADO) {
        avisa("Ja esta ligado", agora_ms);
    } else if (d.regime.bloqueio_ms > 0) {
        avisa("Bloqueado pelo regime do fabricante", agora_ms);
    } else if (rele::ocupado() || rele::fechado()) {
        avisa("Aguarde o fim do desligamento", agora_ms);
    } else {
        d.exige_hb = da_web;
        d.ultimo_hb_ms.store(agora_ms);
        zera_malha();
        pwm_vr1::zerar_imediato();
        rele::iniciar_partida();
        d.estado = Estado::PARTINDO;
    }
}

/** A bomba só liga com a máquina OPERANDO e o relé fechado (falha e emergência são outros estados). */
bool bomba_permitida() {
    return s().estado == Estado::OPERANDO && rele::fechado();
}

/** Pede um pulso de dose_ms à bomba e avisa se a dose foi recusada. */
void pede_dose(uint32_t dose_ms, uint32_t agora_ms) {
    switch (bomba::pede(dose_ms, bomba_permitida())) {
        case logica::PulsoBomba::Pedido::REJEITADO:
            avisa("Dose rejeitada: pulso em andamento", agora_ms);
            break;
        case logica::PulsoBomba::Pedido::NEGADO:
            avisa("Dose negada: bomba so com OPERANDO e rele fechado", agora_ms);
            break;
        case logica::PulsoBomba::Pedido::INICIADO:
        case logica::PulsoBomba::Pedido::IGNORADO_ZERO:
            break;
    }
}

float limita_rpm_alvo(float rpm, const persist::Parametros& par) {
    // O motor EKM30 nunca passa de RPM_MOTOR_MAX, mesmo com rpm_max configurado acima
    const float teto = par.rpm_max < cfg::RPM_MOTOR_MAX ? par.rpm_max : cfg::RPM_MOTOR_MAX;
    return logica::limita(rpm, 0.0f, teto);
}

/** Interpreta um comando local (web ou console). */
void tratar_comando(const Comando& c, const persist::Parametros& par, const rotacao::Leitura& rot,
                    uint32_t agora_ms) {
    Interno& d = s();
    const bool remoto = par.modo_remoto;

    const bool comando_atuacao = c.tipo == TipoCmd::LIGA || c.tipo == TipoCmd::DESLIGA ||
                                 c.tipo == TipoCmd::NIVEL || c.tipo == TipoCmd::PULSE ||
                                 c.tipo == TipoCmd::RPM ||
                                 c.tipo == TipoCmd::DUTY || c.tipo == TipoCmd::CAL ||
                                 c.tipo == TipoCmd::DEGRAU || c.tipo == TipoCmd::DOSE ||
                                 c.tipo == TipoCmd::REARMA || c.tipo == TipoCmd::SEM_MOTOR;
    if (remoto && comando_atuacao) d.web_override_remoto = true;

    switch (c.tipo) {
        case TipoCmd::LIGA:
            liga(c.da_web, agora_ms);
            break;

        case TipoCmd::DESLIGA:
            if (em_operacao(d.estado)) desligar_ordenado();
            break;

        case TipoCmd::NIVEL: {
            const int n = static_cast<int>(c.valor + 0.5f);
            if (ensaio::fase() == ensaio::Fase::GRAVANDO) {
                avisa("Ensaio de degrau em andamento", agora_ms);
            } else if (d.estado == Estado::CALIBRACAO) {
                avisa("Saia da calibracao para usar niveis", agora_ms);
            } else if (d.estado != Estado::OPERANDO) {
                avisa("Nivel so com a maquina OPERANDO", agora_ms);
            } else if (n < 0 || n > cfg::NIVEL_MAX) {
                avisa("Nivel invalido (0 a 12)", agora_ms);
            } else if (d.pulse.ativo) {
                avisa("Solte o Pulse antes de trocar o nivel", agora_ms);
            } else {
                d.nivel = static_cast<uint8_t>(n);
                d.rpm_alvo = limita_rpm_alvo(
                    logica::rpm_da_velocidade(static_cast<uint8_t>(n), cfg::RPM_MOTOR_MAX,
                                               cfg::VELOCIDADES),
                    par);
            }
            break;
        }

        case TipoCmd::PULSE:
            if (ensaio::fase() == ensaio::Fase::GRAVANDO) {
                avisa("Ensaio de degrau em andamento", agora_ms);
            } else if (d.estado != Estado::OPERANDO) {
                avisa("Pulse so com a maquina OPERANDO", agora_ms);
            } else if (c.valor != 0.0f) {
                logica::pulse_renova(d.pulse, agora_ms);  // posição 13: velocidade máxima
            } else {
                if (logica::pulse_solta(d.pulse) == logica::PulseEvento::CAIU) {
                    d.nivel = 0;      // soltou: volta à posição 0
                    d.rpm_alvo = 0.0f;
                }
            }
            break;

        case TipoCmd::RPM:
            if (ensaio::fase() == ensaio::Fase::GRAVANDO) {
                avisa("Ensaio de degrau em andamento", agora_ms);
            } else if (d.estado != Estado::OPERANDO) {
                avisa("RPM so com a maquina OPERANDO", agora_ms);
            } else {
                d.nivel = NIVEL_RPM_DIRETO;
                d.rpm_alvo = limita_rpm_alvo(c.valor, par);
            }
            break;

        case TipoCmd::DUTY:
            if (d.estado == Estado::CALIBRACAO) {
                pwm_vr1::definir_alvo(logica::quantiza(c.valor, cfg::DUTY_PASSO_CAL), par.duty_max);
            } else {
                avisa("DUTY so em calibracao", agora_ms);
            }
            break;

        case TipoCmd::CAL:
            if (c.valor != 0.0f) {
                if (d.estado == Estado::OPERANDO) {
                    d.estado = Estado::CALIBRACAO;  // malha PI desligada, duty manual
                    zera_malha();
                    pwm_vr1::definir_alvo(0.0f, par.duty_max);
                } else if (d.estado != Estado::CALIBRACAO) {
                    avisa("Calibracao so com a maquina OPERANDO", agora_ms);
                }
            } else if (d.estado == Estado::CALIBRACAO) {
                d.estado = Estado::OPERANDO;
                zera_malha();
                pwm_vr1::definir_alvo(0.0f, par.duty_max);
            }
            break;

        case TipoCmd::SALVA_V1:
        case TipoCmd::SALVA_V2:
            if (d.estado != Estado::CALIBRACAO) {
                avisa("Salvar so em calibracao", agora_ms);
            } else if (!rot.valida) {
                avisa("Sem rotacao valida para salvar", agora_ms);
            } else if (c.tipo == TipoCmd::SALVA_V1 ? persist::salvar_v1(pwm_vr1::duty_alvo(), rot.rpm)
                                                   : persist::salvar_v2(pwm_vr1::duty_alvo(), rot.rpm)) {
                avisa(c.tipo == TipoCmd::SALVA_V1 ? "VEL 1 salva" : "VEL 2 salva", agora_ms);
            } else {
                avisa("Valor invalido para salvar", agora_ms);
            }
            break;

        case TipoCmd::PPR:
            avisa(persist::definir_ppr(c.valor) ? "PPR salvo" : "PPR invalido", agora_ms);
            break;
        case TipoCmd::DUTY_MAX:
            avisa(persist::definir_duty_max(c.valor) ? "Duty maximo salvo" : "Duty maximo invalido", agora_ms);
            break;
        case TipoCmd::RPM_MAX:
            avisa(persist::definir_rpm_max(c.valor) ? "RPM maximo salvo" : "RPM maximo invalido", agora_ms);
            break;
        case TipoCmd::I_MAX:
            avisa(persist::definir_i_max(c.valor) ? "Corrente maxima salva" : "Corrente maxima invalida",
                  agora_ms);
            break;
        case TipoCmd::KP:
            avisa(persist::definir_kp(c.valor) ? "Kp salvo" : "Kp invalido", agora_ms);
            break;
        case TipoCmd::KI:
            avisa(persist::definir_ki(c.valor) ? "Ki salvo" : "Ki invalido", agora_ms);
            break;

        case TipoCmd::EMERG:
            entrar_em_emergencia();
            break;

        case TipoCmd::REARMA:
            if (em_parada_travada(d.estado)) rearmar(agora_ms);
            else avisa("Nada a rearmar", agora_ms);
            break;

        case TipoCmd::SEM_MOTOR:
            if (d.estado != Estado::DESLIGADO || rele::ocupado()) {
                avisa("Teste sem motor so com a maquina desligada", agora_ms);
            } else {
                d.sem_motor = (c.valor != 0.0f);
                avisa(d.sem_motor ? "TESTE SEM MOTOR ATIVO: sem protecao de rotacao zero"
                                  : "Teste sem motor desativado", agora_ms);
            }
            break;

        case TipoCmd::MODO:
            if (d.estado != Estado::DESLIGADO || rele::ocupado()) {
                avisa("Troca de modo so com a maquina desligada", agora_ms);
            } else {
                persist::definir_modo_remoto(c.valor != 0.0f);
                d.web_override_remoto = false;
                d.exige_rele_baixo = true;
                // O primeiro CMD novo arma o prazo de comunicação
                d.comm_armada = false;
                d.cmd_visto = remoto::ler().contador;
                d.rearmar_anterior = false;
                avisa(c.valor != 0.0f ? "Modo REMOTO (S3)" : "Modo LOCAL", agora_ms);
            }
            break;

        case TipoCmd::DEVOLVE_S3:
            if (!remoto) {
                avisa("Comando ignorado: modo LOCAL", agora_ms);
            } else {
                d.web_override_remoto = false;
                avisa("Controle devolvido ao supervisor ESP32-S3", agora_ms);
            }
            break;

        case TipoCmd::STATS_ZERA:
            controle::zera_estatisticas();
            remoto::zera_contadores();
            avisa("Estatisticas zeradas", agora_ms);
            break;

        case TipoCmd::DOSE:
            // Atalho de bancada (modo LOCAL): mesmas regras do dose_ms do CMD
            pede_dose(static_cast<uint32_t>(logica::limita(c.valor, 0.0f, 65535.0f)), agora_ms);
            break;

        case TipoCmd::DEGRAU:
            if (d.estado != Estado::OPERANDO || !rot.valida) {
                avisa("Degrau so OPERANDO e com rotacao valida", agora_ms);
            } else if (ensaio::fase() == ensaio::Fase::GRAVANDO) {
                avisa("Ensaio em andamento", agora_ms);
            } else if (c.valor <= 0.0f) {
                avisa("Degrau precisa de rpm maior que zero", agora_ms);
            } else {
                d.alvo_anterior = d.rpm_alvo;
                d.alvo_degrau = limita_rpm_alvo(c.valor, par);
                if (d.alvo_anterior <= 0.0f) d.alvo_anterior = rot.rpm;  // parte da rotação atual
                d.rpm_alvo = d.alvo_anterior;
                d.nivel = NIVEL_RPM_DIRETO;
                ensaio::inicia();
                avisa("Ensaio de degrau iniciado (10 s)", agora_ms);
            }
            break;

        case TipoCmd::PONTO:
            if (d.estado != Estado::CALIBRACAO) {
                avisa("Ponto so em calibracao", agora_ms);
            } else if (!rot.valida) {
                avisa("Sem rotacao valida para registrar", agora_ms);
            } else if (pwm_vr1::duty_alvo() - pwm_vr1::duty_atual() > DUTY_RAMPA_EPS) {
                avisa("Aguarde a rampa terminar", agora_ms);
            } else if (d.n_pontos >= cfg::FF_PONTOS_MAX) {
                avisa("Tabela cheia (16 pontos)", agora_ms);
            } else {
                d.pontos[d.n_pontos++] = {rot.rpm, pwm_vr1::duty_atual()};
                avisa("Ponto registrado", agora_ms);
            }
            break;

        case TipoCmd::FF_SALVA: {
            logica::PontoFF tab[cfg::FF_PONTOS_MAX];
            for (uint8_t i = 0; i < d.n_pontos; i++) tab[i] = d.pontos[i];
            const size_t n = logica::ff_prepara(tab, d.n_pontos);
            if (n == 0) {
                avisa("Tabela invalida: 2+ pontos e duty crescente com a rpm", agora_ms);
            } else if (persist::salvar_ff(tab, n)) {
                avisa("Tabela ff salva", agora_ms);
            } else {
                avisa("Falha ao salvar a tabela", agora_ms);
            }
            break;
        }

        case TipoCmd::FF_LIMPA:
            d.n_pontos = 0;
            avisa("Pontos descartados", agora_ms);
            break;
    }
}

/** Estado, relé e rpm pedidos por um CMD novo do S3 (modo REMOTO). */
void aplica_estado_remoto(const protocolo::Cmd& cmd, const persist::Parametros& par, uint32_t agora_ms) {
    Interno& d = s();
    const uint8_t f = cmd.flags;
    const bool quer_emerg = (f & protocolo::FLAG_EMERGENCIA) != 0;
    const bool quer_rele = (f & protocolo::FLAG_RELE) != 0;
    const bool rearmar_agora = (f & protocolo::FLAG_REARMAR) != 0;
    const bool borda_rearmar = rearmar_agora && !d.rearmar_anterior;  // só a borda de subida vale
    d.rearmar_anterior = rearmar_agora;
    d.led_pedido = static_cast<uint8_t>(f >> protocolo::FLAG_LED_DESLOC);

    if (quer_emerg) {
        if (d.estado != Estado::EMERGENCIA) entrar_em_emergencia();
        return;
    }
    if (borda_rearmar && em_parada_travada(d.estado)) {
        rearmar(agora_ms);
        return;
    }
    if (em_parada_travada(d.estado)) return;

    if (!quer_rele) d.exige_rele_baixo = false;
    if (quer_rele && d.exige_rele_baixo) {
        // Reinício: não parte sozinho só porque o supervisor continuou pedindo o relé
        if (d.aviso == nullptr) avisa("Pos-reinicio: peca rele aberto no S3 antes de LIGA", agora_ms);
        return;
    }
    if (quer_rele && d.estado == Estado::DESLIGADO) liga(false, agora_ms);
    else if (!quer_rele && em_operacao(d.estado)) desligar_ordenado();

    if (d.estado == Estado::OPERANDO) {
        d.nivel = NIVEL_RPM_DIRETO;
        d.rpm_alvo = limita_rpm_alvo(static_cast<float>(cmd.rpm_alvo), par);
    }
}

/**
 * Aplica um CMD novo do S3 (modo REMOTO). Só chega aqui CMD válido com seq nova (a tarefa_uart
 * descarta CRC errado e seq repetida), então a dose vale uma vez.
 */
void aplica_cmd_remoto(const protocolo::Cmd& cmd, const persist::Parametros& par, uint32_t agora_ms) {
    aplica_estado_remoto(cmd, par, agora_ms);
    if (cmd.dose_ms > 0) pede_dose(cmd.dose_ms, agora_ms);  // depois da transição de estado
}

/**
 * Tabela ff(): a salva na NVS ou, se não houver, os 13 pontos do seletor
 * (posições 1..12 e Pulse; duty = rpm × 100 / RPM_MOTOR_MAX, o que dá 100 % no topo).
 */
size_t monta_ff(const persist::Parametros& par, logica::PontoFF* tab) {
    if (par.ff_n >= cfg::FF_PONTOS_MIN) {
        for (size_t i = 0; i < par.ff_n; i++) tab[i] = par.ff[i];
        return par.ff_n;
    }
    size_t n = 0;
    for (uint8_t v = 1; v <= cfg::POSICAO_PULSE && n < cfg::FF_PONTOS_MAX; v++) {
        const float rpm = logica::rpm_da_velocidade(v, cfg::RPM_MOTOR_MAX, cfg::VELOCIDADES);
        tab[n++] = {rpm, rpm * 100.0f / cfg::RPM_MOTOR_MAX};
    }
    return logica::ff_prepara(tab, n);
}

/** Malha 2: ff(rpm_alvo) + PI. Em OPERANDO. */
void controla_rpm(const persist::Parametros& par, const rotacao::Leitura& rot) {
    Interno& d = s();
    d.rpm_alvo = limita_rpm_alvo(d.rpm_alvo, par);  // se rpm_max baixou em operação
    d.malha_fechada = false;
    d.pi_saturado = false;
    d.ff_duty = 0.0f;

    if (d.rpm_alvo <= 0.0f || !rele::liberado()) {
        logica::pi_zera(d.pi);
        pwm_vr1::definir_alvo(0.0f, par.duty_max);
        return;
    }

    logica::PontoFF tab[cfg::FF_PONTOS_MAX];
    const size_t n = monta_ff(par, tab);
    const float ff = logica::ff_duty(tab, n, d.rpm_alvo);
    d.ff_duty = ff;

    // A rampa de subida entra como limite superior efetivo (anti-windup)
    float u_max = pwm_vr1::duty_atual() + RAMPA_POR_CICLO;
    if (u_max > par.duty_max) u_max = par.duty_max;
    if (u_max > cfg::DUTY_TETO_ABSOLUTO) u_max = cfg::DUTY_TETO_ABSOLUTO;

    float duty;
    if (rot.valida) {
        const logica::PIParametros ganhos = {par.kp, par.ki};
        duty = logica::pi_passo(d.pi, ganhos, d.rpm_alvo - rot.rpm, ff, 0.0f, u_max, TS);
        d.malha_fechada = true;
        d.pi_saturado = duty >= u_max - 1e-3f;
    } else {
        // Motor parado (ou sensor mudo): sem rotação medida não há malha. Arranque em malha
        // aberta pelo ff() com rampa; a falha "sem rotação" protege se o motor não girar.
        logica::pi_zera(d.pi);
        duty = ff < u_max ? ff : u_max;
        d.pi_saturado = ff >= u_max;
    }
    pwm_vr1::definir_alvo(duty, par.duty_max);
}

/** Define os padrões dos LEDs conforme o estado e o modo. */
void atualiza_leds(const persist::Parametros& par, const rotacao::Leitura& rot) {
    const Interno& d = s();
    Padrao verde = Padrao::APAGADO;
    Padrao amarelo = Padrao::APAGADO;
    Padrao vermelho = Padrao::APAGADO;

    if (d.estado == Estado::FALHA) {
        vermelho = Padrao::FIXO;           // falha local sempre prevalece
    } else if (d.estado == Estado::EMERGENCIA) {
        vermelho = Padrao::PISCA_4HZ;      // emergência local sempre prevalece
    } else if (par.modo_remoto && d.comm_armada) {
        // Tabela 11 da monografia: código dos bits 4-7 do CMD (lib/logica/padroes_led.h)
        const logica::PadroesLeds pedido = logica::leds_do_codigo(d.led_pedido);
        verde = pedido.verde;
        amarelo = pedido.amarelo;
        vermelho = pedido.vermelho;
    } else {
        switch (d.estado) {
            case Estado::DESLIGADO:
                if (d.regime.bloqueio_ms > 0) amarelo = Padrao::PISCA_2HZ;
                else if (rele::ocupado()) amarelo = Padrao::FIXO;  // desligando
                else verde = Padrao::FIXO;
                break;
            case Estado::PARTINDO:
                amarelo = Padrao::FIXO;
                break;
            case Estado::OPERANDO: {
                const bool rampa = (pwm_vr1::duty_alvo() - pwm_vr1::duty_atual()) > DUTY_RAMPA_EPS;
                const bool transiente = d.rpm_alvo > 0.0f &&
                    (rot.rpm < d.rpm_alvo * (1.0f - RPM_TRANSIENTE_PCT) ||
                     rot.rpm > d.rpm_alvo * (1.0f + RPM_TRANSIENTE_PCT));
                if (rampa || transiente) amarelo = Padrao::FIXO;
                else if (rot.valida && rot.rpm > 0.0f) verde = Padrao::PISCA_1HZ;
                else verde = Padrao::FIXO;
                break;
            }
            case Estado::CALIBRACAO:
                amarelo = Padrao::PISCA_2HZ;
                break;
            case Estado::FALHA:
            case Estado::EMERGENCIA:
                break;
        }
    }
    leds::definir(Cor::VERDE, verde);
    leds::definir(Cor::AMARELO, amarelo);
    leds::definir(Cor::VERMELHO, vermelho);
}

void publica_snapshot(const rotacao::Leitura& rot, const corrente::Medida& cor,
                      const persist::Parametros& par) {
    Interno& d = s();
    Status st = {};
    st.estado = d.estado;
    // d.falhas só tem as falhas travadas. Regime e SCT inválido são informativos e não travam nada.
    st.falhas = static_cast<uint8_t>(d.falhas | (d.regime.bloqueio_ms > 0 ? protocolo::FALHA_REGIME : 0) |
                                     (cor.valida && cor.sct_invalido ? protocolo::FALHA_SCT_INVALIDO : 0));
    st.aviso = d.aviso;
    st.rele_fechado = rele::fechado();
    st.exige_heartbeat = d.exige_hb;
    st.sem_motor = d.sem_motor;
    st.modo_remoto = par.modo_remoto;
    st.web_override_remoto = d.web_override_remoto;
    st.malha_fechada = d.malha_fechada;
    st.pulse_ativo = d.pulse.ativo;
    st.nivel = d.nivel;
    st.rpm_alvo = d.rpm_alvo;
    st.rpm = rot.rpm;
    st.hz = rot.hz;
    st.periodo_us = rot.periodo_us;
    st.bordas_por_s = rot.bordas_por_s;
    st.bordas_total = rot.bordas_total;
    st.rejeitadas = rot.rejeitadas;
    st.rot_valida = rot.valida;
    st.duty_atual = pwm_vr1::duty_atual();
    st.duty_alvo = pwm_vr1::duty_alvo();
    st.integral = d.pi.integral;
    st.i_rms_a = cor.i_rms_a;
    st.i_rms_ma = cor.i_rms_ma;
    st.corr_valida = cor.valida;
    st.corr_simulada = cor.simulada;
    st.pi_saturado = d.pi_saturado;
    st.ff_duty = d.ff_duty;
    st.ligado_ms = d.regime.ligado_ms;
    st.bloqueio_ms = d.regime.bloqueio_ms;
    st.leds[0] = static_cast<uint8_t>(leds::padrao(Cor::VERDE));
    st.leds[1] = static_cast<uint8_t>(leds::padrao(Cor::AMARELO));
    st.leds[2] = static_cast<uint8_t>(leds::padrao(Cor::VERMELHO));
    st.pontos_cal = d.n_pontos;
    for (uint8_t i = 0; i < d.n_pontos; i++) st.pontos[i] = d.pontos[i];
    st.ensaio = static_cast<uint8_t>(ensaio::fase());
    st.ensaio_amostras = static_cast<uint16_t>(ensaio::quantas());
    st.gravacao_liberada = logica::pode_gravar_flash(d.estado == Estado::DESLIGADO, rele::fechado());

    portENTER_CRITICAL(&d.trava);
    d.snapshot = st;
    portEXIT_CRITICAL(&d.trava);
}

}  // namespace

void iniciar() {
    Interno& d = s();
    d.fila = xQueueCreate(cfg::FILA_COMANDOS_TAM, sizeof(Comando));
    // Segurança de inicialização: após qualquer reset a máquina está DESLIGADA, com rpm_alvo = 0,
    // duty = 0, relé aberto e bomba desligada. Nenhum comando (LIGA, NIVEL, RPM) é gravado na NVS,
    // então nada disso é restaurado. No modo REMOTO, um relé pedido pelo S3 só vale depois de ele
    // ter pedido "relé aberto" ao menos uma vez neste boot (exige_rele_baixo).
    d.estado = Estado::DESLIGADO;
    d.falhas = 0;
    d.exige_rele_baixo = true;
    zera_malha();
    pwm_vr1::zerar_imediato();
    rele::abrir_imediato();
    bomba::desliga_imediato();
    d.cmd_visto = remoto::ler().contador;
    publica_snapshot(rotacao::Leitura{}, corrente::Medida{}, persist::obter());
}

bool enviar(const Comando& c) {
    return xQueueSend(s().fila, &c, 0) == pdTRUE;
}

void heartbeat() {
    s().ultimo_hb_ms.store(millis());
}

void passo(int64_t agora_us, bool falha_prazo) {
    Interno& d = s();
    const uint32_t agora_ms = static_cast<uint32_t>(agora_us / 1000);

    // Tempo decorrido real, com resto em us para não perder tempo ao arredondar
    const uint32_t dt_us = d.primeiro ? cfg::CONTROLE_PERIODO_US : static_cast<uint32_t>(agora_us - d.ultimo_us);
    d.primeiro = false;
    d.ultimo_us = agora_us;
    d.resto_us += dt_us;
    const uint32_t dt_ms = d.resto_us / 1000;
    d.resto_us %= 1000;

    // 1) Sensores: corrente a cada 5 ciclos (100 ms), rotação todo ciclo
    if (++d.ciclos_corrente >= cfg::ADC_CICLOS_POR_RMS) {
        d.ciclos_corrente = 0;
        corrente::processa(static_cast<uint32_t>(agora_us));
    }
    const persist::Parametros par = persist::obter();
    rotacao::atualiza(static_cast<uint32_t>(agora_us), par.ppr);
    const rotacao::Leitura rot = rotacao::ler();
    const corrente::Medida cor = corrente::ler();

    // 2) Comando do S3 (modo REMOTO) e comandos locais
    uint8_t falhas_novas = 0;
    if (par.modo_remoto) {
        const remoto::UltimoCmd r = remoto::ler();
        if (r.recebido && r.contador != d.cmd_visto) {
            d.cmd_visto = r.contador;
            d.comm_armada = true;
            if (!d.web_override_remoto) aplica_cmd_remoto(r.cmd, par, agora_ms);
        }
        // Prazo de comunicação: 3 CMD perdidos seguidos (150 ms)
        if (d.comm_armada && logica::comunicacao_expirou(agora_ms, r.t_rx_ms, cfg::UART_PRAZO_CMD_MS)) {
            falhas_novas |= protocolo::FALHA_COMUNICACAO;
        }
    } else {
        d.comm_armada = false;
    }

    Comando c;
    while (xQueueReceive(d.fila, &c, 0) == pdTRUE) tratar_comando(c, par, rot, agora_ms);

    if (d.aviso != nullptr && static_cast<int32_t>(agora_ms - d.aviso_ate_ms) >= 0) d.aviso = nullptr;

    // 3) Falhas
    const bool rele_fechado = rele::fechado();
    if (!em_parada_travada(d.estado)) {
        if (rele_fechado && logica::sobre_rotacao(rot.rpm, par.rpm_max)) {
            falhas_novas |= protocolo::FALHA_SOBRE_ROTACAO;
        }
        if (d.sem_motor) {
            d.det_sem_rot = logica::DetectorSemRotacao();
        } else if (logica::sem_rotacao(d.det_sem_rot, pwm_vr1::duty_atual(), cfg::SEM_ROT_DUTY_MIN,
                                       rot.rpm, rele_fechado, dt_ms, cfg::SEM_ROT_TEMPO_MS)) {
            falhas_novas |= protocolo::FALHA_SEM_ROTACAO;
        }
        const uint32_t i_max_ma = static_cast<uint32_t>(par.i_max_a * cfg::CORRENTE_MA_POR_A);
        if (rele_fechado && logica::sobre_corrente_valida(cor.valida, cor.i_rms_ma, i_max_ma)) {
            falhas_novas |= protocolo::FALHA_SOBRECORRENTE;
        }
        if (falha_prazo && em_operacao(d.estado)) falhas_novas |= protocolo::FALHA_PRAZO;
    }
    if (falhas_novas != 0) {
        if (!em_parada_travada(d.estado)) entrar_em_falha(falhas_novas);
        else d.falhas = static_cast<uint8_t>(d.falhas | (falhas_novas & protocolo::FALHA_COMUNICACAO));
    }

    // 4) Regime do fabricante: 10 min ligado, 20 min de bloqueio (só com carga pesada)
    const bool regime_estourou = logica::regime_passo(
        d.regime,
        rele::fechado() && logica::carga_pesada(pwm_vr1::duty_atual(), cfg::REGIME_DUTY_MINIMO_PCT),
        dt_ms, cfg::REGIME_MAX_LIGADO_MS, cfg::REGIME_BLOQUEIO_MS);
    if (regime_estourou && em_operacao(d.estado)) {
        desligar_ordenado();
        avisa("Regime do fabricante: desligado por 20 min", agora_ms);
    }

    // 5) Homem-morto da interface web (modo LOCAL, quando o LIGA veio da web)
    if (d.exige_hb && (d.estado == Estado::OPERANDO || d.estado == Estado::CALIBRACAO) &&
        logica::heartbeat_expirou(agora_ms, d.ultimo_hb_ms.load(), cfg::HEARTBEAT_TIMEOUT_MS)) {
        desligar_imediato();
        avisa("Sem heartbeat: motor desligado", agora_ms);
    }

    // 6) Lei de controle
    // Pulse (posição 13): expira sozinho sem renovação; enquanto ativo, alvo = máxima
    const logica::PulseEvento ev_pulse = logica::pulse_passo(d.pulse, agora_ms, dt_ms,
                                                             cfg::PULSE_RENOVA_MS, cfg::PULSE_MAX_MS);
    if (ev_pulse == logica::PulseEvento::CAIU) {
        d.nivel = 0;      // caiu: volta à posição 0
        d.rpm_alvo = 0.0f;
    }
    if (d.pulse.ativo && em_operacao(d.estado)) {
        d.nivel = cfg::POSICAO_PULSE;
        d.rpm_alvo = limita_rpm_alvo(cfg::RPM_MOTOR_MAX, par);
    }
    const bool gravando = ensaio::fase() == ensaio::Fase::GRAVANDO;
    if (gravando && d.estado != Estado::OPERANDO) {
        ensaio::interrompe();  // falha, desligamento ou calibração no meio do ensaio
        avisa("Ensaio interrompido", agora_ms);
    } else if (gravando && ensaio::momento_do_degrau()) {
        d.rpm_alvo = d.alvo_degrau;  // aplica o degrau no alvo
    }
    switch (d.estado) {
        case Estado::OPERANDO:
            controla_rpm(par, rot);
            break;
        case Estado::CALIBRACAO:
            // PI desligado: o duty manual foi definido por DUTY
            logica::pi_zera(d.pi);
            d.malha_fechada = false;
            break;
        case Estado::DESLIGADO:
        case Estado::PARTINDO:
        case Estado::FALHA:
        case Estado::EMERGENCIA:
            logica::pi_zera(d.pi);
            d.malha_fechada = false;
            pwm_vr1::definir_alvo(0.0f, par.duty_max);  // fora de OPERANDO/CALIBRACAO: duty 0
            break;
    }

    // 7) Atuadores
    pwm_vr1::passo(TS, par.duty_max);
    rele::passo(dt_ms, pwm_vr1::duty_atual() <= 0.0f);
    bomba::passo(bomba_permitida());  // pulso da bomba: liga e desliga neste ciclo, sem delay()

    // 7b) Ensaio de degrau: grava a amostra deste ciclo (a 50 Hz)
    if (ensaio::fase() == ensaio::Fase::GRAVANDO) {
        ensaio::amostra(d.rpm_alvo, rot.rpm, pwm_vr1::duty_atual(), cor.i_rms_ma);
        if (ensaio::fase() == ensaio::Fase::PRONTO) {  // terminou: devolve o alvo anterior
            d.rpm_alvo = d.alvo_anterior;
            avisa("Ensaio de degrau concluido", agora_ms);
        }
    }

    // 8) Fim da partida: libera o PI
    if (d.estado == Estado::PARTINDO && rele::liberado()) {
        d.estado = Estado::OPERANDO;
        zera_malha();
        d.ultimo_hb_ms.store(agora_ms);  // dá 2 s de tolerância ao primeiro heartbeat
    }

    atualiza_leds(par, rot);
    leds::passo(agora_ms);  // escreve os padrões nos pinos dos três LEDs (não bloqueia)
    publica_snapshot(rot, cor, par);
}

Status status() {
    Interno& d = s();
    portENTER_CRITICAL(&d.trava);
    const Status st = d.snapshot;
    portEXIT_CRITICAL(&d.trava);
    return st;
}

bool gravacao_liberada() {
    return status().gravacao_liberada;
}

const char* nome_estado(Estado e) {
    switch (e) {
        case Estado::DESLIGADO: return "DESLIGADO";
        case Estado::PARTINDO: return "PARTINDO";
        case Estado::OPERANDO: return "OPERANDO";
        case Estado::CALIBRACAO: return "CALIBRACAO";
        case Estado::FALHA: return "FALHA";
        case Estado::EMERGENCIA: return "EMERGENCIA";
    }
    return "?";
}

void texto_falhas(uint8_t mascara, char* buf, size_t tam) {
    struct Item { uint8_t bit; const char* nome; };
    static const Item itens[] = {
        {protocolo::FALHA_SEM_ROTACAO, "SEM_ROTACAO"},
        {protocolo::FALHA_SOBRE_ROTACAO, "SOBRE_ROTACAO"},
        {protocolo::FALHA_SOBRECORRENTE, "SOBRECORRENTE"},
        {protocolo::FALHA_COMUNICACAO, "COMUNICACAO"},
        {protocolo::FALHA_PRAZO, "PRAZO"},
        {protocolo::FALHA_REGIME, "REGIME"},
        {protocolo::FALHA_SCT_INVALIDO, "SCT_INVALIDO"},
    };
    if (tam == 0) return;
    buf[0] = '\0';
    size_t uso = 0;
    for (const Item& it : itens) {
        if ((mascara & it.bit) == 0) continue;
        const int n = snprintf(buf + uso, tam - uso, "%s%s", uso > 0 ? "+" : "", it.nome);
        if (n < 0 || static_cast<size_t>(n) >= tam - uso) break;
        uso += static_cast<size_t>(n);
    }
}

}  // namespace seguranca
