#include "bomba.h"

#include <Arduino.h>
#include <esp_timer.h>

#include "config.h"

namespace bomba {

namespace {

struct Estado {
    logica::PulsoBomba pulso;
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    Info pub = {};
};

Estado& estado() {
    static Estado e;
    return e;
}

void escreve(bool ligar) {
    const bool nivel = cfg::BOMBA_ATIVA_ALTO ? ligar : !ligar;
    digitalWrite(cfg::PIN_BOMBA, nivel ? HIGH : LOW);
}

/** Publica o estado para os outros núcleos. */
void publica(Estado& e) {
    Info i = {};
    i.ligada = e.pulso.ligada();
    i.acumulado_ms = e.pulso.acumulado_ms();
    i.iniciadas = e.pulso.iniciadas();
    i.concluidas = e.pulso.concluidas();
    i.abortadas = e.pulso.abortadas();
    i.rejeitadas = e.pulso.rejeitadas();
    i.negadas = e.pulso.negadas();
    i.limitadas = e.pulso.limitadas();
    portENTER_CRITICAL(&e.trava);
    e.pub = i;
    portEXIT_CRITICAL(&e.trava);
}

}  // namespace

void iniciar() {
    escreve(false);  // nível seguro antes de virar saída
    pinMode(cfg::PIN_BOMBA, OUTPUT);
    escreve(false);
    publica(estado());
}

logica::PulsoBomba::Pedido pede(uint32_t dose_ms, bool permitido) {
    Estado& e = estado();
    const logica::PulsoBomba::Pedido p = e.pulso.pede(dose_ms, cfg::DOSE_MS_MAX, permitido);
    publica(e);
    return p;
}

void passo(bool permitido) {
    Estado& e = estado();
    switch (e.pulso.decide(permitido, esp_timer_get_time())) {
        case logica::PulsoBomba::Acao::LIGAR:
            escreve(true);
            e.pulso.ligou(esp_timer_get_time());  // timestamp logo após ligar o MOSFET
            break;
        case logica::PulsoBomba::Acao::DESLIGAR: {
            const int64_t t_us = esp_timer_get_time();  // timestamp logo antes de desligar
            escreve(false);
            if (permitido) e.pulso.desligou(t_us);
            else e.pulso.aborta(t_us);
            break;
        }
        case logica::PulsoBomba::Acao::NADA:
            break;
    }
    publica(e);
}

void desliga_imediato() {
    Estado& e = estado();
    if (e.pulso.ligada()) {
        const int64_t t_us = esp_timer_get_time();
        escreve(false);
        e.pulso.aborta(t_us);
    } else {
        escreve(false);
        e.pulso.cancela_pendente();
    }
    publica(e);
}

Info ler() {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    const Info i = e.pub;
    portEXIT_CRITICAL(&e.trava);
    return i;
}

}  // namespace bomba
