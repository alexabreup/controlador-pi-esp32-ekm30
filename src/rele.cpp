#include "rele.h"

#include <Arduino.h>

#include "config.h"

namespace rele {

namespace {

struct Estado {
    Fase fase = Fase::ABERTO;
    uint32_t acum_ms = 0;  // tempo acumulado na fase atual
};

Estado& estado() {
    static Estado e;
    return e;
}

void escreve(bool fechar) {
    const bool nivel = cfg::RELE_ATIVO_ALTO ? fechar : !fechar;
    digitalWrite(cfg::PIN_RELE, nivel ? HIGH : LOW);
}

void escreve_reservados_desligados() {
    const uint8_t pinos[] = {cfg::PIN_RELE_K2, cfg::PIN_RELE_K3, cfg::PIN_RELE_K4};
    const bool nivel_desligado = cfg::RELE_ATIVO_ALTO ? LOW : HIGH;
    for (const uint8_t pino : pinos) digitalWrite(pino, nivel_desligado);
}

void vai_para(Fase f) {
    estado().fase = f;
    estado().acum_ms = 0;
}

}  // namespace

void iniciar() {
    const uint8_t pinos[] = {cfg::PIN_RELE_K1, cfg::PIN_RELE_K2, cfg::PIN_RELE_K3, cfg::PIN_RELE_K4};
    const bool nivel_desligado = cfg::RELE_ATIVO_ALTO ? LOW : HIGH;
    for (const uint8_t pino : pinos) {
        digitalWrite(pino, nivel_desligado);
        pinMode(pino, OUTPUT);
        digitalWrite(pino, nivel_desligado);
    }
    escreve_reservados_desligados();
    escreve(false);
    vai_para(Fase::ABERTO);
}

void iniciar_partida() {
    if (estado().fase == Fase::ABERTO) vai_para(Fase::AGUARDA_ZERO);
}

void iniciar_desligamento() {
    switch (estado().fase) {
        case Fase::AGUARDA_ZERO:  // ainda não fechou
            vai_para(Fase::ABERTO);
            break;
        case Fase::ESTABILIZANDO:
        case Fase::PRONTO:
            vai_para(Fase::DESLIGANDO);
            break;
        case Fase::ABERTO:
        case Fase::DESLIGANDO:
            break;
    }
}

void abrir_imediato() {
    escreve(false);
    vai_para(Fase::ABERTO);
}

void passo(uint32_t dt_ms, bool duty_zero) {
    Estado& e = estado();
    switch (e.fase) {
        case Fase::AGUARDA_ZERO:
            // O tempo só conta enquanto o duty estiver realmente em 0
            e.acum_ms = duty_zero ? e.acum_ms + dt_ms : 0;
            if (e.acum_ms >= cfg::REL_ZERO_PREVIO_MS) {
                escreve(true);
                vai_para(Fase::ESTABILIZANDO);
            }
            break;
        case Fase::ESTABILIZANDO:
            e.acum_ms += dt_ms;
            if (e.acum_ms >= cfg::REL_ESTABILIZA_MS) vai_para(Fase::PRONTO);
            break;
        case Fase::DESLIGANDO:
            e.acum_ms = duty_zero ? e.acum_ms + dt_ms : 0;
            if (e.acum_ms >= cfg::REL_DESLIGA_MS) {
                escreve(false);
                vai_para(Fase::ABERTO);
            }
            break;
        case Fase::ABERTO:
        case Fase::PRONTO:
            break;
    }
}

bool fechado() {
    const Fase f = estado().fase;
    return f == Fase::ESTABILIZANDO || f == Fase::PRONTO || f == Fase::DESLIGANDO;
}

bool liberado() { return estado().fase == Fase::PRONTO; }

bool ocupado() {
    const Fase f = estado().fase;
    return f == Fase::AGUARDA_ZERO || f == Fase::ESTABILIZANDO || f == Fase::DESLIGANDO;
}

Fase fase() { return estado().fase; }

}  // namespace rele
