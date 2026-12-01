#include "remoto.h"

#include <Arduino.h>

namespace remoto {

namespace {

struct Estado {
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    UltimoCmd ultimo = {};
    Contadores cont = {};
};

Estado& estado() {
    static Estado e;
    return e;
}

/** Executa f sob a trava. */
template <typename F>
void sob_trava(F&& f) {
    Estado& e = estado();
    portENTER_CRITICAL(&e.trava);
    f(e);
    portEXIT_CRITICAL(&e.trava);
}

}  // namespace

void publica(const protocolo::Cmd& c, uint32_t agora_ms) {
    sob_trava([&](Estado& e) {
        e.ultimo.recebido = true;
        e.ultimo.t_rx_ms = agora_ms;
        e.ultimo.contador++;
        e.ultimo.cmd = c;
        e.cont.cmd_ok++;
    });
}

UltimoCmd ler() {
    UltimoCmd u;
    sob_trava([&](Estado& e) { u = e.ultimo; });
    return u;
}

void conta_crc_erro() { sob_trava([](Estado& e) { e.cont.crc_erro++; }); }
void conta_tipo_erro() { sob_trava([](Estado& e) { e.cont.tipo_erro++; }); }
void conta_seq_repetida() { sob_trava([](Estado& e) { e.cont.seq_repetida++; }); }
void conta_cmd_perdidos(uint32_t n) { sob_trava([n](Estado& e) { e.cont.cmd_perdidos += n; }); }

void conta_bytes(uint32_t n, uint32_t descartados_total) {
    sob_trava([=](Estado& e) {
        e.cont.bytes_rx += n;
        e.cont.bytes_descartados = descartados_total;
    });
}

void conta_erro_uart() { sob_trava([](Estado& e) { e.cont.erros_uart++; }); }

void conta_resposta(uint32_t resp_us, uint32_t prazo_us) {
    sob_trava([=](Estado& e) {
        e.cont.tel_enviados++;
        e.cont.resp_ultima_us = resp_us;
        if (resp_us > e.cont.resp_max_us) e.cont.resp_max_us = resp_us;
        if (resp_us > prazo_us) e.cont.resp_acima_prazo++;
    });
}

Contadores contadores() {
    Contadores c;
    sob_trava([&](Estado& e) { c = e.cont; });
    return c;
}

void zera_contadores() {
    sob_trava([](Estado& e) { e.cont = Contadores(); });
}

}  // namespace remoto
