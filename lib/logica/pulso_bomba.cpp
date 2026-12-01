#include "pulso_bomba.h"

namespace logica {

namespace {
constexpr uint32_t US_POR_MS = 1000;
}

PulsoBomba::Pedido PulsoBomba::pede(uint32_t dose_ms, uint32_t dose_max_ms, bool permitido) {
    if (dose_ms == 0) return Pedido::IGNORADO_ZERO;
    if (ocupada()) {
        rejeitadas_++;
        return Pedido::REJEITADO;
    }
    if (!permitido) {
        negadas_++;
        return Pedido::NEGADO;
    }
    if (dose_ms > dose_max_ms) {
        dose_ms = dose_max_ms;
        limitadas_++;
    }
    if (dose_ms == 0) return Pedido::IGNORADO_ZERO;  // dose_max zerado desativa a bomba
    dose_us_ = dose_ms * US_POR_MS;
    pendente_ = true;
    return Pedido::INICIADO;
}

PulsoBomba::Acao PulsoBomba::decide(bool permitido, int64_t agora_us) {
    if (ligada_) {
        if (!permitido) {
            abortando_ = true;
            return Acao::DESLIGAR;
        }
        const int64_t decorrido_us = agora_us - t_on_us_;
        return decorrido_us >= static_cast<int64_t>(dose_us_) ? Acao::DESLIGAR : Acao::NADA;
    }
    if (pendente_) {
        if (permitido) return Acao::LIGAR;
        pendente_ = false;  // deixou de ser permitido antes de ligar
        negadas_++;
    }
    return Acao::NADA;
}

void PulsoBomba::ligou(int64_t t_us) {
    pendente_ = false;
    ligada_ = true;
    abortando_ = false;
    t_on_us_ = t_us;
    iniciadas_++;
}

void PulsoBomba::desligou(int64_t t_us) {
    if (!ligada_) return;
    const int64_t real_us = t_us - t_on_us_;
    if (real_us > 0) acum_us_ += static_cast<uint64_t>(real_us);
    ligada_ = false;
    if (abortando_) abortadas_++;
    else concluidas_++;
    abortando_ = false;
}

void PulsoBomba::aborta(int64_t t_us) {
    if (!ligada_) return;
    abortando_ = true;
    desligou(t_us);
}

void PulsoBomba::cancela_pendente() {
    if (pendente_) {
        pendente_ = false;
        negadas_++;
    }
}

}  // namespace logica
