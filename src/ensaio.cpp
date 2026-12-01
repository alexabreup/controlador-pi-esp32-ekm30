#include "ensaio.h"

#include "config.h"
#include "logica.h"

namespace ensaio {

namespace {

constexpr float DUTY_X100 = 100.0f;
constexpr float U16_MAX = 65535.0f;

struct Estado {
    Amostra buf[cfg::ENSAIO_AMOSTRAS] = {};
    volatile size_t n = 0;
    volatile Fase fase = Fase::PARADO;
};

Estado& estado() {
    static Estado e;
    return e;
}

uint16_t para_u16(float v) {
    return static_cast<uint16_t>(logica::limita(v + 0.5f, 0.0f, U16_MAX));
}

}  // namespace

void inicia() {
    Estado& e = estado();
    e.n = 0;
    __sync_synchronize();
    e.fase = Fase::GRAVANDO;
}

bool momento_do_degrau() {
    const Estado& e = estado();
    return e.fase == Fase::GRAVANDO && e.n == cfg::ENSAIO_PRE_AMOSTRAS;
}

void amostra(float rpm_alvo, float rpm, float duty, uint32_t i_rms_ma) {
    Estado& e = estado();
    if (e.fase != Fase::GRAVANDO) return;
    Amostra& a = e.buf[e.n];
    a.rpm_alvo = para_u16(rpm_alvo);
    a.rpm = para_u16(rpm);
    a.duty_x100 = para_u16(duty * DUTY_X100);
    a.i_rms_ma = para_u16(static_cast<float>(i_rms_ma));
    e.n = e.n + 1;
    if (e.n >= cfg::ENSAIO_AMOSTRAS) {
        __sync_synchronize();  // dados gravados antes de publicar a fase
        e.fase = Fase::PRONTO;
    }
}

void interrompe() {
    Estado& e = estado();
    if (e.fase != Fase::GRAVANDO) return;
    __sync_synchronize();
    e.fase = Fase::PRONTO;
}

Fase fase() { return estado().fase; }
size_t quantas() { return estado().n; }

Amostra obter(size_t i) {
    const Estado& e = estado();
    return i < cfg::ENSAIO_AMOSTRAS ? e.buf[i] : Amostra{};
}

}  // namespace ensaio
