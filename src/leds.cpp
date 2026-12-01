#include "leds.h"

#include <Arduino.h>

#include "config.h"
#include "logica.h"

namespace leds {

namespace {

struct Estado {
    Padrao padroes[NUM_LEDS] = {Padrao::APAGADO, Padrao::APAGADO, Padrao::APAGADO};
};

Estado& estado() {
    static Estado e;
    return e;
}

uint8_t pino(uint8_t i) {
    static const uint8_t pinos[NUM_LEDS] = {cfg::PIN_LED_VERDE, cfg::PIN_LED_AMARELO,
                                            cfg::PIN_LED_VERMELHO};
    return pinos[i];
}

}  // namespace

void iniciar() {
    for (uint8_t i = 0; i < NUM_LEDS; i++) {
        digitalWrite(pino(i), LOW);
        pinMode(pino(i), OUTPUT);
    }
}

void autoteste() {
    for (uint8_t i = 0; i < NUM_LEDS; i++) {
        digitalWrite(pino(i), HIGH);
        delay(cfg::LED_AUTOTESTE_MS);  // permitido: só no setup, antes das tarefas
        digitalWrite(pino(i), LOW);
    }
}

void definir(Cor cor, Padrao p) { estado().padroes[static_cast<uint8_t>(cor)] = p; }

void passo(uint32_t agora_ms) {
    Estado& e = estado();
    for (uint8_t i = 0; i < NUM_LEDS; i++) {
        digitalWrite(pino(i), logica::led_aceso(e.padroes[i], agora_ms) ? HIGH : LOW);
    }
}

Padrao padrao(Cor cor) { return estado().padroes[static_cast<uint8_t>(cor)]; }

}  // namespace leds
