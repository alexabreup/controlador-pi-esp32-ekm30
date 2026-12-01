#include "padroes_led.h"

namespace logica {

namespace {

// Meio período (tempo aceso = tempo apagado) de cada frequência, em ms
constexpr uint32_t MEIO_1HZ_MS = 500;
constexpr uint32_t MEIO_2HZ_MS = 250;
constexpr uint32_t MEIO_4HZ_MS = 125;
constexpr uint32_t MEIO_0_5HZ_MS = 1000;
constexpr uint32_t MEIO_0_2HZ_MS = 2500;

/** Primeira metade do período: aceso. */
bool fase_alta(uint32_t agora_ms, uint32_t meio_ms) {
    return ((agora_ms / meio_ms) % 2U) == 0U;
}

}  // namespace

PadroesLeds leds_do_codigo(uint8_t codigo) {
    using P = PadraoLed;
    switch (codigo) {
        case 0: return {P::APAGADO, P::APAGADO, P::APAGADO};
        case 1: return {P::FIXO, P::APAGADO, P::APAGADO};
        case 2: return {P::APAGADO, P::PISCA_1HZ, P::APAGADO};
        case 3: return {P::ALT_2HZ_A, P::ALT_2HZ_B, P::APAGADO};  // verde alterna com o amarelo
        case 4: return {P::APAGADO, P::FIXO, P::PISCA_2HZ};
        case 5: return {P::APAGADO, P::PISCA_2HZ, P::FIXO};
        case 6: return {P::PISCA_0_5HZ, P::FIXO, P::APAGADO};
        case 7: return {P::APAGADO, P::ALT_1HZ_A, P::ALT_1HZ_B};  // amarelo alterna com o vermelho
        case 8: return {P::APAGADO, P::APAGADO, P::FIXO};
        case 9: return {P::PISCA_0_2HZ, P::APAGADO, P::APAGADO};
        case 10: return {P::PISCA_4HZ, P::PISCA_4HZ, P::PISCA_4HZ};
        default: return {P::APAGADO, P::APAGADO, P::APAGADO};     // 11 a 15 e qualquer outro
    }
}

bool led_aceso(PadraoLed padrao, uint32_t agora_ms) {
    switch (padrao) {
        case PadraoLed::APAGADO: return false;
        case PadraoLed::FIXO: return true;
        case PadraoLed::PISCA_1HZ: return fase_alta(agora_ms, MEIO_1HZ_MS);
        case PadraoLed::PISCA_2HZ: return fase_alta(agora_ms, MEIO_2HZ_MS);
        case PadraoLed::PISCA_4HZ: return fase_alta(agora_ms, MEIO_4HZ_MS);
        case PadraoLed::PISCA_0_5HZ: return fase_alta(agora_ms, MEIO_0_5HZ_MS);
        case PadraoLed::PISCA_0_2HZ: return fase_alta(agora_ms, MEIO_0_2HZ_MS);
        case PadraoLed::ALT_1HZ_A: return fase_alta(agora_ms, MEIO_1HZ_MS);
        case PadraoLed::ALT_1HZ_B: return !fase_alta(agora_ms, MEIO_1HZ_MS);
        case PadraoLed::ALT_2HZ_A: return fase_alta(agora_ms, MEIO_2HZ_MS);
        case PadraoLed::ALT_2HZ_B: return !fase_alta(agora_ms, MEIO_2HZ_MS);
    }
    return false;
}

}  // namespace logica
