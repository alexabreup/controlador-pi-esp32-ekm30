/**
 * padroes_led.h - Padrões dos três LEDs e a Tabela 11 da monografia (PURO, sem hardware).
 *
 * O código de LED vem nos bits 4-7 do campo flags do CMD do S3 (0 a 15). É a mesma tabela do S3;
 * o buzzer existe só no S3. Os ids dos padrões são enviados à interface web, que espelha os LEDs.
 */
#pragma once

#include <stdint.h>

namespace logica {

/** Padrão de um LED. Os valores numéricos fazem parte do JSON da telemetria (campo "leds"). */
enum class PadraoLed : uint8_t {
    APAGADO = 0,
    FIXO = 1,
    PISCA_1HZ = 2,
    PISCA_2HZ = 3,
    PISCA_4HZ = 4,
    PISCA_0_5HZ = 5,
    PISCA_0_2HZ = 6,
    ALT_1HZ_A = 7,   // 1 Hz; acende quando o par ALT_1HZ_B está apagado
    ALT_1HZ_B = 8,   // 1 Hz em fase oposta a ALT_1HZ_A
    ALT_2HZ_A = 9,   // 2 Hz; acende quando o par ALT_2HZ_B está apagado
    ALT_2HZ_B = 10   // 2 Hz em fase oposta a ALT_2HZ_A
};

struct PadroesLeds {
    PadraoLed verde;
    PadraoLed amarelo;
    PadraoLed vermelho;
};

constexpr uint8_t LED_CODIGOS = 16;  // códigos 0 a 15 (4 bits)

/** Tabela 11: código do CMD -> padrão de cada LED. Códigos 11 a 15 (e acima de 15) apagam tudo. */
PadroesLeds leds_do_codigo(uint8_t codigo);

/** Estado instantâneo (aceso ou apagado) de um LED com o padrão dado, no instante agora_ms. */
bool led_aceso(PadraoLed padrao, uint32_t agora_ms);

}  // namespace logica
