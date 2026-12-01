/**
 * leds - Três LEDs de estado com padrões não bloqueantes.
 *
 * Os padrões (fixo, 0,2 Hz, 0,5 Hz, 1 Hz, 2 Hz, 4 Hz e alternância em fase oposta entre dois LEDs)
 * e a Tabela 11 dos códigos do S3 ficam em lib/logica/padroes_led.h, como lógica pura testada.
 */
#pragma once

#include <stdint.h>

#include "padroes_led.h"

namespace leds {

enum class Cor : uint8_t { VERDE = 0, AMARELO = 1, VERMELHO = 2 };
constexpr uint8_t NUM_LEDS = 3;

using Padrao = logica::PadraoLed;

/** Configura os pinos (apagados). */
void iniciar();

/** Autoteste: acende os três LEDs em sequência (300 ms cada). Só no setup (usa delay). */
void autoteste();

/** Define o padrão de um LED. */
void definir(Cor cor, Padrao padrao);

/** Atualiza as saídas conforme o tempo. Chamar a cada ciclo de controle. */
void passo(uint32_t agora_ms);

Padrao padrao(Cor cor);

}  // namespace leds
