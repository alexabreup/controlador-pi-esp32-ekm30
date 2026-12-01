/**
 * console - Comandos de texto na serial (115200) e telemetria CSV a cada 250 ms.
 *
 * Comandos: STATUS, LIGA, DESLIGA, NIVEL:n, DUTY:x, CAL:ON/OFF, SALVA:V1, SALVA:V2,
 *           PPR:n, DUTY_MAX:x, RPM_MAX:x, EMERG, REARMA, HEADER
 */
#pragma once

#include <stdint.h>

namespace console {

/** Inicia a serial e imprime o cabeçalho CSV. */
void iniciar();

/** Lê a serial e imprime a telemetria quando vence o período. Chamar a cada ~50 ms. */
void passo(uint32_t agora_ms);

}  // namespace console
