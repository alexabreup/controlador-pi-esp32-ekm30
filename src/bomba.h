/**
 * bomba - Bomba peristáltica (GPIO33, MOSFET IRLZ44N, ativo alto) e seu pulso temporizado.
 *
 * Chamado só pela tarefa de controle (núcleo 1), sem delay(): o pulso é decidido a cada ciclo
 * de 20 ms por logica::PulsoBomba. O tempo REAL ligado é medido com esp_timer_get_time(),
 * com o timestamp tirado junto do acionamento do MOSFET, e acumulado em bomba_ms_acum.
 */
#pragma once

#include <stdint.h>

#include "pulso_bomba.h"

namespace bomba {

/** Contadores e acumulado (cópia segura entre tarefas). */
struct Info {
    bool ligada;
    uint32_t acumulado_ms;  // tempo real com o MOSFET ligado; nunca zera até reiniciar
    uint32_t iniciadas;
    uint32_t concluidas;
    uint32_t abortadas;
    uint32_t rejeitadas;    // dose recebida com pulso em andamento ou pendente
    uint32_t negadas;       // dose recebida com a bomba não permitida
    uint32_t limitadas;     // dose acima de DOSE_MS_MAX
};

/** Pino em nível BAIXO (desligada). Chamar no início do setup. */
void iniciar();

/** Pede uma dose de dose_ms. Só a tarefa de controle chama. */
logica::PulsoBomba::Pedido pede(uint32_t dose_ms, bool permitido);

/** Um ciclo: liga, desliga ou mantém. permitido = OPERANDO e relé fechado. */
void passo(bool permitido);

/** Estado seguro: desliga o MOSFET na hora e cancela o pulso (soma o tempo parcial). */
void desliga_imediato();

Info ler();

}  // namespace bomba
