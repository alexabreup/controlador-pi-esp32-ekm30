/**
 * rele - Relé K1 (liga a alimentação da batedeira) e sequência segura de partida.
 *
 * LIGAR:    duty = 0 por >= 1 s -> fecha o relé -> espera 1,5 s -> libera o comando de velocidade.
 * DESLIGAR: duty = 0 -> espera 0,5 s -> abre o relé.
 * Chamado apenas pela tarefa de controle.
 */
#pragma once

#include <stdint.h>

namespace rele {

enum class Fase : uint8_t {
    ABERTO,         // relé aberto, em repouso
    AGUARDA_ZERO,   // contando 1 s com duty = 0, ainda aberto
    ESTABILIZANDO,  // fechado, aguardando 1,5 s
    PRONTO,         // fechado e comando de velocidade liberado
    DESLIGANDO      // duty = 0, aguardando 0,5 s para abrir
};

/** Configura o pino com o relé ABERTO. Chamar o mais cedo possível. */
void iniciar();

/** Inicia a sequência de partida (só a partir de ABERTO). */
void iniciar_partida();

/** Inicia o desligamento ordenado. */
void iniciar_desligamento();

/** Abre o relé na hora (emergência, falha, homem-morto). */
void abrir_imediato();

/** Avança a sequência. duty_zero = o duty aplicado está em 0. */
void passo(uint32_t dt_ms, bool duty_zero);

bool fechado();    // contatos fechados (a batedeira está energizada)
bool liberado();   // fechado e comando de velocidade liberado
bool ocupado();    // sequência de partida ou desligamento em andamento
Fase fase();

}  // namespace rele
