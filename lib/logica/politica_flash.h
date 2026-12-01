/**
 * politica_flash.h - Quando é permitido escrever na flash (NVS/LittleFS) e a fila de pendências
 * (PURO, sem hardware).
 *
 * Escrever na flash desabilita o cache nos dois núcleos por alguns milissegundos e atrasa a
 * tarefa de controle. Por isso só se grava com a máquina DESLIGADA e o relé aberto. Pedidos feitos
 * antes disso valem na RAM na hora e ficam pendentes até a gravação ser liberada.
 */
#pragma once

#include <stdint.h>

namespace logica {

/** Regra única: grava só em DESLIGADO, com o relé aberto (não durante os 0,5 s de desligamento). */
bool pode_gravar_flash(bool estado_desligado, bool rele_fechado);

/** Conjunto de pendências de gravação (bits), com retirada condicionada à liberação. */
class Pendencias {
public:
    /** Marca bits como pendentes de gravação. */
    void marca(uint32_t bits) { bits_ |= bits; }

    /**
     * Retira as pendências para gravar. Se a gravação não estiver liberada devolve 0 e mantém
     * tudo pendente. Se estiver, devolve os bits e zera.
     */
    uint32_t retira(bool liberado) {
        if (!liberado) return 0;
        const uint32_t b = bits_;
        bits_ = 0;
        return b;
    }

    bool ha() const { return bits_ != 0; }
    uint32_t bits() const { return bits_; }

private:
    uint32_t bits_ = 0;
};

}  // namespace logica
