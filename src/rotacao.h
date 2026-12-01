/**
 * rotacao - Canal 2: rotação do motor por CAPTURA DE PERÍODO em hardware (MCPWM capture).
 *
 * GPIO27, borda de descida (sinal invertido), timestamp do relógio APB (80 MHz).
 * A ISR só grava o período em um buffer circular de 8 posições (rejeitando ruído).
 * O filtro (mediana de 3 + média de 4) e a conversão para rpm rodam na tarefa de controle.
 */
#pragma once

#include <stdint.h>

namespace rotacao {

struct Leitura {
    float rpm;             // rpm filtrada (0 se inválida)
    float hz;              // frequência de pulsos do sensor
    float periodo_us;      // período médio filtrado entre pulsos (ajuda a descobrir o PPR)
    float bordas_por_s;    // bordas de descida detectadas por segundo (inclui ruído rejeitado)
    bool valida;           // houve borda nos últimos 500 ms
    uint32_t bordas_total;
    uint32_t rejeitadas;   // períodos rejeitados como ruído
};

/** Configura a captura MCPWM e registra a ISR (callback em IRAM). */
void iniciar();

/**
 * Filtra e publica a leitura. Chamar UMA vez por ciclo pela tarefa de controle.
 * Não bloqueia: só copia o buffer da ISR sob seção crítica curta.
 */
void atualiza(uint32_t agora_us, uint8_t ppr);

/** Última leitura publicada (cópia, segura entre tarefas). */
Leitura ler();

}  // namespace rotacao
