/**
 * remoto - Caixa de correio entre a tarefa_uart (núcleo 0, escreve) e a tarefa de controle
 * (núcleo 1, lê), mais os contadores do enlace com o ESP32-S3.
 *
 * Tudo sob seção crítica curta (portMUX): o controle nunca espera a UART.
 */
#pragma once

#include <stdint.h>

#include "protocolo.h"

namespace remoto {

/** Último CMD válido recebido. */
struct UltimoCmd {
    bool recebido;        // já chegou pelo menos um CMD válido desde o boot
    uint32_t t_rx_ms;     // millis() no recebimento
    uint32_t contador;    // incrementa a cada CMD válido
    protocolo::Cmd cmd;
};

/** Contadores do enlace (para a interface, o TEL e o sim_mestre). */
struct Contadores {
    uint32_t cmd_ok;           // CMD válidos
    uint32_t crc_erro;         // quadros com CRC inválido
    uint32_t tipo_erro;        // tipo ou tamanho inválido
    uint32_t seq_repetida;     // CMD com seq igual à anterior (descartados)
    uint32_t cmd_perdidos;     // lacunas de seq (CMD que não chegaram)
    uint32_t tel_enviados;
    uint32_t resp_ultima_us;   // fim do CMD -> fim do envio do TEL
    uint32_t resp_max_us;
    uint32_t resp_acima_prazo; // respostas acima de 2 ms
    uint32_t bytes_rx;         // bytes brutos lidos da UART2 (qualquer conteúdo): prova que algo chega
    uint32_t bytes_descartados;// desses, os que o parser jogou fora (lixo antes do cabeçalho A5 5A, quadros ruins)
    uint32_t erros_uart;       // eventos de erro do driver: erro de quadro (baud errado), paridade, quebra, overflow
};

/** Publica um CMD válido (tarefa_uart). */
void publica(const protocolo::Cmd& c, uint32_t agora_ms);

/** Último CMD (tarefa de controle). */
UltimoCmd ler();

// Contadores (tarefa_uart escreve; qualquer tarefa lê)
void conta_crc_erro();
void conta_tipo_erro();
void conta_seq_repetida();
void conta_cmd_perdidos(uint32_t n);
/** Soma n bytes lidos e atualiza o total de descartados pelo parser (valor acumulado do parser). */
void conta_bytes(uint32_t n, uint32_t descartados_total);
/** Conta um evento de erro do driver da UART. */
void conta_erro_uart();
void conta_resposta(uint32_t resp_us, uint32_t prazo_us);
Contadores contadores();
void zera_contadores();

}  // namespace remoto
