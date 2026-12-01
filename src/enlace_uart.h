/**
 * enlace_uart - Protocolo mestre-escravo com o ESP32-S3 pela UART2 (921600 bps, 8N1).
 *
 * O S3 (mestre) envia CMD a cada 50 ms; este nó (escravo) responde TEL na hora, em até 2 ms.
 * Recepção por eventos do driver na tarefa_uart (núcleo 0). Quadros binários de tamanho fixo
 * e CRC-16, ver lib/logica/protocolo.h. O CMD válido vai para a caixa de correio (remoto.h);
 * a tarefa de controle (núcleo 1) nunca espera a UART.
 */
#pragma once

namespace enlace {

/** Instala o driver da UART2 e cria a tarefa_uart no núcleo 0. false se falhar. Só no setup. */
bool iniciar();

}  // namespace enlace
