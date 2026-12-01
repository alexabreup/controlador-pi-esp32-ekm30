/**
 * ensaio - Gravação da resposta ao degrau de rpm, a 50 Hz, por 10 s (500 amostras).
 *
 * O buffer é estático (sem alocação). A tarefa de controle escreve; depois que a fase vira
 * PRONTO o buffer não muda mais e a web pode lê-lo (núcleo 0) sem trava.
 * Linha do CSV: t_ms (relativo ao degrau, negativo antes dele), rpm_alvo, rpm, duty, i_rms_ma.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ensaio {

enum class Fase : uint8_t { PARADO = 0, GRAVANDO = 1, PRONTO = 2 };

struct Amostra {
    uint16_t rpm_alvo;    // rpm
    uint16_t rpm;         // rpm
    uint16_t duty_x100;   // 0,01 %
    uint16_t i_rms_ma;    // mA
};

/** Zera o buffer e começa a gravar. Só a tarefa de controle chama. */
void inicia();

/** true no ciclo exato do degrau (amostra de índice ENSAIO_PRE_AMOSTRAS). */
bool momento_do_degrau();

/** Grava a amostra do ciclo; ao completar as amostras a fase vira PRONTO. */
void amostra(float rpm_alvo, float rpm, float duty, uint32_t i_rms_ma);

/** Interrompe a gravação mantendo o que já foi gravado (fase PRONTO com n parcial). */
void interrompe();

Fase fase();
size_t quantas();

/** Amostra i (0 <= i < quantas()), válida enquanto a fase for PRONTO. */
Amostra obter(size_t i);

}  // namespace ensaio
