/**
 * pulso_bomba.h - Máquina de estados do pulso da bomba peristáltica (PURA, sem hardware).
 *
 * Regras:
 *  - A dose vale UMA vez (quem chama só passa doses de CMD com seq nova e dose_ms > 0).
 *  - Dose acima de dose_max é limitada (clamp) e contada.
 *  - Dose pedida com pulso pendente ou em andamento é ignorada e contada como "rejeitada".
 *  - Dose pedida com a bomba não permitida é negada e contada em separado.
 *  - O pulso é decidido a cada ciclo de controle (resolução = período do ciclo, 20 ms).
 *  - O tempo REAL ligado é medido entre dois timestamps tirados junto do acionamento do
 *    MOSFET (ligou/desligou) e somado em microssegundos; bomba_ms_acum nunca zera.
 */
#pragma once

#include <stdint.h>

namespace logica {

class PulsoBomba {
public:
    enum class Pedido : uint8_t {
        INICIADO,       // aceito; liga no próximo decide()
        IGNORADO_ZERO,  // dose_ms == 0: nada a fazer (não conta)
        REJEITADO,      // pulso pendente ou em andamento
        NEGADO          // bomba não permitida
    };

    enum class Acao : uint8_t { NADA, LIGAR, DESLIGAR };

    /** Pede uma dose de dose_ms. dose_max limita a dose (clamp). */
    Pedido pede(uint32_t dose_ms, uint32_t dose_max_ms, bool permitido);

    /**
     * Decide o que fazer neste ciclo. Chamar uma vez por ciclo.
     *  LIGAR: o chamador liga o MOSFET e chama ligou(t_us).
     *  DESLIGAR: o chamador desliga o MOSFET e chama desligou(t_us).
     */
    Acao decide(bool permitido, int64_t agora_us);

    /** Registra o instante (tirado logo APÓS ligar o MOSFET). */
    void ligou(int64_t t_us);

    /** Registra o instante (tirado logo ANTES de desligar o MOSFET) e soma o tempo real. */
    void desligou(int64_t t_us);

    /** Desligamento forçado (estado seguro): marca como abortado e soma o tempo parcial. */
    void aborta(int64_t t_us);

    /** Cancela um pulso ainda pendente (não chegou a ligar). */
    void cancela_pendente();

    bool ligada() const { return ligada_; }
    bool ocupada() const { return pendente_ || ligada_; }

    /** Tempo real acumulado com o MOSFET ligado, em ms (nunca zera). */
    uint32_t acumulado_ms() const { return static_cast<uint32_t>(acum_us_ / 1000U); }

    uint32_t iniciadas() const { return iniciadas_; }
    uint32_t concluidas() const { return concluidas_; }
    uint32_t abortadas() const { return abortadas_; }
    uint32_t rejeitadas() const { return rejeitadas_; }
    uint32_t negadas() const { return negadas_; }
    uint32_t limitadas() const { return limitadas_; }

private:
    bool pendente_ = false;
    bool ligada_ = false;
    bool abortando_ = false;
    uint32_t dose_us_ = 0;
    int64_t t_on_us_ = 0;
    uint64_t acum_us_ = 0;
    uint32_t iniciadas_ = 0;
    uint32_t concluidas_ = 0;
    uint32_t abortadas_ = 0;
    uint32_t rejeitadas_ = 0;
    uint32_t negadas_ = 0;
    uint32_t limitadas_ = 0;
};

}  // namespace logica
