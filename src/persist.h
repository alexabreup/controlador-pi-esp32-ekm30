/**
 * persist - Parâmetros de calibração e credenciais Wi-Fi na NVS (Preferences).
 *
 * Regra de tempo real: obter() e os setters NÃO bloqueiam e NÃO escrevem em flash. Eles só
 * tocam a cópia em RAM sob seção crítica curta e marcam o parâmetro como pendente.
 * A escrita na NVS é feita por gravar_pendentes(), chamada pela tarefa de telemetria (núcleo 0).
 * Assim a tarefa de controle pode usar este módulo sem risco para o determinismo.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pi.h"

namespace persist {

struct Parametros {
    float duty_v1;       // % - duty da velocidade 1 (referência de ff quando não há tabela salva)
    float duty_v2;       // % - duty da velocidade 2
    float rpm_v1;        // rpm - alvo da velocidade 1
    float rpm_v2;        // rpm - alvo da velocidade 2
    float duty_max;      // % - limite máximo de duty
    float rpm_max;       // rpm - limite de sobre-rotação
    float i_max_a;       // A - limite de sobrecorrente
    float kp;            // %/rpm
    float ki;            // %/(rpm.s)
    uint8_t ppr;         // pulsos por volta
    bool v1_calibrada;   // false = valor provisório (padrão de fábrica)
    bool v2_calibrada;
    bool modo_remoto;    // false = LOCAL, true = REMOTO (S3)
    uint8_t ff_n;        // pontos da tabela ff() salva (0 = não há)
    logica::PontoFF ff[logica::FF_MAX_PONTOS];
};

/** Carrega a NVS (usa os padrões do config.h se vazia). Só no setup. */
void iniciar();

/** Cópia consistente dos parâmetros atuais. Não bloqueia. */
Parametros obter();

// Setters: validam a faixa, atualizam a RAM e devolvem false se o valor for inválido.
bool definir_ppr(float ppr);
bool definir_duty_max(float duty_max);
bool definir_rpm_max(float rpm_max);
bool definir_i_max(float i_max_a);
bool definir_kp(float kp);
bool definir_ki(float ki);
void definir_modo_remoto(bool remoto);
bool salvar_v1(float duty, float rpm);
bool salvar_v2(float duty, float rpm);
/** Salva a tabela ff() (já preparada por logica::ff_prepara). */
bool salvar_ff(const logica::PontoFF* tabela, size_t n);
void limpa_ff();

/**
 * Grava na NVS o que estiver pendente, SE liberado (política de flash: só com a máquina
 * DESLIGADA e o relé aberto, ver seguranca::gravacao_liberada). Se não estiver liberado, nada é
 * escrito e tudo continua pendente. Chamar da tarefa de telemetria; pode bloquear.
 */
void gravar_pendentes(bool liberado);

/** true se houver parâmetros alterados ainda não gravados na flash ("gravação pendente"). */
bool ha_pendentes();

// Credenciais da rede local (opcional). Chamar apenas do núcleo 0.
bool ler_wifi(char* ssid, size_t tam_ssid, char* senha, size_t tam_senha);
/** Grava (ou apaga, com ssid vazio) a rede local. Devolve false, sem escrever, se não liberado. */
bool salvar_wifi(const char* ssid, const char* senha, bool liberado);

}  // namespace persist
