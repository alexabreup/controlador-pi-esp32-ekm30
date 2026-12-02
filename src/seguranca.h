/**
 * seguranca - Cérebro do ciclo de controle de 20 ms: máquina de estados, PI de rotação,
 * falhas, regime do fabricante, modos LOCAL/REMOTO e padrões dos LEDs.
 *
 * É chamada SOMENTE pela tarefa de controle (núcleo 1). Os comandos (web, console) entram por
 * uma fila lida com timeout zero; o comando do S3 entra pela caixa de correio de remoto.h.
 * Nada aqui bloqueia, aloca memória ou imprime.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pi.h"
#include "protocolo.h"

namespace seguranca {

/** Valores iguais aos do campo "estado" do TEL. */
enum class Estado : uint8_t {
    DESLIGADO = 0,
    PARTINDO = 1,
    OPERANDO = 2,
    CALIBRACAO = 3,
    FALHA = 4,
    EMERGENCIA = 5
};

// Máscara de falhas = campo "falhas" do TEL (ver protocolo.h: FALHA_*).

enum class TipoCmd : uint8_t {
    LIGA,
    DESLIGA,
    NIVEL,       // valor = 0 a 12 (posição do seletor)
    PULSE,       // valor != 0 renova o Pulse (posição 13), 0 solta
    RPM,         // valor = rpm alvo direto (modo LOCAL, OPERANDO)
    DUTY,        // valor = % (só em calibração)
    CAL,         // valor != 0 entra, 0 sai
    SALVA_V1,
    SALVA_V2,
    PPR,
    DUTY_MAX,
    RPM_MAX,
    I_MAX,       // A
    KP,
    KI,
    EMERG,
    REARMA,
    SEM_MOTOR,   // valor != 0: teste sem motor (desativa SÓ a falha "sem rotação"; não persiste)
    MODO,        // valor != 0: REMOTO; 0: LOCAL (só desligado e sem falha)
    DOSE,        // valor = ms de pulso da bomba (teste de bancada em modo LOCAL)
    DEGRAU,      // valor = rpm final do degrau (ensaio de 10 s)
    PONTO,       // registra (duty, rpm) na calibração do ff()
    FF_SALVA,
    FF_LIMPA,
    STATS_ZERA,
    DEVOLVE_S3,  // remove o override local enquanto permanece em REMOTO
};

struct Comando {
    TipoCmd tipo;
    float valor;
    bool da_web;  // true = veio da interface web (exige heartbeat)
};

/** Instantâneo do estado para telemetria (cópia consistente). */
struct Status {
    Estado estado;
    uint8_t falhas;          // máscara FALHA_* (inclui FALHA_REGIME enquanto bloqueado)
    const char* aviso;       // texto estático ou nullptr
    bool rele_fechado;
    bool exige_heartbeat;
    bool sem_motor;          // modo de teste sem motor ativo
    bool modo_remoto;
    bool web_override_remoto; // comandos locais estão ignorando os CMDs do S3
    bool malha_fechada;      // PI ativo neste ciclo
    bool pulse_ativo;        // posição 13 (Pulse) ativa neste momento
    uint8_t nivel;           // 0..12 (posição do seletor) ou NIVEL_RPM_DIRETO
    float rpm_alvo;
    float rpm;
    float hz;
    float periodo_us;
    float bordas_por_s;
    uint32_t bordas_total;   // bordas de descida no GPIO27 desde o boot (diagnóstico do CON1)
    uint32_t rejeitadas;     // períodos rejeitados como ruído (diagnóstico do CON1)
    bool rot_valida;
    float duty_atual;
    float duty_alvo;
    float integral;          // % (termo integral do PI)
    float i_rms_a;
    uint32_t i_rms_ma;
    bool corr_valida;
    bool corr_simulada;      // corrente SINTÉTICA (SIMULAR_SCT, banco de provas)
    bool pi_saturado;        // saída do PI limitada pela rampa, duty_max ou teto neste ciclo (anti-windup ativo)
    float ff_duty;           // % - feed-forward ff(rpm_alvo) aplicado neste ciclo
    uint32_t ligado_ms;      // tempo de motor ligado acumulado no regime
    uint32_t bloqueio_ms;    // bloqueio restante do regime
    uint8_t leds[3];         // padrão de cada LED (verde, amarelo, vermelho): leds::Padrao
    uint8_t pontos_cal;      // pares (duty, rpm) registrados na calibração
    logica::PontoFF pontos[logica::FF_MAX_PONTOS];  // .rpm e .duty de cada par registrado
    uint8_t ensaio;          // 0 parado, 1 gravando, 2 pronto
    uint16_t ensaio_amostras;
    bool gravacao_liberada;  // política de flash: DESLIGADO e relé aberto
};

constexpr uint8_t NIVEL_RPM_DIRETO = 0xFF;  // alvo definido por RPM:x, não por nível

/** Cria a fila e zera o estado (DESLIGADO). Só no setup. */
void iniciar();

/** Enfileira um comando (qualquer tarefa, timeout zero). false se a fila estiver cheia. */
bool enviar(const Comando& c);

/** Registra o heartbeat da interface (qualquer tarefa). */
void heartbeat();

/**
 * Um ciclo de controle. agora_us = esp_timer_get_time() no início do ciclo;
 * falha_prazo = o controle detectou 5 ciclos seguidos com prazo perdido.
 */
void passo(int64_t agora_us, bool falha_prazo);

/** Cópia do estado atual (qualquer tarefa). */
Status status();

/**
 * Política de flash: true só com a máquina DESLIGADA e o relé aberto. NVS e LittleFS NÃO podem
 * ser escritos em nenhuma outra situação (a escrita desabilita o cache e atrasa o controle).
 */
bool gravacao_liberada();

const char* nome_estado(Estado e);

/** Escreve em buf os nomes das falhas da máscara, separados por "+" ("" se nenhuma). */
void texto_falhas(uint8_t mascara, char* buf, size_t tam);

}  // namespace seguranca
