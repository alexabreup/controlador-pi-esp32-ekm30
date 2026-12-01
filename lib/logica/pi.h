/**
 * pi.h - Malha PI de rotação com feed-forward e anti-windup (PURO).
 *
 * Unidades: erro em rpm, saída em % de duty, Kp em %/rpm, Ki em %/(rpm.s), Ts em s.
 *   u = ff(rpm_alvo) + Kp.e + I        I' = Ki.e
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace logica {

struct PIParametros {
    float kp;  // %/rpm
    float ki;  // %/(rpm.s)
};

struct PIEstado {
    float integral = 0.0f;  // % de duty
};

/** Zera o integrador (rotação inválida, relé aberto, mudança de modo). */
void pi_zera(PIEstado& s);

/**
 * Um passo do PI. u_max deve ser o limite SUPERIOR EFETIVO: o menor entre duty_max,
 * o teto absoluto e (duty_anterior + rampa·Ts). Assim a rampa de subida também conta
 * como saturação para o anti-windup. Devolve o duty em [u_min, u_max].
 *
 * Anti-windup por integração condicional: só integra se a saída não saturar, ou se o erro
 * tender a tirar a saída da saturação.
 */
float pi_passo(PIEstado& s, const PIParametros& p, float erro_rpm, float ff_duty, float u_min,
               float u_max, float ts);

// ---------- Tabela de alimentação antecipada ff(): rpm -> duty ----------

struct PontoFF {
    float rpm;
    float duty;  // %
};

constexpr size_t FF_MAX_PONTOS = 16;

/**
 * Interpolação linear. Abaixo do primeiro ponto interpola de (0 rpm, 0 %);
 * acima do último mantém o duty do último ponto. Tabela vazia ou rpm <= 0: 0 %.
 * A tabela precisa estar ordenada por rpm crescente (use ff_prepara).
 */
float ff_duty(const PontoFF* tabela, size_t n, float rpm_alvo);

/**
 * Ordena por rpm, funde rpm repetidos (vale o último) e valida: rpm > 0, 0 <= duty <= 100,
 * duty não decrescente com o rpm e ao menos 2 pontos. Devolve o número de pontos válidos,
 * ou 0 se a tabela for inválida (a tabela fica ordenada mesmo assim).
 */
size_t ff_prepara(PontoFF* tabela, size_t n);

}  // namespace logica
