#include "pi.h"

namespace logica {

namespace {
constexpr size_t FF_MIN_PONTOS = 2;
constexpr float DUTY_PCT_MAX = 100.0f;
}  // namespace

void pi_zera(PIEstado& s) {
    s.integral = 0.0f;
}

float pi_passo(PIEstado& s, const PIParametros& p, float erro_rpm, float ff_duty, float u_min,
               float u_max, float ts) {
    if (u_max < u_min) u_max = u_min;

    const float prop = p.kp * erro_rpm;
    const float u_atual = ff_duty + prop + s.integral;

    // Candidato de integral e saída resultante
    const float integral_nova = s.integral + p.ki * erro_rpm * ts;
    const float u_nova = ff_duty + prop + integral_nova;

    if (u_nova > u_max) {
        // Integrar empurraria a saída além do teto.
        if (erro_rpm < 0.0f) {
            s.integral = integral_nova;  // o erro tende a tirar da saturação: integra
        } else if (u_atual <= u_max) {
            // Integra só até o ponto em que a saída apenas satura (sem acumular além disso)
            s.integral = u_max - ff_duty - prop;
        }  // senão já está saturado e o erro empurra para fora: congela
    } else if (u_nova < u_min) {
        if (erro_rpm > 0.0f) {
            s.integral = integral_nova;
        } else if (u_atual >= u_min) {
            s.integral = u_min - ff_duty - prop;
        }
    } else {
        s.integral = integral_nova;
    }

    float u = ff_duty + prop + s.integral;
    if (u > u_max) u = u_max;
    if (u < u_min) u = u_min;
    return u;
}

float ff_duty(const PontoFF* t, size_t n, float rpm_alvo) {
    if (n == 0 || rpm_alvo <= 0.0f) return 0.0f;
    if (rpm_alvo <= t[0].rpm) return t[0].rpm > 0.0f ? t[0].duty * rpm_alvo / t[0].rpm : 0.0f;
    if (rpm_alvo >= t[n - 1].rpm) return t[n - 1].duty;
    for (size_t i = 1; i < n; i++) {
        if (rpm_alvo <= t[i].rpm) {
            const float dr = t[i].rpm - t[i - 1].rpm;
            if (dr <= 0.0f) return t[i].duty;
            const float f = (rpm_alvo - t[i - 1].rpm) / dr;
            return t[i - 1].duty + f * (t[i].duty - t[i - 1].duty);
        }
    }
    return t[n - 1].duty;
}

size_t ff_prepara(PontoFF* t, size_t n) {
    if (n > FF_MAX_PONTOS) n = FF_MAX_PONTOS;

    // Ordenação por inserção (n <= 16)
    for (size_t i = 1; i < n; i++) {
        const PontoFF chave = t[i];
        size_t j = i;
        while (j > 0 && t[j - 1].rpm > chave.rpm) {
            t[j] = t[j - 1];
            j--;
        }
        t[j] = chave;
    }

    // Funde rpm repetidos (o último inserido vale) preservando a ordem
    size_t m = 0;
    for (size_t i = 0; i < n; i++) {
        if (m > 0 && t[m - 1].rpm == t[i].rpm) t[m - 1] = t[i];
        else t[m++] = t[i];
    }

    if (m < FF_MIN_PONTOS) return 0;
    for (size_t i = 0; i < m; i++) {
        if (t[i].rpm <= 0.0f || t[i].duty < 0.0f || t[i].duty > DUTY_PCT_MAX) return 0;
        if (i > 0 && t[i].duty < t[i - 1].duty) return 0;
    }
    return m;
}

}  // namespace logica
