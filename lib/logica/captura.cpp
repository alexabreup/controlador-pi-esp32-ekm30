#include "captura.h"

namespace logica {

namespace {
constexpr size_t MEDIANAS_NA_MEDIA = 4;
constexpr size_t JANELA_MEDIANA = 3;
constexpr float SEG_POR_MIN = 60.0f;
constexpr uint64_t PCT_BASE = 100;
}  // namespace

bool CapturaPeriodo::borda(uint32_t ts, uint32_t min_pct, uint32_t lacuna_max_ticks) {
    bordas_++;
    if (!tem_ref_) {
        ref_ = ts;
        tem_ref_ = true;
        return false;
    }
    const uint32_t p = ts - ref_;  // correto também no estouro do contador
    if (p > lacuna_max_ticks) {    // o sinal parou e voltou: descarta o histórico
        ref_ = ts;
        ultimo_ = 0;
        n_ = 0;
        escrita_ = 0;
        return false;
    }
    if (ultimo_ != 0 && static_cast<uint64_t>(p) * PCT_BASE < static_cast<uint64_t>(ultimo_) * min_pct) {
        rejeitadas_++;  // ruído: mantém a referência anterior
        return false;
    }
    buf_[escrita_] = p;
    escrita_ = static_cast<uint8_t>((escrita_ + 1U) % CAPTURA_TAM);
    if (n_ < CAPTURA_TAM) n_++;
    ref_ = ts;
    ultimo_ = p;
    return true;
}

size_t CapturaPeriodo::copia(uint32_t* destino) const {
    // O mais antigo está em escrita_ quando o buffer está cheio, ou em 0 quando não está
    const size_t inicio = (n_ == CAPTURA_TAM) ? escrita_ : 0;
    for (size_t i = 0; i < n_; i++) destino[i] = buf_[(inicio + i) % CAPTURA_TAM];
    return n_;
}

float mediana3(float a, float b, float c) {
    if (a > b) { const float t = a; a = b; b = t; }
    if (b > c) { const float t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
}

float periodo_filtrado(const uint32_t* amostras, size_t n) {
    if (n == 0) return 0.0f;
    if (n < JANELA_MEDIANA) {
        float soma = 0.0f;
        for (size_t i = 0; i < n; i++) soma += static_cast<float>(amostras[i]);
        return soma / static_cast<float>(n);
    }
    // Medianas das janelas de 3 que terminam em i = 2..n-1; usa as 4 últimas
    const size_t total = n - (JANELA_MEDIANA - 1);
    const size_t usar = total < MEDIANAS_NA_MEDIA ? total : MEDIANAS_NA_MEDIA;
    float soma = 0.0f;
    for (size_t k = 0; k < usar; k++) {
        const size_t fim = n - 1 - k;
        soma += mediana3(static_cast<float>(amostras[fim - 2]), static_cast<float>(amostras[fim - 1]),
                         static_cast<float>(amostras[fim]));
    }
    return soma / static_cast<float>(usar);
}

float rpm_de_periodo(float periodo_ticks, float clk_hz, float ppr) {
    if (periodo_ticks <= 0.0f || ppr <= 0.0f || clk_hz <= 0.0f) return 0.0f;
    const float periodo_s = periodo_ticks / clk_hz;
    return SEG_POR_MIN / (periodo_s * ppr);
}

bool rotacao_valida(uint32_t agora_us, uint32_t ultima_borda_us, uint32_t timeout_us, size_t n_periodos) {
    return n_periodos > 0 && static_cast<uint32_t>(agora_us - ultima_borda_us) < timeout_us;
}

}  // namespace logica
