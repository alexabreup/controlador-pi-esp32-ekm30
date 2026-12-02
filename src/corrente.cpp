#include "corrente.h"

#include <Arduino.h>
#include <driver/adc.h>
#include <driver/i2s.h>
#include <esp_timer.h>

#include "config.h"
#include "determinismo.h"
#include "logica.h"
#include "pwm_vr1.h"

namespace corrente {

namespace {

constexpr i2s_port_t PORTA_I2S = I2S_NUM_0;
constexpr adc1_channel_t CANAL_ADC = ADC1_CHANNEL_7;  // GPIO35 (cfg::PIN_SCT013_ADC)
static_assert(cfg::PIN_SCT013_ADC == 35, "CANAL_ADC precisa acompanhar cfg::PIN_SCT013_ADC");
constexpr uint32_t US_POR_S = 1000000UL;

struct Estado {
    portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;
    bool ativo = false;
    bool descartou_atraso = false;           // esvaziou o DMA acumulado antes do 1º RMS
    uint32_t ultimo_fechamento_us = 0;       // instante (esp_timer, 32 bits) do fechamento da última janela de RMS

    int16_t bloco[cfg::ADC_LEITURA_BLOCO] = {};         // buffer de leitura do DMA (estático)
    uint16_t janela[cfg::ADC_AMOSTRAS_MAX] = {};        // amostras decimadas (~2 kHz)
    uint32_t janela_n = 0;                              // amostras já guardadas na janela atual
    uint32_t n_alvo = cfg::ADC_AMOSTRAS_RMS;            // amostras desta janela (só muda entre janelas)
    uint32_t soma_decimacao = 0;
    uint32_t cont_decimacao = 0;

    // Medição da taxa real: amostras recebidas entre dois timestamps de esp_timer_get_time()
    uint32_t amostras_brutas = 0;
    uint32_t ultima_taxa_us = 0;
    logica::MediaMovel<cfg::ADC_TAXA_MEDIA_JANELAS> taxa_media;  // suaviza a taxa efetiva (Hz)

    Medida medida = {};
};

Estado& estado() {
    static Estado e;
    return e;
}

/** Fecha a janela de n_alvo amostras decimadas (100 ms) e publica a corrente. */
void fecha_janela(Estado& e) {
    const uint32_t n = e.n_alvo;
    const float rms = logica::rms_sem_media(e.janela, n);
    const float a = logica::corrente_rms_a(rms, cfg::ADC_V_FUNDO, cfg::ADC_CONTAGENS_FUNDO,
                                           cfg::SCT_GANHO_A_POR_V);
    const float media = logica::media_amostras(e.janela, n);
    const float dc = logica::nivel_dc_v(media, cfg::ADC_V_FUNDO, cfg::ADC_CONTAGENS_FUNDO);
    const bool sct_ruim = logica::sct_invalido(media, cfg::ADC_V_FUNDO, cfg::ADC_CONTAGENS_FUNDO,
                                               cfg::SCT_DC_NOMINAL_V, cfg::SCT_DC_TOLERANCIA_V);
    portENTER_CRITICAL(&e.trava);
    e.ultimo_fechamento_us = static_cast<uint32_t>(esp_timer_get_time());
    e.medida.dc_v = dc;
    e.medida.sct_invalido = sct_ruim;
    e.medida.i_rms_a = a;
    e.medida.i_rms_ma = static_cast<uint32_t>(a * cfg::CORRENTE_MA_POR_A + 0.5f);
    e.medida.valida = true;
    e.medida.janelas++;
    e.medida.janela_n = n;
    portEXIT_CRITICAL(&e.trava);
}

/** Consome uma amostra bruta de 16 bits (12 bits de dado nos bits menos significativos). */
void consome(Estado& e, uint16_t bruta) {
    e.soma_decimacao += bruta & cfg::ADC_MASCARA_DADO;
    if (++e.cont_decimacao < cfg::ADC_DECIMACAO) return;
    e.janela[e.janela_n++] = static_cast<uint16_t>(e.soma_decimacao / cfg::ADC_DECIMACAO);
    e.soma_decimacao = 0;
    e.cont_decimacao = 0;
    if (e.janela_n >= e.n_alvo) {
        fecha_janela(e);
        e.janela_n = 0;
        // N da PRÓXIMA janela: 0,1 s na taxa real medida (6 ciclos de 60 Hz), entre 150 e 250
        if (e.taxa_media.media() > 0.0f) {
            e.n_alvo = logica::amostras_por_janela(e.taxa_media.media(), cfg::ADC_JANELA_S,
                                                   cfg::ADC_AMOSTRAS_MIN, cfg::ADC_AMOSTRAS_MAX);
        }
    }
}

}  // namespace

bool iniciar() {
    Estado& e = estado();

    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(CANAL_ADC, ADC_ATTEN_DB_12);  // atenuação máxima (faixa até ~3,1 V)

    i2s_config_t c = {};
    c.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
    c.sample_rate = cfg::ADC_TAXA_BRUTA_HZ;
    c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
    c.communication_format = I2S_COMM_FORMAT_STAND_MSB;
    c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    c.dma_buf_count = cfg::ADC_DMA_BUFFERS;
    c.dma_buf_len = cfg::ADC_DMA_AMOSTRAS;
    c.use_apll = false;

    if (i2s_driver_install(PORTA_I2S, &c, 0, nullptr) != ESP_OK) return false;
    if (i2s_set_adc_mode(ADC_UNIT_1, CANAL_ADC) != ESP_OK) return false;
    if (i2s_adc_enable(PORTA_I2S) != ESP_OK) return false;

    e.ativo = true;
    return true;
}

void processa(uint32_t agora_us) {
    Estado& e = estado();
    if (!e.ativo) return;

    // Primeira chamada: joga fora o que o DMA acumulou desde o setup (dados velhos)
    const bool primeira = !e.descartou_atraso;
    const uint32_t blocos_max = primeira ? 2 * cfg::ADC_BLOCOS_MAX : cfg::ADC_BLOCOS_MAX;
    for (uint32_t b = 0; b < blocos_max; b++) {
        size_t bytes = 0;
        // timeout 0: nunca bloqueia; devolve só o que já está no DMA
        if (i2s_read(PORTA_I2S, e.bloco, sizeof(e.bloco), &bytes, 0) != ESP_OK || bytes == 0) break;
        if (primeira) continue;  // descarte
        const size_t n = bytes / sizeof(int16_t);
        e.amostras_brutas += static_cast<uint32_t>(n);
        for (size_t i = 0; i < n; i++) consome(e, static_cast<uint16_t>(e.bloco[i]));
    }

    if (primeira) {
        // A medição da taxa real começa agora, sem contar o que estava acumulado
        e.descartou_atraso = true;
        e.amostras_brutas = 0;
        e.ultima_taxa_us = agora_us;
        return;
    }

    // Taxa real do ADC: amostras recebidas entre dois timestamps de esp_timer_get_time(), em janelas de 1 s
    const uint32_t dt_us = agora_us - e.ultima_taxa_us;
    if (dt_us >= cfg::ADC_JANELA_TAXA_US) {
        const float bruta = static_cast<float>(e.amostras_brutas) * static_cast<float>(US_POR_S) /
                            static_cast<float>(dt_us);
        const float efetiva = bruta / static_cast<float>(cfg::ADC_DECIMACAO);
        const float suave = e.taxa_media.adiciona(efetiva);
        portENTER_CRITICAL(&e.trava);
        e.medida.adc_taxa_bruta_hz = bruta;
        e.medida.adc_taxa_hz = suave;
        portEXIT_CRITICAL(&e.trava);
        e.amostras_brutas = 0;
        e.ultima_taxa_us = agora_us;
    }
}

Medida ler() {
    Estado& e = estado();
    if (cfg::SIMULAR_SCT) {
        // BANCO_DE_PROVAS: GPIO35 sem sensor. Nível DC fixo em 1,65 V e corrente proporcional ao duty.
        // Tudo SIMULADO: a interface e o TEL só ocultam o SCT_INVALIDO neste modo.
        Medida m = {};
        m.i_rms_a = pwm_vr1::duty_atual() * cfg::SCT_SIM_A_POR_DUTY;
        m.i_rms_ma = static_cast<uint32_t>(m.i_rms_a * cfg::CORRENTE_MA_POR_A + 0.5f);
        m.valida = true;
        m.simulada = true;
        m.dc_v = cfg::SCT_DC_NOMINAL_V;
        m.sct_invalido = false;
        m.adc_taxa_hz = static_cast<float>(cfg::ADC_TAXA_HZ);
        m.adc_taxa_bruta_hz = static_cast<float>(cfg::ADC_TAXA_BRUTA_HZ);
        m.janela_n = cfg::ADC_AMOSTRAS_RMS;
        m.janelas = 1;
        return m;
    }
    const uint32_t agora_us = static_cast<uint32_t>(esp_timer_get_time());
    portENTER_CRITICAL(&e.trava);
    Medida m = e.medida;
    const uint32_t ultimo_us = e.ultimo_fechamento_us;
    portEXIT_CRITICAL(&e.trava);
    // Corrente vencida: se nenhuma janela nova fechou em CORRENTE_VALIDADE_MS, a medida não vale
    m.valida = logica::corrente_valida(m.janelas > 0, agora_us, ultimo_us, cfg::CORRENTE_VALIDADE_MS);
    return m;
}

}  // namespace corrente
