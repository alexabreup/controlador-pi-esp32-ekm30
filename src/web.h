/**
 * web - Wi-Fi (AP por padrão), servidor HTTP assíncrono, WebSocket (/ws) e API JSON.
 *
 * REST: GET /api/status, POST /api/cmd, POST /api/wifi
 * WebSocket: telemetria JSON a 4 Hz; a página envia comandos JSON, ex.: {"cmd":"nivel","valor":1}
 * Comandos: liga, desliga, nivel, duty, cal, salva_v1, salva_v2, ppr, duty_max, rpm_max, emerg, rearma, hb
 */
#pragma once

#include <stdint.h>

namespace web {

/** Sobe Wi-Fi, LittleFS, servidor e WebSocket. Só no setup (pode esperar a rede local). */
void iniciar();

/** Chamar periodicamente (tarefa de comunicação): envia a telemetria a 4 Hz. */
void passo(uint32_t agora_ms);

}  // namespace web
