# Tarefas: nó do motor EKM30 em tempo real

Regra: ao fim de cada tarefa, rodar `pio run -e esp32dev` e `pio test -e native` e só então marcar `[x]`.

- [x] T0. Baseline: compilar, registrar versão do core (2.0.17 / IDF 4.4) e testes (25 passando). Criar spec e steering.
- [x] T1. `lib/logica/protocolo`: CRC-16/CCITT-FALSE, pack/unpack CMD e TEL, parser por byte. Testes Unity. (R6.3, R6.4)
- [x] T2. `lib/logica/captura.h`: buffer de períodos, rejeição de 30 %, mediana-3 e média-4, rpm. Testes. (R2)
- [x] T3. `lib/logica`: PI com anti-windup e rampa como saturação, ff() (interpolação, ordenação e validação). Testes. (R3)
- [x] T4. `lib/logica`: regras novas (sobrecorrente, prazos em sequência, prazo de comunicação), RMS sem média e estatísticas de jitter com histograma. Testes. (R4.2, R5, R7.4)
- [x] T5. `config.h` e `persist`: novos parâmetros (Kp, Ki, rpm das velocidades, I máx, modo, tabela ff) e flags de build (`ASYNC_TCP` no núcleo 0). Compila.
- [x] T6. `rotacao`: trocar PCNT por captura MCPWM. (R2)
- [x] T7. `corrente`: I2S-ADC com DMA e RMS. (R4)
- [x] T8. `controle` + `seguranca`: esp_timer, tarefa no núcleo 1, estatísticas, PI, estados novos, falhas, modos, LEDs. (R1, R3, R5, R7)
- [x] T9. `ensaio` (degrau) e calibração do ff() (PONTO, FF:SALVA, FF:LIMPA). (R8.4)
- [x] T10. `enlace_uart`: tarefa_uart, caixa de correio, TEL em até 2 ms, watchdog. (R6)
- [x] T11. Adendo: TEL de 28 bytes (`bomba_ms_acum`) e bit 6 de falhas; atualizar `protocolo`, golden frames (calculados em Python, independentes do firmware) e testes. (R6.3, R10.7, R11)
- [x] T12. Adendo: lógica pura da bomba (pulso único, clamp, rejeição, negação, abortos, tempo real acumulado) e da plausibilidade do SCT, com testes. (R10, R11)
- [x] T13. Adendo: `config.h` (GPIO33, DOSE_MS_MAX, limites do SCT), módulo `bomba`, integração em `seguranca`, `corrente`, `enlace_uart`, `web` e `console` (DOSE:ms em modo LOCAL). (R10, R11)
- [x] T14. `web` e `console`: novos campos, comandos, histograma e CSV do degrau. (R8)
- [x] T15. Interface web: painel, determinismo, gráfico alvo × medida, calibração, degrau. (R8)
- [x] T16. `tools/sim_mestre.py` (TEL de 28 bytes). (R6.9)
- [x] T17. README, build limpa completa, testes finais, resumo.
- [x] T18. Timer de hardware do grupo 0 no núcleo 1 (ISR em IRAM, `vTaskNotifyGiveFromISR`), `DISPARO_ESP_TIMER` como opção; periféricos (MCPWM, I2S, UART) alocados no núcleo 0; documentar núcleo de cada ISR e tarefa. (R12)
- [x] T19. Política de escrita na flash: grava só em DESLIGADO com relé aberto; pendências em RAM; aviso na interface; teste nativo. (R13)
- [x] T20. Janela de RMS com N ajustado à taxa real medida do ADC (150 a 250); `adc_taxa_hz` em STATS e painel; teste com senoide de 60 Hz a 1,9 e 2,1 kHz. (R14)
- [x] T21. Códigos de LED do CMD pela Tabela 11 da monografia: função pura em `lib/logica`, padrões 0,2 Hz, 0,5 Hz e alternância em fase oposta no módulo `leds`, teste dos 16 códigos. (R15)
- [x] T22. `platformio.ini`: versões fixas das bibliotecas, herança de flags no `esp32dev_esptimer`, conferência no log `-v` dos dois ambientes. (R16)
- [x] T23. Corrente vencida: validade de 300 ms, `i_rms_ma = 0xFFFF` no TEL, teste da regra. (R17)
- [x] T24. Documentação: comentários `PCNT` e `24 bytes`, README (estado, falhas, 0xFFFF, códigos de LED) e design (saída de FALHA só pela borda de subida de rearmar).
- [x] T25. Diagnóstico da UART: contadores de bytes brutos, bytes descartados e erros do driver (STATS, JSON e painel); README com a tabela de diagnóstico, o roteiro com o banco de provas S3 e as primeiras medições reais.
- [x] T26. Banco de provas S3 adaptado à topologia da Folha D (S3 no lugar da placa Electrolux): posição do botão pelo cursor W, energização pelo relé (GPIO7), boot e regra do zero, OP do CON1 push-pull (ALTO = pulso), UART opcional; README do banco com ligações e roteiro.
- [x] T27. Correção: `leds::passo()` voltou a ser chamado em `seguranca::passo()` a cada ciclo. Desde a T8 os padrões eram calculados mas nunca escritos nos GPIO 19/21/22 (só o autoteste acendia). Achado no teste em bancada.
- [x] T28. Correções seguras A1 a A4 (R22.1 a R22.4): ambiente padrão usa SCT real, ambiente `esp32dev_banco` mantém a corrente simulada com aviso explícito; pull-up interno no GPIO27; aviso de UART somente em REMOTO; override local visível e comando `DEVOLVE_S3`. Builds dos dois disparos e 160 testes nativos passaram.
- [ ] T29. `lib/logica`: tabela do seletor, curva do canal 1, Pulse, SEM_ENERGIA e detecção de patamares.
- [ ] T30. `config.h` e `persist`: constantes provisórias, NVS e pendências da R13.
- [ ] T31. `seguranca`: modos POT/PI, níveis 0 a 12, Pulse, interruptor opcional, falha bit 7 e diagnóstico.
- [ ] T32. `ensaio`: varredura do seletor e curva do canal 1.
- [ ] T33. `web` e `console`: JSON, rotas e comandos novos.
- [ ] T34. Interface: seletor visual, Pulse, acessório, modo, lâmpadas, calibração e demo.
- [ ] T35. Protocolo: byte 13 do CMD, TEL, golden frames, simulador e supervisor.
- [ ] T36. Banco fiel e alinhamento da documentação de topologia.
- [ ] T37. Documentação de design, proposta de hardware e roteiro de medição real.
- [ ] T38. Verificação final dos builds, testes, LittleFS e inventário de provisórios.

## Correção da falha de boot e fidelização ao motor (fix-boot-motor)

Origem: `.agents/tasks/fix-boot-motor/plano.md` (FEAT-001 a FEAT-004, executadas em sequência).
Regra: mesma da seção acima (compilar `pio run -e esp32dev` e testar `pio test -e native` ao fim de cada tarefa antes de marcar `[x]`).

- [ ] T39. Repositório: `git init` e commit da baseline (160 testes nativos e builds verdes registrados antes).
- [ ] T40. Correção da inversão do comando do relé K1 no S3-SIMULADOR-MOTOR: GPIO7 com pull-up, nível BAIXO = placa energizada (o módulo de relés do DevKit é ativo BAIXO). Causa raiz da falha de boot: LIGA → GPIO26 LOW → S3 entende desenergizada → sem OP → FALHA_SEM_ROTACAO (LED amarelo, desliga, exige REARMA). Atualizar README do banco.
- [ ] T41. Mapeamento de 13 posições (12 velocidades + Pulse): lógica pura `lib/logica/velocidades` (rpm 0–6600, tensão 20–40 V), `NIVEL 0..12`, PULSE momentâneo (13ª posição, 6600 rpm enquanto ativo), alvo limitado a 6600 rpm, `DUTY_MAX_PADRAO`/teto 100 %, ff padrão de 13 pontos; testes Unity.
- [ ] T42. Proteção térmica 10/20 min apenas com duty acima de `REGIME_DUTY_MINIMO_PCT` (config.h, ajustável); limites de corrente coerentes (SCT_SIM_A_POR_DUTY 0,057 A/% ≈ 40 V/7 Ω; I_MAX 6,5 A).
- [ ] T43. Banco fiel (R23.2/R23.4/R23.5): planta por 13 faixas com regulação interna e teto 6600 rpm, `CARGA:x` (perturbação de rpm e corrente simulada coerente com RPM/carga), `SINAL:QUADRADO|HALL2`.
- [ ] T44. Aviso "uart sem retorno" só no modo REMOTO; no LOCAL, aviso de ruído se bytes_rx crescer (R22.3 concluída com o ramo LOCAL). Roteiro de uploadfs no README.
- [ ] T45. Calibração/conferência de PPR documentada (STATUS/Hz/bordas/s, PPR nos DOIS lados; NUNCA elevar RPM_MAX) e verificação final de todos os builds (native, 3 envs do nó, buildfs, dois S3).
