# Requisitos: nó do motor EKM30 em tempo real determinístico

Formato EARS. "O sistema" é o firmware do ESP32-WROOM-32 do nó do motor.

## Contexto

Cascata de malhas: (1) triac, na placa original, 8,33 ms; (2) PI de rotação, neste nó, 20 ms; (3) supervisor paraconsistente no ESP32-S3, 200 ms; (4) PI de temperatura no S3, cerca de 30 s.

## R1. Arquitetura de tempo real

- R1.1 O sistema SHALL executar a tarefa `tarefa_controle` no núcleo 1, com prioridade `configMAX_PRIORITIES - 2`, acordada a cada 20 ms por notificação de tarefa. O disparo padrão é um timer de hardware (ver R12); o `esp_timer` fica como opção de compilação.
- R1.2 WHEN a tarefa de controle estiver em execução, o sistema SHALL NOT chamar `delay()`, alocar memória dinamicamente, imprimir na serial, acessar a rede ou bloquear em fila.
- R1.3 O sistema SHALL executar Wi-Fi, servidor web, `tarefa_uart`, `tarefa_telemetria` e console serial no núcleo 0.
- R1.4 O sistema SHALL trocar dados entre núcleos apenas por seção crítica curta ou fila com timeout zero.

## R2. Rotação por captura de período

- R2.1 O sistema SHALL medir o período do sensor no GPIO27 com a captura do MCPWM, na borda de descida, com timestamp do relógio APB (80 MHz).
- R2.2 WHEN uma borda for capturada, a ISR SHALL calcular o período, rejeitar períodos menores que 30 % do anterior e guardar o período aceito em buffer circular de 8 posições.
- R2.3 O sistema SHALL calcular rpm = 60 / (período_médio_s × PPR), com mediana das 3 últimas e média das 4 seguintes.
- R2.4 IF não houver borda há 500 ms, THEN o sistema SHALL informar rpm = 0 e "rotação válida" = falso.
- R2.5 O sistema SHALL publicar o período em µs e o número de bordas por segundo.

## R3. Malha PI de rotação

- R3.1 A cada ciclo de 20 ms o sistema SHALL calcular duty = ff(rpm_alvo) + Kp·e + Ki·∫e·Ts, com Ts = 0,02 s.
- R3.2 O sistema SHALL interpolar linearmente a tabela ff() rpm → duty, salva na NVS.
- R3.3 O sistema SHALL aplicar anti-windup por integração condicional.
- R3.4 O sistema SHALL saturar o duty em [0, duty_max] (padrão 60 %, teto absoluto 95 %) e limitar a subida a +10 %/s.
- R3.5 WHILE a rotação for inválida ou o relé estiver aberto, o sistema SHALL zerar o integrador e manter duty = 0.
- R3.6 WHILE em modo CALIBRACAO, o sistema SHALL desligar o PI e aplicar o duty manual em passos de 0,5 %.
- R3.7 O sistema SHALL guardar Kp e Ki na NVS e permitir alterá-los pela interface e pelo console.

## R4. Corrente

- R4.1 O sistema SHALL amostrar o ADC1 (GPIO34) com DMA, em modo contínuo, a 2 kHz.
- R4.2 O sistema SHALL calcular o RMS sobre N amostras, removendo a média, com N ajustado à taxa real do ADC para cobrir 100 ms (ver R14). Nominalmente N = 200.
- R4.3 O sistema SHALL converter I = V_rms × 10 A/V, com a constante no `config.h`.
- R4.4 O processamento SHALL ocorrer na tarefa de controle a cada 5 ciclos, sem bloquear.

## R5. Determinismo

- R5.1 O sistema SHALL registrar com `esp_timer_get_time()` o início e a duração de cada ciclo de controle.
- R5.2 O sistema SHALL calcular e publicar, em janelas de 10 s: jitter mínimo, médio e máximo do período, pior tempo de execução (WCET observado) e prazos perdidos (execução > 20 ms ou atraso > 2 ms).
- R5.3 WHEN o usuário pedir, o sistema SHALL zerar as estatísticas e exportar o histograma de jitter em CSV, pelo console e pela interface.

## R6. Protocolo UART com o ESP32-S3

- R6.1 O sistema SHALL usar a UART2 (GPIO16 RX, GPIO17 TX) a 921600 bps 8N1, recepção por eventos do driver na `tarefa_uart`.
- R6.2 O sistema SHALL operar como escravo: WHEN receber um CMD válido, SHALL responder TEL em até 2 ms.
- R6.3 O sistema SHALL usar quadros binários de tamanho fixo, little-endian, CRC-16/CCITT-FALSE: CMD 16 bytes e TEL 28 bytes (layout no design.md).
- R6.4 IF o quadro tiver CRC errado, tamanho errado ou seq repetida, THEN o sistema SHALL descartá-lo e contá-lo.
- R6.5 IF 3 CMD consecutivos (150 ms) não forem recebidos em modo REMOTO, THEN o sistema SHALL entrar em estado seguro e registrar a falha "perda de comunicação".
- R6.6 WHILE a falha de comunicação estiver ativa, o sistema SHALL sair dela somente após um CMD válido com o bit "rearmar".
- R6.7 WHERE o modo for LOCAL, o sistema SHALL operar por interface web e console, e o prazo de comunicação SHALL ser substituído pelo homem-morto da interface (heartbeat de 500 ms, prazo de 2 s).
- R6.8 O sistema SHALL permitir escolher LOCAL ou REMOTO no `config.h` (padrão), no console (`MODO:`) e na interface.
- R6.9 O repositório SHALL conter `tools/sim_mestre.py`, que emula o S3, envia CMD a 50 ms, valida TEL, mede o tempo de ida e volta e gera CSV com estatísticas.

## R7. Segurança, estados e LEDs

- R7.1 O sistema SHALL ter os estados DESLIGADO, PARTINDO, OPERANDO, CALIBRACAO, FALHA e EMERGENCIA.
- R7.2 WHEN ligar, o sistema SHALL manter duty 0 por 1 s, fechar o relé, aguardar 1,5 s e só então liberar o PI.
- R7.3 WHEN desligar, o sistema SHALL levar o duty a 0, aguardar 0,5 s e abrir o relé.
- R7.4 O sistema SHALL detectar, em bitmask: sem rotação (duty > 10 % e rpm = 0 por 3 s com relé fechado), sobre-rotação (padrão 7000 rpm), sobrecorrente (limite configurável), perda de comunicação, prazo perdido em 5 ciclos seguidos, regime (10 min ligado, bloqueio de 20 min) e SCT inválido (informativo, ver R11).
- R7.5 WHEN uma falha for detectada, a tarefa de controle SHALL zerar o duty e abrir o relé no mesmo ciclo.
- R7.6 O sistema SHALL manter o watchdog de tarefa ativo nas tarefas de controle e de UART.
- R7.7 WHERE o modo for LOCAL, os LEDs SHALL seguir: verde fixo pronto, verde 1 Hz girando, amarelo fixo partida ou rampa, amarelo 2 Hz calibração ou bloqueio de regime, vermelho fixo falha, vermelho 4 Hz emergência.
- R7.8 WHERE o modo for REMOTO, os LEDs SHALL seguir o código dos bits 4-7 de flags do CMD conforme a Tabela 11 da monografia (design.md, seção 8), mas falha ou emergência locais SHALL ter prioridade e mostrar o vermelho. O buzzer existe só no S3.
- R7.9 Em qualquer estado, o estado seguro (duty 0, relé aberto) SHALL ser alcançável em no máximo um ciclo de controle.

## R8. Interface web e console

- R8.1 A interface SHALL continuar em HTML/CSS/JS puro, servida do LittleFS, sem participar do laço de controle.
- R8.2 O painel SHALL mostrar rpm alvo × medida, duty, corrente, estado, falhas, Kp/Ki e o quadro "Determinismo" (jitter mín/médio/máx, WCET, prazos perdidos, quadros UART recebidos, perdidos e com CRC inválido).
- R8.3 O gráfico de 60 s SHALL mostrar rpm alvo, rpm medida e duty em `<canvas>`.
- R8.4 A calibração SHALL permitir duty manual, registrar pares (duty, rpm em regime), gerar a tabela ff(), ajustar PPR, duty_max, rpm_max, Kp e Ki, e executar o "degrau de rpm" gravando a resposta a 50 Hz por 10 s em CSV.
- R8.5 O console SHALL manter os comandos existentes e acrescentar KP:x, KI:x, RPM:x, DEGRAU:x, STATS, STATS:ZERA, MODO:LOCAL/REMOTO.

## R10. Bomba peristáltica

- R10.1 O sistema SHALL controlar a bomba pelo GPIO33 (MOSFET IRLZ44N, ativo alto), desligada por padrão.
- R10.2 WHEN receber CMD válido com seq nova e dose_ms > 0, o sistema SHALL executar o pulso da bomba UMA vez, limitado a `DOSE_MS_MAX` do `config.h`.
- R10.3 IF chegar uma dose durante um pulso em andamento, THEN o sistema SHALL ignorá-la e contá-la como "dose rejeitada".
- R10.4 O sistema SHALL ligar a bomba somente com o relé fechado, no estado OPERANDO e sem falha.
- R10.5 WHEN o estado seguro for acionado (falha, emergência, desligamento, homem-morto), o sistema SHALL desligar a bomba no mesmo ciclo de controle.
- R10.6 O pulso SHALL ser temporizado pela tarefa de controle, com resolução de 20 ms, sem `delay()`.
- R10.7 O sistema SHALL medir o tempo REAL em que o MOSFET ficou ligado e somá-lo em `bomba_ms_acum` (u32), que não zera durante a batelada, e publicá-lo no TEL.

## R11. Plausibilidade do SCT

- R11.1 IF o nível DC do canal do SCT se afastar de 1,65 V em mais de 0,5 V, THEN o sistema SHALL ligar o bit 6 de `falhas` ("SCT inválido").
- R11.2 O bit "SCT inválido" SHALL NOT parar o motor, abrir o relé nem alterar o estado. O S3 decide pelo estado FALHA.

## R12. Temporizador de controle no núcleo 1

- R12.1 O sistema SHALL disparar a tarefa de controle por um timer de hardware do grupo 0 (driver legado ``driver/timer.h``), com período de 20 ms.
- R12.2 A ISR do timer SHALL ser registrada com ``ESP_INTR_FLAG_IRAM`` e alocada a partir de uma tarefa fixada no núcleo 1, de modo que a interrupção resida nesse núcleo.
- R12.3 A ISR SHALL residir em IRAM e SHALL apenas chamar ``vTaskNotifyGiveFromISR`` para a tarefa de controle e ``portYIELD_FROM_ISR``.
- R12.4 WHERE a opção de compilação ``DISPARO_ESP_TIMER`` estiver ligada no ``config.h``, o sistema SHALL disparar o controle por ``esp_timer`` periódico, para comparar o jitter das duas versões.
- R12.5 O sistema SHALL alocar as interrupções de captura (MCPWM), ADC (I2S) e UART no núcleo 0, para que o núcleo 1 atenda só o controle.

## R13. Política de escrita na flash

- R13.1 O sistema SHALL NOT escrever na NVS nem no LittleFS enquanto o relé estiver fechado ou o estado for diferente de DESLIGADO.
- R13.2 WHEN um pedido de gravação (Kp, Ki, ff, PPR, limites, velocidades, modo) ocorrer com a escrita bloqueada, o sistema SHALL aplicar o valor na RAM e manter a gravação pendente.
- R13.3 WHEN o estado voltar a DESLIGADO com o relé aberto, o sistema SHALL gravar automaticamente as pendências.
- R13.4 A interface SHALL indicar "gravação pendente" enquanto houver pendências.
- R13.5 Os CSV exportados SHALL ser servidos da RAM. A leitura de arquivos do LittleFS continua permitida.

## R14. Janela de RMS ajustada à taxa real do ADC

- R14.1 O sistema SHALL medir a taxa real do ADC contando amostras entre timestamps de ``esp_timer_get_time()`` em janelas de 1 s, e publicá-la (``adc_taxa_hz``) em STATS e no painel.
- R14.2 O sistema SHALL calcular N = round(taxa_real × 0,1), limitado entre 150 e 250, e usar esse N como tamanho da janela de RMS no lugar de 200 fixo.

## R15. Códigos de LED do CMD

- R15.1 O sistema SHALL mapear o código de LED (bits 4-7 de flags) para os padrões dos três LEDs conforme a Tabela 11 da monografia, por uma função pura em ``lib/logica``, coberta por teste dos 16 códigos.
- R15.2 O módulo de LEDs SHALL suportar os padrões fixo, 0,2 Hz, 0,5 Hz, 1 Hz, 2 Hz, 4 Hz e a alternância em fase oposta entre dois LEDs (1 Hz e 2 Hz).
- R15.3 Códigos de 11 a 15 SHALL apagar os três LEDs.

## R16. Build reprodutível

- R16.1 O ``platformio.ini`` SHALL fixar ``mathieucarbou/ESPAsyncWebServer@3.6.0`` e ``mathieucarbou/AsyncTCP@3.3.2``.
- R16.2 O ambiente ``esp32dev_esptimer`` SHALL herdar as ``build_flags`` de ``esp32dev`` e acrescentar ``-DDISPARO_ESP_TIMER=1``.
- R16.3 O log verboso do build dos dois ambientes SHALL mostrar ``-DCONFIG_ASYNC_TCP_RUNNING_CORE=0`` e ``-std=gnu++17``.

## R17. Corrente vencida

- R17.1 IF nenhuma janela de RMS nova fechar em ``CORRENTE_VALIDADE_MS`` (300 ms), THEN o sistema SHALL tratar a corrente como inválida.
- R17.2 WHILE a corrente for inválida, o campo ``i_rms_ma`` do TEL SHALL valer ``0xFFFF`` (valor reservado); medidas válidas SHALL saturar em ``0xFFFE``.
- R17.3 A sobrecorrente e o bit "SCT inválido" SHALL ser avaliados somente com corrente válida.

## R9. Qualidade

- R9.1 A lógica pura (PI, anti-windup, ff(), rpm, CRC, empacotamento, regras de falha, pulso da bomba, plausibilidade do SCT) SHALL ficar em `lib/logica/` com testes Unity em `env:native`.
- R9.2 `pio run -e esp32dev` SHALL compilar sem erros nem avisos novos e `pio test -e native` SHALL passar.
- R9.3 O README SHALL documentar as tarefas, o protocolo, o teste de determinismo, a calibração e o ajuste do PI, e os avisos de segurança.
