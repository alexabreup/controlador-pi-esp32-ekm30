# Nó do motor · Batedeira Electrolux EKM30 (tempo real determinístico)

Firmware (PlatformIO, Arduino-ESP32 2.0.17 sobre ESP-IDF 4.4) que fecha uma **malha PI de rotação** do motor da batedeira, mede o **próprio determinismo** e conversa com o ESP32-S3 supervisor por um protocolo binário mestre-escravo. A interface web (HTML/CSS/JS puro) serve para operar, calibrar e documentar.

Cascata de malhas: **(1)** triac, na placa original, 8,33 ms · **(2)** PI de rotação, **neste nó**, 20 ms · **(3)** supervisor paraconsistente no S3, 200 ms · **(4)** PI de temperatura por dosagem no S3, cerca de 30 s.

A spec está em `.kiro/specs/no-motor-ekm30/` (requisitos EARS, design, tarefas) e as regras do código em `.kiro/steering/regras-firmware.md`.

## AVISOS DE SEGURANÇA (leia antes de ligar qualquer coisa)

- **A placa da batedeira é VIVA (rede 127 V).** Todo o lado da batedeira é potencial da rede.
- **NUNCA ligue o GND do ESP32 à placa da batedeira.** A única ligação entre os dois lados são os optoacopladores PC817 U2 (comando) e U3 (rotação).
- Use **DR de 30 mA** na alimentação da bancada.
- No **primeiro acionamento**, alimente a batedeira com uma **lâmpada incandescente em série** (ex.: 60 W). Se a lâmpada acender forte, há curto: desligue.
- A parada de emergência da interface e do S3 é **software**. Tenha sempre uma chave física na rede.
- O ESP32 do nó e o adaptador USB-serial do `sim_mestre.py` compartilham GND com o PC. Esse GND **nunca** pode tocar a placa viva.
- A senha do Wi-Fi padrão (`cfg::AP_SENHA`) é pública neste repositório: **troque-a**. A API não tem autenticação; a proteção é o WPA2 do ponto de acesso.
- Recomendação de hardware (não alterado aqui): resistor de 10 kΩ de GPIO25 ao GND e de GPIO33 ao GND garantem comando em 0 e bomba desligada enquanto o ESP32 inicia.
- A bomba só liga com OPERANDO e relé fechado, mas o MOSFET é a última barreira: use fusível na linha da bomba.

## Pinos

| GPIO | Função | Direção | Observação |
|------|--------|---------|------------|
| 25 | PWM do comando de velocidade (LEDC, 1 kHz, 12 bits) | saída | 470 Ω → LED do PC817 U2. Nível baixo = estado seguro. Cursor ≈ 4,9 V × duty |
| 27 | Rotação (captura de período MCPWM, borda de descida) | entrada | Coletor do PC817 U3, pull-up externo 10 kΩ a 3,3 V. Sinal invertido |
| 13 | Relé K1 | saída | Ativo BAIXO. GPIO13 (D13) = LOW fecha K1; padrão HIGH, desligado |
| 33 | Bomba peristáltica (MOSFET IRLZ44N) | saída | Ativo ALTO. Padrão: desligada |
| 34 | SCT-013 condicionado (ADC1_CH6, I2S0 + DMA) | entrada | 1,65 V de polarização, 10 A/V com 3 voltas |
| 16 / 17 | UART2 RX / TX para o ESP32-S3 | entrada / saída | 921600 bps 8N1, GND comum. O S3 usa TX = GPIO17 e RX = GPIO18 |
| 19 / 21 / 22 | LEDs verde / amarelo / vermelho | saída | 330 Ω, ativos altos |

Não usados: GPIO 0, 2, 12, 15 (boot) e 6 a 11 (flash).

## Tarefas e prazos

| Tarefa | Núcleo | Prioridade | Período | Prazo | O que faz |
|---|---|---|---|---|---|
| `controle` | **1** | `configMAX_PRIORITIES - 2` (23) | **20 ms** (ISR do timer de hardware + notificação) | execução < 20 ms e início atrasado < 2 ms | Comandos, falhas, PI, PWM, relé, bomba, corrente (a cada 100 ms), LEDs, estatísticas. **Sem** delay, alocação, Serial, rede ou espera em fila |
| ISR do timer de hardware (grupo 0) | **1** | interrupção (IRAM) | 20 ms | microssegundos | Só `vTaskNotifyGiveFromISR` + `portYIELD_FROM_ISR` para a tarefa de controle |
| esp_timer (IDF) | 0 | alta (IDF) | 20 ms | | **Só** com `DISPARO_ESP_TIMER=1`: o callback notifica a tarefa de controle |
| `init_n0` | 0 | 5 | uma vez, no `setup()` | | Instala MCPWM, I2S, UART2 e Wi-Fi no núcleo 0 e termina |
| `uart` | 0 | 6 | por evento | **TEL em até 2 ms** após o CMD | Protocolo com o S3 |
| `telemetria` | 0 | 1 | 50 ms | | Console serial, CSV de 250 ms, WebSocket de 4 Hz, gravação na NVS |
| AsyncTCP / Wi-Fi | 0 | 10 / IDF | | | Servidor web assíncrono (`CONFIG_ASYNC_TCP_RUNNING_CORE=0`) |
| ISR de captura (MCPWM) | 0 | interrupção (IRAM) | por borda | microssegundos | Só grava o período no buffer de 8 posições. O timestamp é de hardware, então a latência da ISR não altera a medida |
| ISRs do I2S/DMA e da UART2 | 0 | interrupção | por bloco / por 16 bytes | | Mantidas fora do núcleo do controle |

**Por que assim.** Uma interrupção fica no núcleo que a aloca, e o `setup()` do Arduino roda no núcleo 1. Por isso a tarefa de controle (fixada no núcleo 1) é quem registra a ISR do timer, e uma tarefa de inicialização fixada no núcleo 0 instala os demais periféricos. No núcleo 1 ficam só a ISR do timer, o tick do FreeRTOS e o controle. Detalhes e justificativas em `.kiro/specs/no-motor-ekm30/design.md`, seção 13.

**Comparar o jitter dos dois disparos** (para a monografia): `pio run -e esp32dev -t upload` (timer de hardware, padrão) e `pio run -e esp32dev_esptimer -t upload` (`DISPARO_ESP_TIMER=1`, `esp_timer`). O disparo em uso aparece em `STATS` e no painel. Rode o procedimento "Teste do determinismo" abaixo em cada versão, com as mesmas condições (Wi-Fi e UART ativos).

Watchdog de tarefa (5 s) em `controle`, `uart` e `telemetria`. Troca de dados entre núcleos só por seção crítica curta (`portMUX`) ou fila com timeout zero. O controle nunca espera a rede. Os parâmetros são lidos de uma cópia em RAM e a NVS só é gravada pela `telemetria`.

## Compilar, testar e gravar

```powershell
# Compilador para os testes nativos (neste PC está no MSYS2; só vale para a sessão)
$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH

pio test -e native                 # testes Unity da lógica pura (160 casos)
pio run -e esp32dev                # compila o firmware
pio run -e esp32dev -t upload      # grava o firmware
pio run -e esp32dev -t uploadfs    # grava a interface web atual (LittleFS, pasta data/)
pio device monitor                 # console, 115200
```

`pio run -t buildfs` gera a imagem do LittleFS sem placa. Regravar o firmware não apaga o sistema de arquivos e o `uploadfs` não apaga a calibração (NVS).

Depois de atualizar `data/` é obrigatório executar `pio run -e esp32dev -t uploadfs`; a placa pode continuar servindo o `app.js` antigo mesmo após o upload do firmware. “UART sem retorno” é falha somente em modo REMOTO. Em LOCAL, bytes inválidos aparecem apenas como aviso informativo de ruído na UART (GPIO16); com a linha ociosa não há aviso.

Estrutura: `include/config.h` (todas as constantes), `lib/logica/` (lógica pura: PI, ff, captura, protocolo, regras de falha, pulso da bomba, estatísticas), `src/` (módulos de hardware e tarefas), `data/` (interface), `test/test_logica/`, `tools/`.

## Política de escrita na flash

Escrever na flash desabilita o cache nos dois núcleos por alguns milissegundos e atrasa o controle. Por isso **nada é gravado na NVS ou no LittleFS enquanto o relé estiver fechado ou o estado for diferente de DESLIGADO** (PARTINDO, OPERANDO, CALIBRACAO, FALHA e EMERGENCIA também bloqueiam).

- Alterar Kp, Ki, tabela ff(), PPR, limites, VEL 1/2 ou o modo com o motor ligado **vale na hora** (RAM), mas fica **pendente**. A interface mostra "GRAVAÇÃO PENDENTE" e o console mostra `[GRAVACAO PENDENTE]` no `STATUS`.
- Quando o estado volta a DESLIGADO com o relé aberto (depois de DESLIGAR ou de REARMAR), as pendências são gravadas sozinhas, na tarefa de telemetria.
- **Se o ESP32 reiniciar antes, as pendências se perdem.** Para garantir a gravação, desligue a máquina depois de calibrar.
- Salvar a rede Wi-Fi só é aceito nesse mesmo estado.
- Os CSV (histograma, degrau) vêm da RAM. A leitura dos arquivos da interface (LittleFS) continua permitida.

## Interface web

Conecte-se ao Wi-Fi **EKM30-Bancada** e abra **http://192.168.4.1**. Com rede local salva (aba Calibração) o nó responde em **http://ekm30.local**.

- **Painel:** rpm medida × alvo, duty, corrente, estado, falhas, Kp/Ki, bomba acumulada, nível DC do SCT, LEDs espelhados, quadro **Determinismo** (jitter mín/médio/máx, atraso, WCET, prazos perdidos, UART recebidos/perdidos/CRC) e gráfico de 60 s (alvo, medida e duty).
- **Comando:** LIGAR, DESLIGAR, VEL 1, VEL 2, rpm direto, PARADA DE EMERGÊNCIA, REARMAR, modo LOCAL/REMOTO e pulso de teste da bomba. Heartbeat automático de 500 ms; se o WebSocket cair aparece um aviso em destaque.
- **Calibração:** duty manual em passos de 0,5 %, registro de pares (duty, rpm) e geração da tabela ff(), salvar VEL 1/VEL 2, PPR, duty máximo, rpm máximo, Kp, Ki, corrente máxima, **degrau de rpm** (CSV a 50 Hz), exportar registro do painel e o histograma de jitter (CSV).
- **Seletor:** NIVEL 0..12 corresponde a 12 velocidades e `PULSE` é momentâneo. O alvo e a planta permanecem limitados a 6600 rpm. A proteção térmica aplica 10 min de operação acima do limiar de duty e exige 20 min de resfriamento.

Mantenha a aba em primeiro plano com a máquina ligada em modo LOCAL: o navegador reduz os temporizadores de abas em segundo plano e o homem-morto desliga o motor com segurança.

## Console serial (115200)

`STATUS`, `HEADER`, `STATS`, `STATS:ZERA`, `STATS:HIST`, `LIGA`, `DESLIGA`, `NIVEL:n`, `RPM:x`, `DEGRAU:x`, `DUTY:x` (calibração), `CAL:ON/OFF`, `SALVA:V1`, `SALVA:V2`, `PONTO`, `FF:SALVA`, `FF:LIMPA`, `KP:x`, `KI:x`, `PPR:n`, `DUTY_MAX:x`, `RPM_MAX:x`, `IMAX:x`, `MODO:LOCAL`, `MODO:REMOTO`, `DOSE:ms`, `EMERG`, `REARMA`, `SEMMOTOR:ON/OFF`.

CSV a cada 250 ms: `ms,estado,modo,rele,nivel,rpm_alvo,rpm,duty,v_cursor,hz,periodo_us,i_rms_a,t_ligado_s,bloqueio_s,falhas`.

## Estados, falhas e LEDs

Estados: DESLIGADO, PARTINDO, OPERANDO, CALIBRACAO, FALHA, EMERGENCIA. Partida: duty 0 por 1 s → relé fecha → 1,5 s → libera o PI. Desligamento: duty 0 → 0,5 s → relé abre. Em qualquer falha, o duty vai a 0 e o relé e a bomba abrem **no mesmo ciclo** em que ela é detectada.

| Bit | Falha | Regra |
|---|---|---|
| 0 | Sem rotação | duty > 10 % e rpm = 0 por 3 s, com relé fechado |
| 1 | Sobre-rotação | rpm > limite (padrão 7000) |
| 2 | Sobrecorrente | I_rms > limite (padrão 5 A, configurável) |
| 3 | Perda de comunicação | modo REMOTO: 3 CMD seguidos (150 ms) sem chegar. Sai só com CMD válido com o bit "rearmar" |
| 4 | Prazo perdido | 5 ciclos seguidos com execução > 20 ms ou início atrasado > 2 ms |
| 5 | Regime | 10 min de relé fechado: desliga e bloqueia 20 min. **Não** é FALHA: sai sozinho |
| 6 | SCT inválido | nível DC fora de 1,65 V ± 0,5 V. **Informativo**: não para o motor, o S3 decide |

LEDs (modo LOCAL): verde fixo = pronto · verde 1 Hz = girando · amarelo fixo = partida ou rampa · amarelo 2 Hz = calibração ou bloqueio de regime · vermelho fixo = falha · vermelho 4 Hz = emergência. No modo REMOTO os LEDs seguem o código pedido pelo S3 (bits 4-7 de flags, tabela na seção do protocolo), mas falha ou emergência locais sempre mostram o vermelho.

## Protocolo UART com o ESP32-S3

UART2, **921600 bps 8N1**. O S3 (mestre) envia CMD a cada 50 ms; o nó (escravo) responde TEL na hora, em até 2 ms. Quadros binários de tamanho fixo, **little-endian**, **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF, sem reflexão, xorout 0; `"123456789"` → `0x29B1`) sobre todos os bytes, exceto o próprio CRC (gravado little-endian ao final).

**CMD (16 bytes)**

| Offset | Tam | Campo |
|---|---|---|
| 0 | 2 | `A5 5A` |
| 2 | 1 | tipo `01` |
| 3 | 1 | seq |
| 4 | 4 | t_mestre_ms |
| 8 | 2 | rpm_alvo |
| 10 | 2 | dose_ms |
| 12 | 1 | flags: bit0 relé, bit1 emergência, bit2 rearmar, bits 4-7 código de LED (tabela abaixo) |
| 13 | 1 | reservado |
| 14 | 2 | crc16 |

**Códigos de LED (bits 4-7 de flags)**: Tabela 11 da monografia, a mesma do S3 (o buzzer fica só no S3). Implementada em `lib/logica/padroes_led.cpp` e testada para os 16 códigos.

| Código | Verde | Amarelo | Vermelho |
|---|---|---|---|
| 0 | apagado | apagado | apagado |
| 1 | fixo | apagado | apagado |
| 2 | apagado | 1 Hz | apagado |
| 3 | 2 Hz alternado com o amarelo | 2 Hz alternado com o verde | apagado |
| 4 | apagado | fixo | 2 Hz |
| 5 | apagado | 2 Hz | fixo |
| 6 | 0,5 Hz | fixo | apagado |
| 7 | apagado | 1 Hz alternado com o vermelho | 1 Hz alternado com o amarelo |
| 8 | apagado | apagado | fixo |
| 9 | 0,2 Hz | apagado | apagado |
| 10 | 4 Hz | 4 Hz | 4 Hz |
| 11 a 15 | apagado | apagado | apagado |

"Alternado" significa em fase oposta: quando um acende, o outro apaga. Falha ou emergência **locais** têm prioridade sobre o pedido do S3 e mostram o vermelho (fixo na falha, 4 Hz na emergência), com os outros LEDs apagados.

**TEL (28 bytes)**

| Offset | Tam | Campo |
|---|---|---|
| 0 | 2 | `A5 5A` |
| 2 | 1 | tipo `81` |
| 3 | 1 | seq_eco |
| 4 | 4 | t_escravo_ms |
| 8 | 2 | rpm |
| 10 | 2 | duty_x10 (0,1 %) |
| 12 | 2 | i_rms_ma: corrente RMS em mA. **`0xFFFF` é reservado: corrente inválida** (ver abaixo) |
| 14 | 1 | estado (tabela abaixo) |
| 15 | 1 | falhas (bitmask, tabela abaixo) |
| 16 | 2 | jitter_max_us (máx do \|desvio do período\| na última janela de 10 s) |
| 18 | 2 | wcet_us (pior execução na última janela de 10 s) |
| 20 | 2 | quadros_perdidos (lacunas de seq nos CMD recebidos) |
| 22 | 4 | **bomba_ms_acum**: tempo REAL, em ms, com o MOSFET da bomba ligado; nunca zera até reiniciar |
| 26 | 2 | crc16 |

**Campo `estado`** (igual ao enum `seguranca::Estado` em `src/seguranca.h`):

| Valor | Estado |
|---|---|
| 0 | DESLIGADO |
| 1 | PARTINDO |
| 2 | OPERANDO |
| 3 | CALIBRACAO |
| 4 | FALHA |
| 5 | EMERGENCIA |

**Campo `falhas`** (máscara de bits, igual às constantes `FALHA_*` de `lib/logica/protocolo.h`):

| Bit | Máscara | Falha | Observação |
|---|---|---|---|
| 0 | `0x01` | Sem rotação | duty > 10 % e rpm = 0 por 3 s, relé fechado. Trava em FALHA |
| 1 | `0x02` | Sobre-rotação | rpm acima do limite. Trava em FALHA |
| 2 | `0x04` | Sobrecorrente | só com corrente válida. Trava em FALHA |
| 3 | `0x08` | Perda de comunicação | modo REMOTO, 150 ms sem CMD. Trava em FALHA |
| 4 | `0x10` | Prazo perdido | 5 ciclos seguidos. Trava em FALHA |
| 5 | `0x20` | Regime | bloqueio de 20 min ativo. **Informativo**: não é FALHA, sai sozinho |
| 6 | `0x40` | SCT inválido | nível DC fora de 1,65 V ± 0,5 V. **Informativo**: não para o motor |

**Campo `i_rms_ma`**: corrente RMS da última janela de 100 ms, em mA, saturada em `0xFFFE` (65,534 A). **`0xFFFF` é um valor reservado: corrente inválida**, isto é, nenhuma janela de RMS nova fechou em `CORRENTE_VALIDADE_MS` (300 ms) ou ainda não houve nenhuma. O S3 não deve tratar `0xFFFF` como 65 A. A sobrecorrente e o bit "SCT inválido" só valem com corrente válida. `0` mA válido é diferente de `0xFFFF`.

**Saída de FALHA depois de perda de comunicação.** Depois da falha "perda de comunicação" o nó só sai de FALHA com um CMD válido em que o bit "rearmar" (bit 2 de flags) tem **borda de subida**: o bit precisa ter valor 0 no CMD anterior e 1 no atual. Manter o bit em 1 não rearma, e o bit também não vale com o bit de emergência ligado. Isso vale para todas as falhas em modo REMOTO.

Regras: CRC errado, tipo ou tamanho errado e seq repetida são descartados e contados (sem TEL). O CMD válido vira comando só no modo **REMOTO**. A tarefa de controle nunca espera a UART: o CMD vai para uma caixa de correio sob `portMUX`. Quando o S3 não existe, o nó opera em modo **LOCAL** (padrão `MODO_REMOTO_PADRAO` no `config.h`; troca pela interface ou por `MODO:`); nele, o prazo de comunicação é substituído pelo homem-morto da web (heartbeat de 500 ms, prazo de 2 s).

**Dose da bomba.** `dose_ms > 0` em CMD válido com seq nova gera **um** pulso, limitado a `DOSE_MS_MAX` (5000 ms). Dose durante um pulso é ignorada e contada como rejeitada; dose com a bomba não permitida (fora de OPERANDO ou relé aberto) é negada e contada. O pulso é temporizado pelo controle com resolução de 20 ms (o pulso real pode passar até 20 ms da dose) e o tempo **real** ligado é somado em `bomba_ms_acum`, que alimenta a hidratação no S3.

## Teste do determinismo

Objetivo: obter os números da monografia (jitter, WCET, prazos perdidos e tempo de ida e volta da UART) **no pior caso**, com tudo ativo.

1. Grave firmware e interface. Ligue o ESP32 por USB. **Sem energizar a batedeira** (relé sem carga) é suficiente para o teste de tempo.
2. Gere carga realista: conecte um celular ou PC ao Wi-Fi do nó, abra o **Painel** (WebSocket a 4 Hz) e mantenha o console serial aberto (CSV a cada 250 ms).
3. Ligue o adaptador USB-serial à UART2 (TX do adaptador → GPIO16, RX do adaptador → GPIO17, GND comum) e, com FTDI, ajuste o *latency timer* para **1 ms** (o padrão de 16 ms mascara os 2 ms do nó).
4. Zere as estatísticas: `STATS:ZERA` (ou o botão do painel).
5. Rode o simulador do S3 por pelo menos 10 minutos:

   ```powershell
   pip install pyserial
   python tools/sim_mestre.py --porta COM5 --duracao 600 --csv rtt.csv
   # com a máquina ligada em modo REMOTO e doses:
   python tools/sim_mestre.py --porta COM5 --duracao 600 --rele --rpm 3000 --rearmar --dose-ms 500 --dose-cada 100
   # para conferir a contagem de CRC do nó: corrompe 1 CMD em 20
   python tools/sim_mestre.py --porta COM5 --duracao 60 --corrompe-cada 20
   ```

   Ao final o script imprime mínimo, média, máximo e percentil 99 do tempo de ida e volta, quadros perdidos e CRC inválidos, e grava o CSV. Confira o `autoteste` do próprio script com `python tools/sim_mestre.py --autoteste`.
6. Leia as estatísticas do nó: `STATS` mostra a janela de 10 s (jitter mín/médio/máx, atraso, WCET, prazos perdidos), os acumulados, os contadores da UART (incluindo o tempo interno de resposta, do evento do driver ao TEL no FIFO, e quantas respostas passaram de 2 ms), a bomba e a taxa real do ADC. `STATS:HIST` imprime o **histograma de jitter** (64 classes de 50 µs, de −1000 a +2200 µs); o painel exporta o mesmo em CSV.
7. Critérios sugeridos para a monografia: 0 prazos perdidos e 0 ciclos pulados; WCET bem abaixo de 20 ms; jitter máximo dentro de ±2 ms; todas as respostas da UART abaixo de 2 ms. Repita com as duas versões do disparo (`esp32dev` com timer de hardware e ISR no núcleo 1, e `esp32dev_esptimer`, onde o callback do `esp_timer` roda no núcleo 0 junto do Wi-Fi) e compare o histograma e o jitter máximo (design.md, seção 13).

**Valores medidos na placa.** Primeira medição real, no DevKit V1 com `TIMER_HW` (`esp32dev`), cerca de 4 min depois do reinício, com o ponto de acesso Wi-Fi no ar, **sem cliente conectado** e **sem tráfego UART**. Não é o pior caso: repita com o painel aberto num celular e com o enlace do S3 ativo, e depois com `esp32dev_esptimer`.

| Grandeza | Medido (`TIMER_HW`, em repouso) | `ESP_TIMER` |
|---|---|---|
| Jitter do período, janela de 10 s (mín / médio / máx), µs | −4 / 0 / +4 | não medido |
| Jitter do período, acumulado em 12 837 ciclos (mín / máx), µs | −9 / +9 | não medido |
| WCET da tarefa de controle, µs | 506 (janela), 518 (acumulado) | não medido |
| Prazos perdidos e ciclos pulados | 0 e 0 | não medido |
| Ida e volta da UART (mín / média / máx / p99), µs | não medido (enlace sem resposta, ver abaixo) | não medido |
| Resposta interna do nó (máx), µs | não medido | não medido |
| `adc_taxa_hz` efetiva (esperado 2000) e N usado | 1971 Hz (bruta 19456 Hz, esperado 20000) e N = 197 | não medido |

A taxa real do ADC ficou 2,7 % abaixo do nominal, e a janela de RMS se ajustou sozinha (N = 197 em vez de 200).

## Teste com o banco de provas S3

Um segundo ESP32-S3 roda um **banco de provas** que simula a placa da batedeira e o supervisor. Pela serial dele (115200) respondem `STATUS`, `STATS`, `TESTE:TUDO` e `FALHA:nome`. No `STATUS` ele mostra o PWM que lê, a rpm simulada da planta (`K` em rpm/%, `TAU` em s, `PPR`) e o último TEL recebido; no `STATS`, os contadores `CMD`, `TEL_ok`, `crc`, `perdidos` e `RTTmax`.

**Ligações** (lógica de 3,3 V nas duas placas, **GND comum**; confira os pinos de PWM e de pulso no firmware do S3):

| Do S3 | Para o DevKit | Função |
|---|---|---|
| TX (GPIO17) | **GPIO16** (RX2) | CMD, 921600 bps 8N1 |
| RX (GPIO18) | **GPIO17** (TX2) | TEL |
| entrada de PWM | **GPIO25** | comando de velocidade (substitui o PC817 U2) |
| saída de pulso (borda de descida a cada volta) | **GPIO27** | rotação simulada (sem o PC817 U3) |
| GND | GND | referência comum |

**Diagnóstico do enlace UART.** No DevKit, `STATS` mostra `bytes_rx`, `descartados` e `erros_uart`; no S3, `STATS`. Com o S3 enviando 20 CMD/s (320 bytes/s), leia assim:

| O que se vê | Significa |
|---|---|
| `bytes_rx` quase parado (0 ou 1) com o S3 contando CMD | o sinal não chega ao GPIO16: fio, pino ou GND |
| `bytes_rx` cresce e `erros_uart` também | baud rate diferente do 921600 |
| `bytes_rx` cresce, `descartados` quase igual, `cmd` = 0 | bytes sem o cabeçalho `A5 5A` ou polaridade/pinos trocados |
| `cmd` cresce, `crc` cresce | ruído, fio longo ou GND ruim |
| `cmd` cresce, `tel` cresce, mas o S3 mostra `TEL_ok` = 0 | o caminho DevKit → S3 (GPIO17 → RX do S3) está interrompido |
| `cmd` e `tel` crescem, e o S3 mostra `TEL_ok` crescendo | enlace funcionando |

**Roteiro** (a batedeira real fica desconectada; os contatos do relé K1 ficam sem carga):

1. Ligue tudo, abra o painel (`http://192.168.4.1`) e confira no S3 que `TEL_ok` cresce e o `RTTmax` aparece. Meta: `TEL_ok` ≈ `CMD`, `crc` = 0 e `RTTmax` abaixo de 2 ms (com o *latency timer* do adaptador em 1 ms, se houver).
2. **Modo LOCAL.** LIGAR, esperar ~2,5 s (PARTINDO → OPERANDO), VEL 1. O S3 deve ler um PWM acima de 0 % e a rpm simulada subir. O DevKit deve mostrar `rot_valida` e a rpm. Com `K = 66 rpm/%`, o padrão provisório (20 % → 1500 rpm) fica com cerca de 1320 rpm só pelo ff(), e o PI completa o resto. Registre o tempo de acomodação.
3. **Degrau de rpm** (aba Calibração): alvo 3000, baixe o CSV e compare K e τ medidos com os do S3 (`K = 66`, `τ = 1 s`). É a verificação do método de ajuste do PI.
4. **Modo REMOTO** (`MODO:REMOTO` com a máquina desligada): o S3 passa a comandar. Confirme estado, relé e rpm_alvo vindos do CMD, e os LEDs seguindo o código do CMD (Tabela 11).
5. **Falhas:** use `FALHA:nome` no S3 (consulte os nomes aceitos no firmware dele) e confira no DevKit as falhas sem rotação, sobre-rotação, perda de comunicação (desligue o fio do TX do S3: em 150 ms deve ir a FALHA com o bit 3) e o rearme só pela borda de subida do bit.
6. Meça o determinismo com o enlace ativo (procedimento acima) e repita com `esp32dev_esptimer`.

**Calibração e conferência de PPR (banco S3).** Use `PPR:1` nos dois lados como valor provisório. Em velocidade baixa e estável, compare no `STATUS` do S3 e no `STATUS` do DevKit a rpm, `Hz` e `bordas/s`. No teto de 6600 rpm, PPR=1 deve produzir aproximadamente 110 bordas/s (`Hz = rpm × PPR / 60`). Se divergir, corrija com `PPR:x` **nos dois lados** e repita. Nunca eleve `RPM_MAX` para mascarar sobre-rotação: verifique PPR divergente, ruído e a ligação do GPIO27. O comando de K1 é ativo baixo: GPIO13 (D13) LOW = fechado/energizado e HIGH = aberto/seguro.

## Modo de apresentação (potenciômetro)

Plano B enquanto o sinal de rotação do CON1 não estiver resolvido. O DevKit faz o papel do botão de velocidade (PWM no GPIO25 → U2 → cursor do VR1) e a placa original da EKM30 regula a rotação pelo próprio sensor (hipótese A9). O PI de rotação do DevKit **não** fecha a malha neste modo (o STATUS não mostra `[PI]`).

**Preparação (com a rede desligada, plugue fora da tomada):**

1. Desligue o fio do **OP** da borneira de 3 vias (GND / OP / +VCC) da placa de interface. Com o OP ligado, o sinal falso no GPIO27 dispara a sobre-rotação e abre o relé ao dar a partida (ver "Pendência do CON1"). Isso é só ligação física; o firmware não foi alterado.
2. Uma pessoa com a mão no plugue ou na chave de corte durante toda a demonstração. **A bancada não tem DR**: ninguém toca na placa da EKM30 com a rede ligada.

**Roteiro (console serial 115200 ou painel):**

```
SEMMOTOR:ON      # só com a máquina DESLIGADA: desliga apenas a falha "sem rotação" (sem OP não há rpm medida)
LIGA             # duty 0 por 1 s, fecha o K1 (D13 em LOW), placa energizada
NIVEL:1          # ... NIVEL:12  -> o DevKit posiciona o "botão"; a placa original regula a rotação
PULSE:ON         # momentâneo, velocidade máxima; PULSE:OFF para voltar
NIVEL:0
DESLIGA          # rampa a 0, relé abre
SEMMOTOR:OFF
```

**Proteções que continuam ativas:** relé K1 (abre em falha, emergência e DESLIGA), emergência (`EMERG`), homem-morto (2 s sem heartbeat do painel), regime 10/20 min, sobrecorrente pelo SCT-013 (GPIO35) e sobre-rotação. Fica desligada apenas a proteção de rotação zero (`SEMMOTOR:ON`); por isso a operação exige a pessoa no plugue.

### Pendência do CON1 (medições de 02/12/2026)

- OP do sensor no osciloscópio (referência duvidosa): dente-de-serra de 60 Hz, de cerca de 0,3 a 2,4 V.
- GPIO27 contra o GND do DevKit: cerca de 1 V em repouso (faixa indefinida da entrada); o comando `CON1` mostra **PRESO EM BAIXO** (`baixo=100%`, 0 descidas em 200 ms).
- Placa energizada pelo K1, duty 0, motor parado (`logs/diag_con1_20261202_184807_parado.txt`): GPIO27 preso em baixo, `bordas/s=0`, nenhuma sobre-rotação.
- Ao dar partida no motor: o contador acumulou bordas (342, depois 448) com cerca de **50 % rejeitadas** pelo filtro de período (`rejeitadas=224`), e o firmware entrou em `SOBRE_ROTACAO` (rpm > `RPM_MAX` = 7000 com PPR = 1), abrindo o relé. Também houve bordas isoladas sem rede, no chaveamento do relé.
- Interpretação: as bordas só aparecem com o motor/triac em operação e metade é rejeitada como pico curto, o que indica ruído do disparo do triac (síncrono com a rede, 120 eventos/s × 60 = 7200 rpm) e não pulso de rotação. O PPR real não pôde ser calibrado.
- Correções propostas, ainda não testadas (com a rede desligada): 100 nF entre base e emissor do Q3 (lado vivo); 22 a 47 nF entre o GPIO27 e o GND do DevKit (lado SELV); definitivo: comparador LM393 com limiar entre os dois níveis do sensor, acionando o LED do U3.
- A sobre-rotação abrindo o relé com sinal falso é evidência de que a proteção funciona; `RPM_MAX` não foi alterado.

## Primeiro teste, sem o motor (canal 1)

1. Contatos do relé K1 **sem carga**. Alimente os 5,14 V do VR1 com fonte de bancada isolada (preferível) ou energize a placa só com DR de 30 mA, lâmpada em série e motor desconectado.
2. Na aba Calibração ative o **Teste sem motor** (`SEMMOTOR:ON`, só desligado): ele desativa apenas a falha "sem rotação". Desative antes de ligar o motor.
3. `LIGA`, aguarde ~2,5 s, `CAL:ON` e meça no cursor do VR1: `DUTY:0` → 0 V; `DUTY:25` → ≈ 1,23 V; `DUTY:50` → ≈ 2,45 V; duty máximo (60 %) → ≈ 2,94 V. A rampa sobe 10 %/s.
4. Teste a falha: `SEMMOTOR:OFF`, `LIGA`, `CAL:ON`, `DUTY:20`. Em 3 s ocorre SEM_ROTACAO (vermelho fixo, relé aberto). `REARMA` limpa. Teste também `EMERG` e `REARMA`.

## Calibração

Valores iniciais **provisórios** (marcados assim na interface): VEL 1 = 1500 rpm a 20 %, VEL 2 = 3000 rpm a 35 %.

1. **PPR.** Com tacômetro externo, leia a rpm real em um ponto estável. `PPR = (Hz × 60) / rpm_real`, arredondado. No banco S3, compare `STATUS` dos dois lados; com PPR=1 são esperadas aproximadamente 110 bordas/s a 6600 rpm. Grave o mesmo `PPR:x` no S3 e no DevKit. Nunca aumente `RPM_MAX` para corrigir divergência.
2. **Tabela ff() (rpm → duty).** Aba Calibração: **Entrar**, suba o duty em passos de 0,5 %, espere a rotação estabilizar e clique **Registrar ponto**. Faça de 4 a 8 pontos de baixa a alta rotação, depois **Gerar e salvar ff()** (o duty deve crescer com a rpm). `PONTO`, `FF:SALVA` e `FF:LIMPA` fazem o mesmo no console.
3. **VEL 1 e VEL 2.** Compare com o botão original da batedeira (tacômetro), leve o duty até a mesma rpm e use **Salvar como VEL 1/2**: grava duty e rpm atual.
4. **Corrente.** Confira `ADC_V_FUNDO` (3,3 V nominal; a atenuação de 12 dB é não linear nas pontas) e o ganho `SCT_GANHO_A_POR_V` com uma carga conhecida; ajuste o limite de sobrecorrente. A janela de RMS se ajusta sozinha à **taxa real do ADC**: o firmware conta as amostras do I2S entre timestamps de `esp_timer_get_time()` em janelas de 1 s e usa `N = round(adc_taxa_hz × 0,1)`, limitado entre 150 e 250 (nominal 200 a 2 kHz, 6 ciclos de 60 Hz). `adc_taxa_hz` e `N` aparecem em `STATS` e no painel; a taxa é a média das 4 últimas janelas, porque o DMA entrega blocos de 1024 amostras. Se `adc_taxa_hz` ficar longe de 2000 Hz (bruta longe de 20000), confira a configuração do I2S.
5. **Limites.** Duty máximo (60 %), rpm máxima (7000) e `DOSE_MS_MAX` conforme a bancada.

## Ajuste do PI com o ensaio de degrau

Os ganhos iniciais são **conservadores**: `Kp = 0,005 %/rpm`, `Ki = 0,010 %/(rpm·s)`.

**Por quê.** Para a malha 2 a planta é o filtro RC do cursor (τ ≈ 47 ms) em série com a leitura e a malha de fase da placa (malha 1, 8,33 ms) e com a inércia do motor: um sistema lento, de primeira ordem. A banda passante alvo é de **0,5 a 1 Hz** (ωc ≈ 3 a 6 rad/s), pelo menos 5× mais lenta que a malha interna.

1. Faça a calibração acima e ligue em modo LOCAL, OPERANDO, fora do modo calibração. Estabilize em uma rpm (ex.: `RPM:1500`).
2. Execute o **degrau** (campo "rpm final", ex.: 3000, ou `DEGRAU:3000`). O nó grava 1 s antes e 9 s depois, a 50 Hz. Baixe o CSV (`t_ms, rpm_alvo, rpm, duty_pct, i_rms_ma`).
3. Do CSV tire o ganho **K = Δrpm / Δduty** em regime (rpm/%) e a constante de tempo **τ**, o tempo até a rpm atingir 63 % do degrau (inclua o atraso). Para ver a planta pura, repita o ensaio com Ki = 0 e Kp = 0 (malha aberta pelo ff) ou compare com a resposta fechada.
4. Calcule `Kp = τ · ωc / K` e `Ki = Kp / τ`, com ωc entre 3 e 6 rad/s, e aplique. Comece pelo valor mais baixo de ωc.
5. Repita o degrau e confira: sobressinal < 10 %, acomodação em poucos segundos, sem oscilação e sem integrador saturado (o anti-windup usa a rampa de 10 %/s como saturação). Documente os CSVs antes e depois para a monografia.

O ff() faz o grosso do trabalho; o PI só corrige o erro residual. Com o motor parado o arranque é em malha aberta pelo ff() (ver design.md, seção 12).

## Para calibrar na bancada

PPR do sensor · tabela ff() · rpm e duty de VEL 1 e VEL 2 · Kp e Ki (ensaio de degrau) · `ADC_V_FUNDO`, ganho do SCT e limite de corrente · taxa real do I2S/ADC · `DOSE_MS_MAX` e vazão da bomba · números do determinismo (tabela acima) · tempo de ida e volta da UART com o S3 real.
