# Design: nó do motor EKM30 em tempo real determinístico

## 1. Ambiente verificado

Baseline antes das alterações: `pio run -e esp32dev` com SUCCESS, sem avisos, RAM 14,7 %, flash 72,4 %; `pio test -e native` com 25 testes passando.

Plataforma `espressif32@6.9.0`: **Arduino-ESP32 2.0.17 sobre ESP-IDF 4.4**. APIs escolhidas (verificadas nos headers do core):

| Função | API usada | Observação |
|---|---|---|
| Captura de período | `driver/mcpwm.h`: `mcpwm_gpio_init(MCPWM_CAP_0)` + `mcpwm_capture_enable_channel` com callback de ISR | A API antiga `mcpwm_capture_enable` é deprecated. O callback é `IRAM_ATTR`; o despachante interno do driver não é IRAM-safe (`CONFIG_MCPWM_ISR_IRAM_SAFE` não definido). Durante escrita em flash (NVS) uma borda pode ser perdida: o filtro mediana-3 absorve |
| ADC com DMA | `driver/i2s.h` em modo `I2S_MODE_ADC_BUILT_IN` + `i2s_set_adc_mode(ADC_UNIT_1, ADC1_CHANNEL_6)` | No ESP32 o ADC contínuo só existe via I2S0. O `adc_continuous` é do IDF 5 e não existe aqui. Amostragem bruta de 20 kHz com decimação por média de 10 para 2 kHz efetivos (o divisor do I2S não cobre bem taxas de 2 kHz) |
| Temporizador (padrão) | `driver/timer.h` (legado), grupo 0, timer 0, ISR com `ESP_INTR_FLAG_IRAM` alocada pela tarefa de controle no núcleo 1 | Ver seção 13 |
| Temporizador (opção `DISPARO_ESP_TIMER=1`) | `esp_timer_create` periódico, `ESP_TIMER_TASK` | `ESP_TIMER_ISR` não está habilitado no sdkconfig. O callback roda na tarefa do esp_timer (núcleo 0) e chama `xTaskNotifyGive` |
| Watchdog | `esp_task_wdt_add/reset` | Já em uso |

## 2. Tarefas

| Tarefa | Núcleo | Prioridade | Período | Prazo | Notas |
|---|---|---|---|---|---|
| `tarefa_controle` | 1 | `configMAX_PRIORITIES - 2` | 20 ms (esp_timer) | execução < 20 ms; atraso de início < 2 ms | PI, segurança, corrente, LEDs, estatísticas. Sem bloqueio |
| ISR do timer de hardware | 1 | interrupção (IRAM) | 20 ms | microssegundos | Só notifica a tarefa de controle (padrão) |
| esp_timer (IDF) | 0 | alta (IDF) | 20 ms | | Só com `DISPARO_ESP_TIMER=1`: notifica a tarefa de controle |
| `tarefa_uart` | 0 | 6 | por evento | TEL em até 2 ms após o CMD | Fila de eventos do driver UART |
| `tarefa_telemetria` | 0 | 1 | 50 ms | | Console serial, CSV, WebSocket a 4 Hz |
| AsyncTCP / Wi-Fi | 0 | IDF | | | Servidor assíncrono. `CONFIG_ASYNC_TCP_RUNNING_CORE=0` por build flag |
| ISR de captura | 1 (núcleo que registrou) | interrupção | por borda | microssegundos | IRAM |

A tarefa `loopTask` do Arduino é removida (`vTaskDelete`), como já era.

## 3. Módulos

```
lib/logica/logica.h/.cpp      já existente (rampa, falhas, regime, heartbeat...) + PI, ff, RMS, estatísticas
lib/logica/captura.h          buffer de períodos, rejeição de ruído, filtro mediana-3 + média-4 (inline, IRAM)
lib/logica/protocolo.h/.cpp   CRC-16, pack/unpack CMD e TEL, parser por byte
src/rotacao.*                 MCPWM captura (ISR) + leitura filtrada
src/corrente.*                I2S-ADC DMA, decimação e RMS
src/controle.*                esp_timer, tarefa de controle, estatísticas de determinismo
src/seguranca.*               máquina de estados, falhas, PI, modos, LEDs (chamada por controle)
src/enlace_uart.*             tarefa_uart e caixa de correio CMD/TEL
src/ensaio.*                  gravação do degrau de rpm (buffer estático de 500 amostras)
src/persist.*                 + Kp, Ki, rpm das velocidades, I máx, modo, tabela ff
src/web.*, src/console.*      núcleo 0
```

### Troca de dados entre núcleos (regra: nunca o controle espera a rede)

- Comandos locais (web/console) → fila FreeRTOS de 8 posições, lida com timeout 0 pelo controle.
- CMD do S3 → caixa de correio protegida por `portMUX` (escrita pela `tarefa_uart`, leitura pelo controle).
- Estado do controle → `Snapshot` copiado sob `portMUX` ao fim de cada ciclo; lido por UART, web e console.
- Rotação: ISR → estrutura `volatile` sob `portMUX`; controle copia (8 inteiros).
- Parâmetros: `persist::obter()` e os setters só tocam a cópia em RAM, sob `portMUX` (microssegundos, sem bloquear). A escrita na NVS não acontece no setter: ele marca o parâmetro como pendente e `persist::gravar_pendentes()` (chamada pela `tarefa_telemetria`, núcleo 0) é quem grava. O controle nunca escreve em flash nem usa mutex.

## 4. Rotação por captura (R2)

ISR (`IRAM_ATTR`): `ts = cap_value`; `captura.borda(ts)`. Em `borda`: se for a primeira borda ou a lacuna desde a última for maior que 500 ms (em ticks) reinicia a referência sem gerar período; senão `p = ts − anterior` (aritmética `uint32_t`, correta no estouro); se `p·10 < anterior_p·3` descarta (ruído) e **não** atualiza o timestamp de referência; senão grava `p` no buffer de 8. Guarda também `esp_timer_get_time()` da última borda e contadores de bordas brutas e rejeitadas. Sem ponto flutuante na ISR.

Filtro (tarefa de controle, ponto flutuante liberado): dos últimos períodos aceitos calcula-se a **mediana móvel de 3**; a saída é a **média das 4 últimas medianas** (usa os últimos 6 períodos). Interpretação do texto "mediana das 3 últimas e média das 4 seguintes": mediana-3 deslizante seguida de média-4. Com menos amostras, usa as disponíveis. `rpm = 60 / (T_s · PPR)`. Rotação válida = houve borda nos últimos 500 ms e ao menos 1 período no buffer.

Bordas por segundo: diferença do contador bruto a cada 50 ciclos (1 s).

## 5. Malha PI (R3)

Ts = 0,02 s. Unidades: erro em rpm, saída em % de duty, `Kp` em %/rpm, `Ki` em %/(rpm·s).

```
u_max_ef = min(duty_max, teto 95, duty_anterior + 10 %/s · Ts)    // a rampa entra como saturação
u_ff     = ff(rpm_alvo)
u_nsat   = u_ff + Kp·e + I
u        = clamp(u_nsat, 0, u_max_ef)
I_nova   = I + Ki·e·Ts
se u(I_nova) cabe em [0, u_max_ef]:                       I = I_nova
senão, se o erro tende a tirar a saída da saturação:     I = I_nova
senão, se a saída atual ainda cabe:                       I = valor que apenas satura a saída (clamping)
senão:                                                    I congelado
```
A rampa de 10 %/s entra como limite superior efetivo. O terceiro caso (clamping) evita um travamento que apareceu na simulação: com integração puramente condicional, o passo do integrador (Ki·e·Ts) pode ser maior que a folga da rampa (0,2 % por ciclo), o integrador congela e a rotação estaciona abaixo do alvo. Com o clamping o integrador acompanha a rampa sem acumular além do necessário (testes `test_malha_fechada_*`).

**ff()**: até 16 pontos (rpm, duty), ordenados por rpm crescente, interpolação linear. Abaixo do primeiro ponto interpola de (0 rpm, 0 %). Acima do último, mantém o duty do último ponto (o PI completa). Sem tabela salva, usa os pontos (rpm_v1, duty_v1) e (rpm_v2, duty_v2).

**Ganhos iniciais e raciocínio.** Do ponto de vista da malha 2, a planta é: filtro RC do cursor (τ ≈ 47 ms) + leitura e malha de fase da placa (malha 1, período de 8,33 ms, com filtragem interna desconhecida) + inércia do motor com a carga. Tudo isso se comporta como um sistema de primeira ordem lento, com ganho K em rpm/% (estimado em 100 rpm/% pelos padrões provisórios: 20 % ≈ 1500 rpm e 35 % ≈ 3000 rpm) e constante de tempo dominante provisória de 0,5 s (a medir no degrau). A banda passante alvo é de 0,5 a 1 Hz (ωc ≈ 3 a 6 rad/s), pelo menos 5× mais lenta que a malha interna (a de 8,33 ms e o RC, cuja banda é de cerca de 3,4 Hz).

Para PI com cancelamento de polo (Ti = τ): Kp = τ·ωc / K = 0,5 · 3 / 100 = 0,015 %/rpm e Ki = Kp / Ti = 0,03. Os padrões são **conservadores**, cerca de um terço disso, para operar seguro antes do ensaio:

- `Kp = 0,005 %/rpm`, `Ki = 0,010 %/(rpm·s)` (Ti = 0,5 s, ganho de malha ≈ 0,5).

Depois do ensaio de degrau: ajustar K e τ pelo CSV (K = Δrpm/Δduty em regime; τ = tempo até 63 %), e recalcular `Kp = τ·ωc/K`, `Ki = Kp/τ` com ωc entre 3 e 6 rad/s.

O feed-forward faz o grosso do trabalho; o PI só corrige o erro residual.

## 6. Corrente (R4)

I2S0 em modo ADC embutido, GPIO34 (ADC1_CH6), atenuação 11 dB, 12 bits, 20 kHz brutos, 16 bits por amostra (os 12 bits menos significativos são o dado). DMA: 8 buffers de 1024 amostras (≈ 410 ms de folga). A cada 5 ciclos (100 ms) o controle chama `corrente::processa()`: `i2s_read(..., ticks=0)` em blocos de um buffer estático (sem alocação), decima por média de 10, e fecha o RMS quando há 200 amostras a 2 kHz. O RMS retira a média da própria janela. `I = V_rms · 10 A/V`, com `V_rms = rms_contagens · 3,3 V / 4095`. Duas limitações para a bancada: atenuação de 11 dB não é linear nas pontas (a faixa útil aqui é ±1 V em torno de 1,65 V) e o ganho real depende do número de voltas. O número de amostras por segundo é publicado para conferir a taxa real do I2S.

## 7. Estatísticas de determinismo (R5)

A cada ciclo: `t_ini = esp_timer_get_time()`; `periodo = t_ini − t_ini_anterior`; `desvio = periodo − 20000` (o "jitter", com sinal); `atraso = t_ini − (t0 + k·20000)` (grade ideal derivada do início do timer); ao fim `exec = t_fim − t_ini`. Prazo perdido: `exec > 20000` ou `atraso > 2000`. Notificações acumuladas (`ulTaskNotifyTake` > 1) contam como ciclos perdidos. Janela de 10 s (500 ciclos): mínimo, médio e máximo do desvio, WCET e prazos perdidos; publica ao fechar a janela e também mantém os valores acumulados desde a última zerada. Histograma do desvio: 64 classes de 50 µs, de −1000 a +2200 µs (as pontas acumulam os extremos). Tudo em inteiros, no controle; a leitura pelos outros núcleos é por cópia sob `portMUX`.

`jitter_max_us` do TEL = máximo do |desvio| da última janela fechada; `wcet_us` = WCET da última janela (ambos saturam em 65535).

## 8. Protocolo UART (R6)

UART2, 921600 8N1, GPIO16 RX / GPIO17 TX. Little-endian. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, sem reflexão, xorout 0; vetor de teste `"123456789"` → `0x29B1`) sobre todos os bytes, exceto o próprio CRC, gravado little-endian ao fim.

**CMD (16 bytes, mestre → escravo)**

| Offset | Tam | Campo |
|---|---|---|
| 0 | 2 | `0xA5 0x5A` |
| 2 | 1 | tipo = `0x01` |
| 3 | 1 | seq (u8) |
| 4 | 4 | t_mestre_ms (u32) |
| 8 | 2 | rpm_alvo (u16) |
| 10 | 2 | dose_ms (u16): recebido e repassado ao snapshot; este nó não tem bomba |
| 12 | 1 | flags: bit0 relé, bit1 emergência, bit2 rearmar, bits 4-7 padrão de LED |
| 13 | 1 | reservado |
| 14 | 2 | crc16 |

Códigos de LED (bits 4-7 de flags): Tabela 11 da monografia, a mesma do S3 (o buzzer fica só no S3). Função pura ``logica::leds_do_codigo`` em ``lib/logica/padroes_led.cpp``, testada nos 16 códigos. "Alternado" é fase oposta entre dois LEDs.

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

O módulo ``leds`` conhece os padrões fixo, 0,2 Hz, 0,5 Hz, 1 Hz, 2 Hz, 4 Hz e os pares alternados de 1 Hz e 2 Hz (``logica::PadraoLed``, ids 0 a 10, enviados no campo ``leds`` do JSON). Falha ou emergência locais têm prioridade sobre o código do S3.

**TEL (28 bytes, escravo → mestre)** (era 24 bytes; o adendo acrescentou `bomba_ms_acum`)

| Offset | Tam | Campo |
|---|---|---|
| 0 | 2 | `0xA5 0x5A` |
| 2 | 1 | tipo = `0x81` |
| 3 | 1 | seq_eco (u8) |
| 4 | 4 | t_escravo_ms (u32) |
| 8 | 2 | rpm (u16) |
| 10 | 2 | duty_x10 (u16, 0,1 %) |
| 12 | 2 | i_rms_ma (u16): mA, saturado em `0xFFFE`. **`0xFFFF` é reservado: corrente inválida** (R17) |
| 14 | 1 | estado (u8): 0 DESLIGADO, 1 PARTINDO, 2 OPERANDO, 3 CALIBRACAO, 4 FALHA, 5 EMERGENCIA |
| 15 | 1 | falhas (bitmask): b0 sem rotação, b1 sobre-rotação, b2 sobrecorrente, b3 perda de comunicação, b4 prazo perdido, b5 regime (bloqueio ativo), b6 SCT inválido (informativo) |
| 16 | 2 | jitter_max_us (u16) |
| 18 | 2 | wcet_us (u16) |
| 20 | 2 | quadros_perdidos (u16): lacunas de seq nos CMD recebidos |
| 22 | 4 | bomba_ms_acum (u32): tempo REAL acumulado, em ms, com o MOSFET da bomba ligado; nunca zera até o reinício |
| 26 | 2 | crc16 |

Recepção: o driver gera eventos; `tarefa_uart` aguarda a fila de eventos (timeout de 100 ms só para alimentar o watchdog), lê os bytes e os entrega ao parser. O parser sincroniza no cabeçalho, conhece o tamanho pelo tipo, valida o CRC e entrega o quadro. Descarta e conta: CRC inválido, tipo ou tamanho desconhecido (ressincroniza), seq igual à anterior. Ao aceitar o CMD, publica na caixa de correio e transmite o TEL na hora (28 bytes a 921600 bps levam cerca de 0,3 ms). O tempo entre o fim do CMD (evento do driver) e o fim do `uart_write_bytes` é medido e publicado (máximo em µs).

Prazo de comunicação (modo REMOTO): `agora − ultimo_cmd_valido > 150 ms` → falha b3 no mesmo ciclo. O prazo só é armado depois do primeiro CMD válido.

**Saída de FALHA depois de perda de comunicação (e de qualquer falha em modo REMOTO).** O nó só sai de FALHA com a **borda de subida** do bit "rearmar" (bit 2 de flags) em um CMD válido novo: o CMD anterior precisa ter o bit em 0 e o atual em 1 (`rearmar_anterior` guarda o valor do CMD anterior). Se o S3 mantiver o bit em 1 durante a perda, o CMD que volta não rearma; é preciso levar o bit a 0 e depois a 1. Com o bit de emergência (bit 1) ligado, a borda não vale. Em modo REMOTO o `REARMA` local é recusado.

### 8.1 Bomba peristáltica (dose_ms) e `bomba_ms_acum`

- Hardware: GPIO33, MOSFET IRLZ44N, ativo alto, **desligada por padrão** (pino em nível baixo no início do `setup()`).
- `dose_ms` vale **uma vez**, e só para CMD válido com seq nova (a `tarefa_uart` já descarta seq repetida antes de publicar) com `dose_ms > 0`. A dose é limitada a `DOSE_MS_MAX` (clamp, contado como "dose limitada"; o S3 calcula a hidratação pelo tempo real acumulado, que reflete o clamp).
- Dose recebida com um pulso pendente ou em andamento é **ignorada** e contada como "dose rejeitada".
- Dose recebida com a bomba **não permitida** é negada e contada em separado ("dose negada"). **Permitida** = estado OPERANDO e relé fechado. "Sem falha" fica implícito: falha e emergência são estados próprios e saem de OPERANDO. A falha informativa "SCT inválido" não bloqueia a bomba (o S3 decide).
- O pulso é temporizado pela tarefa de controle, com resolução de 20 ms: liga no ciclo em que a dose é aceita e desliga no primeiro ciclo em que o tempo decorrido real é maior ou igual a `dose_ms`. O pulso real pode passar até um ciclo (20 ms) da dose pedida. Nunca há `delay()`.
- Estado seguro: `bomba::desliga_imediato()` é chamado em falha, emergência, desligamento e homem-morto, no mesmo ciclo. A bomba também é conferida a cada ciclo contra "permitido".
- **Tempo real:** o timestamp de `esp_timer_get_time()` é lido logo após o `digitalWrite(ALTO)` e logo antes do `digitalWrite(BAIXO)`. A diferença é somada em microssegundos (`uint64`) e exposta em ms (`bomba_ms_acum`, `uint32`). A soma em µs evita deriva por arredondamento. Um pulso abortado soma o tempo parcial.
- `bomba_ms_acum` só atualiza ao fim do pulso (o pulso em andamento ainda não está somado). Não é zerado por `STATS:ZERA` nem por nenhum comando: só o reinício do ESP32 o zera.
- Em modo LOCAL a dose só existe pelo comando de bancada `DOSE:ms` (console) / `dose` (web), com as mesmas regras.

### 8.2 Plausibilidade do SCT-013 (critério do PRINT 6)

A cada janela de RMS (200 amostras) calcula-se o nível DC (média das amostras, em V = média · 3,3 / 4095). Se `|DC − 1,65 V| > 0,5 V`, liga o bit 6 de `falhas` ("SCT inválido") enquanto a condição durar. O bit é **informativo**: não leva a FALHA, não abre o relé e não zera o duty. O S3 decide pelo estado FALHA. A atenuação de 12 dB do ADC é não linear: o limite de 0,5 V tem folga para isso, mas `ADC_V_FUNDO` deve ser conferido na bancada.

## 9. Máquina de estados e modos

Estados 0 a 5 como no TEL. `EMERGENCIA` é um estado próprio e travado. Transições de falha e emergência são possíveis de qualquer estado e executadas no ciclo em que a causa aparece: `pwm_vr1::zerar_imediato()` e `rele::abrir_imediato()`.

- **LOCAL** (padrão do `config.h`): comandos pela fila (web e console); homem-morto de 2 s quando o `LIGA` veio da web.
- **REMOTO**: o CMD define relé (bit0), `rpm_alvo`, emergência (bit1), rearme (bit2) e LEDs (bits 4-7). Comandos locais de velocidade e `LIGA` são recusados com aviso; `DESLIGA`, `EMERG` e consulta continuam valendo. Troca de modo só com a máquina DESLIGADA; o modo escolhido é gravado na NVS.
- **Regime:** o contador de 10 min de relé fechado desliga e bloqueia por 20 min (não é FALHA: sai sozinho). O bit b5 do TEL fica ligado durante o bloqueio.
- **Prazos perdidos:** 5 ciclos seguidos com prazo perdido, em PARTINDO/OPERANDO/CALIBRACAO → falha b4.
- **Sobrecorrente:** `I_rms > limite` em qualquer janela de 100 ms com relé fechado e corrente válida → falha b2.

LEDs: no modo LOCAL pela tabela do R7.7. No modo REMOTO, FALHA e EMERGENCIA mostram vermelho (fixo ou 4 Hz) e apagam os demais; fora delas seguem o pedido do S3.

## 10. Degrau de rpm e calibração do ff()

- `DEGRAU:x` (ou botão) só em OPERANDO com rotação válida: grava 50 amostras (1 s) antes do degrau, aplica `rpm_alvo = x` e continua até completar 500 amostras (10 s) a 50 Hz com `(t_ms, rpm_alvo, rpm, duty, i_rms)`. Ao fim restaura o alvo anterior. O CSV é servido em `GET /api/degrau.csv` quando pronto.
- **Pares de calibração:** em CALIBRACAO, `PONTO` registra `(duty_atual, rpm medida)` se a rotação for válida (até 16 pontos, em RAM). `FF:SALVA` ordena por rpm, valida (duty não decrescente, mínimo 2 pontos) e grava na NVS. `FF:LIMPA` descarta.
- `SALVA:V1` / `SALVA:V2` gravam, para a velocidade, o duty atual e a rpm medida (rotação válida exigida). Esses pares viram os alvos de rpm dos níveis 1 e 2.

## 11. Riscos e itens que dependem da bancada

- A taxa real do I2S-ADC e a linearidade do ADC precisam ser conferidas.
- PPR desconhecido: enquanto não for medido, rpm e as proteções de rpm são relativas.
- Ganhos do PI são provisórios até o ensaio de degrau.
- `esp_timer` roda no núcleo 0 e disputa a CPU com o Wi-Fi: o jitter do período inclui isso. Se o jitter medido for inaceitável, a alternativa é um timer de hardware com ISR no núcleo 1 (decisão a tomar com os números medidos).
- Escritas na NVS desabilitam o cache e podem atrasar a ISR de captura e o ADC DMA (o DMA não depende da CPU).

## 12. Decisões e desvios em relação ao texto original (para revisão)

1. **Arranque em malha aberta.** O texto pede "PI só com rotação válida; fora disso integrador zerado e duty = 0". Com o motor parado não há borda, a rotação é inválida e o duty ficaria em 0 para sempre. Em OPERANDO com alvo > 0 e rotação inválida o firmware aplica `ff(rpm_alvo)` com a rampa de 10 %/s, mantém o integrador zerado e liga o PI quando a rotação fica válida. A falha "sem rotação" (duty > 10 %, 3 s) protege se o motor não girar. Com o relé aberto ou alvo 0, o duty é 0, como pedido.
2. **Filtro de rpm.** "Mediana das 3 últimas e média das 4 seguintes" foi interpretado como mediana deslizante de 3 seguida de média das 4 últimas medianas.
3. **Despacho do timer (revisado na T18).** `ESP_TIMER_ISR` não está habilitado no sdkconfig do core 2.0.17: o `esp_timer` só entrega o callback na tarefa do esp_timer (núcleo 0), o que cruza núcleos e disputa a CPU com o Wi-Fi. O padrão passou a ser um timer de hardware do grupo 0 com a ISR no núcleo 1; o `esp_timer` ficou como opção de compilação (seção 13) para comparar o jitter.
4. **ISR de captura.** O callback e o código que ele chama estão em IRAM (conferido com `nm`), mas o despachante interno do driver MCPWM do IDF 4.4 não é IRAM-safe (`CONFIG_MCPWM_ISR_IRAM_SAFE` ausente). Escritas na NVS são feitas só fora do controle; mesmo assim uma borda pode ser perdida durante uma escrita em flash, e o filtro mediana-3 absorve.
5. **ADC.** I2S0 em modo ADC a 20 kHz com decimação por média de 10 para 2 kHz efetivos. A taxa real é publicada (`adc_sps`) para conferir na bancada.
6. **Regime** não é FALHA: desliga, bloqueia por 20 min e libera sozinho. O bit b5 do TEL fica ligado durante o bloqueio.
7. **Dose acima de `DOSE_MS_MAX`** é limitada (clamp), não rejeitada; o S3 calcula a hidratação pelo tempo real acumulado, que reflete o clamp.
8. **SCT inválido** é só informativo e não bloqueia a bomba (o S3 decide).
9. **`FF:LIMPA`** descarta os pontos registrados em RAM; não apaga a tabela já salva (salvar uma nova a substitui).
10. **Parâmetros na NVS** são gravados pela `tarefa_telemetria`, nunca pelo controle.
11. **Comando `DOSE:ms`** em modo LOCAL é um atalho de bancada (não previsto no texto) para testar a bomba sem o S3.

## 13. Núcleos: onde roda cada tarefa e cada ISR (T18)

Regra do ESP-IDF: **uma interrupção fica no núcleo que a alocou** (a tarefa que chama ``esp_intr_alloc`` ou o ``timer_isr_register``, ``uart_driver_install`` etc.). No Arduino-ESP32 o ``setup()`` roda no núcleo 1 (``CONFIG_ARDUINO_RUNNING_CORE 1``). Na versão anterior, portanto, as ISRs de captura, ADC e UART estavam no núcleo 1, junto do controle. Agora o ``setup()`` cria uma tarefa de inicialização fixada no núcleo 0 (``init_n0``) que instala esses periféricos, o Wi-Fi e a UART e depois se apaga.

| Item | Núcleo | Quem aloca / cria | Por quê |
|---|---|---|---|
| ISR do timer de hardware (grupo 0, 20 ms) | **1** | ``tarefa_controle`` (fixada no núcleo 1), ``timer_isr_register`` com ``ESP_INTR_FLAG_IRAM`` | A ISR só notifica a tarefa de controle, que está no mesmo núcleo: não há interrupção entre núcleos nem espera por trava. Em IRAM, para disparar mesmo durante escritas em flash |
| ``tarefa_controle`` | **1** | ``controle::iniciar`` | Núcleo exclusivo do controle. Prioridade ``configMAX_PRIORITIES - 2`` (23) |
| ISR de captura MCPWM (GPIO27) | 0 | ``init_n0`` | O timestamp vem do hardware (80 MHz), então a latência da ISR não altera o período medido. Fora do núcleo 1, ela não interrompe o controle |
| ISR do I2S/DMA (ADC da corrente) | 0 | ``init_n0`` | O DMA não depende da CPU; o controle só esvazia o buffer a cada 100 ms. A ISR de fim de buffer cai no núcleo 0 |
| ISR da UART2 | 0 | ``init_n0`` | A 921600 bps há uma interrupção a cada 16 bytes (cerca de 170 µs): não deve interromper o controle |
| Wi-Fi, LwIP, AsyncTCP | 0 | IDF e ``-DCONFIG_ASYNC_TCP_RUNNING_CORE=0`` | O IDF fixa o Wi-Fi no núcleo 0 |
| ``tarefa_uart``, ``tarefa_telemetria``, ``init_n0`` | 0 | ``enlace::iniciar``, ``main`` | Comunicação fora do controle |
| Tarefa do esp_timer | 0 | IDF | Só com ``DISPARO_ESP_TIMER=1``: o callback roda aqui e notifica o controle no núcleo 1 |
| Tick do FreeRTOS e tarefa ociosa | 0 e 1 | IDF | Inevitáveis; o ``loopTask`` do Arduino é apagado em ``loop()`` |

Efeito esperado no núcleo 1: só a ISR do timer, o tick, a ISR do FreeRTOS e a tarefa de controle. Escritas na flash ainda desabilitam o cache nos dois núcleos; a política da seção 14 evita escrever com o motor ligado.

**ISR do timer.** Em IRAM, só faz: limpar a interrupção, rearmar o alarme (``timer_group_clr_intr_status_in_isr`` e ``timer_group_enable_alarm_in_isr``, que ficam em IRAM), ``vTaskNotifyGiveFromISR`` e ``portYIELD_FROM_ISR``. O handle da tarefa fica em variável estática ``volatile`` escrita antes de iniciar o timer. Conferido com ``nm``: ``isr_timer`` em 0x40081498 e ``vTaskGenericNotifyGiveFromISR`` (a função real por trás de ``vTaskNotifyGiveFromISR``) em IRAM. O alarme vale ``logica::alarme_ticks(20000 us, 80 MHz, 80)`` = 20000 ticks de 1 µs, com auto-reload.

**Comparar o jitter das duas versões.** ``pio run -e esp32dev`` (timer de hardware) e ``pio run -e esp32dev_esptimer`` (``DISPARO_ESP_TIMER=1``). O disparo em uso aparece em ``STATS``, no JSON (``disparo``) e no painel. Mesmo procedimento do README para cada versão, com Wi-Fi e UART ativos.

## 14. Política de escrita na flash (T19)

- Escrever na NVS ou no LittleFS desabilita o cache de flash nos dois núcleos por alguns milissegundos e atrasa a tarefa de controle e as ISRs que não estão em IRAM. Por isso **nenhuma escrita acontece fora de DESLIGADO com o relé aberto**.
- Os setters de ``persist`` já só alteram a RAM e marcam pendências. Agora a gravação é liberada por ``seguranca::gravacao_liberada()`` (estado DESLIGADO e relé aberto), usando a regra pura ``logica::pode_gravar_flash`` e a fila ``logica::Pendencias``, testadas no PC.
- Pedidos feitos com o motor ligado valem na RAM na hora, ficam pendentes e são gravados sozinhos quando o estado voltar a DESLIGADO. A interface mostra "gravação pendente". Se o ESP32 reiniciar antes, o pedido se perde.
- FALHA e EMERGENCIA não liberam a gravação (a regra é "só em DESLIGADO"); ela é liberada depois do REARMA.
- ``salvar_wifi`` segue a mesma regra (já exigia máquina desligada). ``WiFi.persistent(false)`` evita que a biblioteca de Wi-Fi grave configuração na flash em operação.
- Leitura de arquivos do LittleFS (a interface) continua permitida. Os CSV (histograma, degrau) vêm de buffers em RAM.

## 15. Janela de RMS ajustada à taxa real do ADC (T20)

- A taxa real é medida em janelas de 1 s: amostras recebidas do DMA entre dois ``esp_timer_get_time()``. A taxa efetiva (depois da decimação por 10) é suavizada pela média das últimas 4 janelas, porque o DMA entrega blocos de 1024 amostras e a contagem em 1 s tem granularidade de até ±5 %. Publicada como ``adc_taxa_hz``.
- ``N = round(taxa_efetiva × 0,1)`` limitado a [150, 250] (``logica::amostras_por_janela``). Nominal: 2000 Hz → 200. N só muda no início de uma janela de RMS. Antes da primeira medição usa 200.
- O RMS e o nível DC do SCT passam a usar esse N.

## 16. Corrente vencida e build reprodutível (T22, T23)

- **Corrente vencida.** ``corrente::ler()`` calcula ``valida`` com ``logica::corrente_valida``: houve ao menos uma janela de RMS e a última fechou há **menos** de ``CORRENTE_VALIDADE_MS`` (300 ms, comparação estrita, segura contra o estouro de 32 bits do relógio em µs). Janelas nominais fecham a cada 100 ms; 300 ms tolera dois atrasos. O instante de fechamento é tirado com ``esp_timer_get_time()`` quando a janela fecha. A sobrecorrente (``logica::sobre_corrente_valida``) e o bit "SCT inválido" só valem com corrente válida. No TEL, corrente inválida vira ``i_rms_ma = 0xFFFF`` (``protocolo::i_rms_para_tel``); medidas válidas saturam em ``0xFFFE``.
- **Build.** As bibliotecas estão fixadas em ``mathieucarbou/ESPAsyncWebServer@3.6.0`` e ``mathieucarbou/AsyncTCP@3.3.2``. O ambiente ``esp32dev_esptimer`` herda ``${env:esp32dev.build_flags}``. Conferido em log ``-v`` dos dois ambientes: ``-std=gnu++17``, ``-Wall -Wextra`` e ``-DCONFIG_ASYNC_TCP_RUNNING_CORE=0`` em todas as compilações do projeto e das bibliotecas, e ``-DDISPARO_ESP_TIMER=1`` só no segundo. Atenção ao editar o ``platformio.ini`` pelo PowerShell: ``${env:...}`` dentro de aspas duplas é expandido como variável de ambiente (vazia), e a herança some sem aviso.