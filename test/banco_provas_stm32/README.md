# Simulador do motor EKM30 em STM32 Blue Pill (STM32F103C8T6)

Este firmware é o **STM32-SIMULADOR-MOTOR**. Replica o comportamento do `test/banco_provas_s3` (identidade `S3-SIMULADOR-MOTOR`) no Blue Pill: lê o cursor W do canal 1, simula a planta do motor limitada a 6600 rpm, gera os pulsos do sensor no OP do CON1 e detecta a energização comandada pelo relé K1. Como no simulador S3, o motor simulado respeita o manual de serviço: **6600 rpm máximos** (Rev. 01, jul/2024, p. 7), tensão de terminal de 20 a 40 V e resistência de 7 Ω.

Firmware de bancada. O Blue Pill ocupa o lugar da placa Electrolux no lado "vivo" (vermelho) da **Folha D** da placa de interface, enxergando só o que a placa real enxergaria. Não toca a rede elétrica e nunca deve ser ligado ao equipamento real energizado.

No Blue Pill a serial (USART1, 115200) é a **console própria do simulador**. A restrição "UART desligada" do S3 refere-se ao barramento do mestre (o supervisor S3): aqui esse barramento não existe, então os comandos `UART:ON/OFF` e `RPM:x` do S3 foram removidos, junto com os comandos de falha do enlace (`CMD_CRC_ERRADO`, `CMD_SEM_ENVIO`, `SEQ_REPETIDA`), que não têm sentido sem mestre.

## Decisões de implementação

- **Plataforma**: `ststm32@17.6.0`, framework **Arduino (STM32duino)**, sem bibliotecas externas. O Arduino foi escolhido pela paridade de API com o simulador S3 (mesmos comandos, mesma estrutura de código) e por dispensar setup de CubeMX; nenhum driver extra é necessário: o PWM e o tick de controle usam `HardwareTimer`, que já vem no core.
- **Gerador do OP por hardware**: o OP sai em **PA0 (TIM2_CH1)** por PWM de hardware, sem polling bloqueante. Pulso alto de 1 ms a `f = rpm × PPR / 60`; em períodos curtos o alto é 50 % do período. A ISR de overflow do TIM2 só incrementa o contador de pulsos (curta).
- **Tick de controle**: **TIM3** a 1 kHz em interrupção (planta de primeira ordem, lógica do relé, boot, trava de zero, janela de bordas/s). Sem impressão nem alocação na ISR.
- **Planta**: mantida idêntica à do S3 (primeira ordem, `TAU` configurável, faixas 0..12 com referência `6600 × faixa / 12`, zona morta de 5 %, carga reduzindo até 30 % da referência). A planta de 13 faixas + Pulse da R23.2 continua **pendência futura** para manter paridade.
- **PPR**: provisório **1**, configurável por `PPR:x` (1 a 64), como no S3.
- **Entrada da posição**: padrão **CURSOR** (analógico, PA1). O modo `PWM_INPUT:DIRETO` (duty medido no PB5) foi mantido para diagnóstico, medido por interrupção de borda com `micros()`.
- **Relé K1 (polaridade do commit 11044bb)**: PB0 com **pull-up** e lógica invertida: GPIO26 do DevKit em **BAIXO** = K1 fechado = placa energizada; **ALTO** ou fio ausente = K1 aberto = desenergizada (estado seguro). O DevKit comanda o relé pelo GPIO26 com `RELE_ATIVO_ALTO=false`.
- **Boot e regra do zero**: 300 ms de boot ao energizar; exige botão no zero ao energizar (liberável com `ZERO:OFF`), com destravamento após 200 ms no zero. Igual ao S3.
- Gravação por **ST-Link** (SWD: SWDIO = PA13, SWCLK = PA14).
- **Pinos no firmware**: o `include/config.h` usa os macros do core (`PA0`, `PA1`, `PB0`, `PB5`), não inteiros crus. Na variante `PILL_F103Cx` da placa `bluepill_f103c8`, os índices digitais não seguem a ordem 0/1/10/5 (PA0=D20, PA1=D21, PB0=D28, PB5=D4); os macros apontam sempre para o pino físico certo em qualquer API do core, e o `setMode` do `HardwareTimer` só aceita o OP em um pino do TIM2 (PA0 = TIM2_CH1) — com índice errado o core entra em `Error_Handler` no boot e a console nunca abre.
- **Atualização do TIM2 em marcha**: durante a rampa da planta (τ = 1 s) a frequência do OP muda a cada tick. PSC/ARR/CCR são escritos por **preload** (assumem no próximo evento de update, sem zera CNT), e a reconfiguração é quantizada (`OP_ATUALIZA_MS` = 20 ms e `OP_ATUALIZA_DELTA_HZ` = 0,25 Hz no `config.h`). O `refresh()` (que emite UG e zera o contador) só acontece ao partir do repouso. Sem isso, cada reconfiguração reinicia o contador e períodos ≥ 9 ms nunca fecham: o DevKit não veria a aceleração.

## Ligações (Blue Pill → placa de interface / DevKit, adaptadas do S3)

| Blue Pill | Equivalente no S3 | Liga a | Função |
|---|---|---|---|
| **3V3** | 3V3 | **C3+** = VR1 furo 1 = +VCC do CON1 | alimentação do lado da placa (na placa real: 5,14 V) |
| **GND** | GND | **C3−** = VR1 furo 3 = GND do CON1 | referência do W e do canal 2 |
| **PA1** (ADC) | GPIO4 | **W** = VR1 furo 2 (cursor) | posição do botão (W ≤ C3+ = 3,3 V, ligação direta; divisor opcional via `CURSOR_DIVISOR` no `include/config.h`) |
| **PA0** (TIM2_CH1) | GPIO6 | **OP do CON1** (→ R23 → base do Q3) → GPIO27 do DevKit | sinal do sensor do motor (ALTO = pulso) |
| **PB0** | GPIO7 | **GPIO26 do DevKit** (comando do relé K1) | K1 fechado = nível BAIXO (pull-up interno) |
| **PB5** | GPIO5 | GPIO25 do DevKit | opcional, PWM direto (`PWM_INPUT:DIRETO`) |
| **PA9 (USART1 TX)** / **PA10 (RX)** | — | adaptador USB-TTL 3,3 V | console do simulador (115200) |
| SWDIO/SWCLK | — | ST-Link | gravação |

Adaptações em relação à tabela do S3: GPIO6→GPIO27 (OP) passa a ser **PA0→OP do CON1**; GPIO7←GPIO26 (relé) passa a ser **PB0←GPIO26**; GPIO4←W passa a ser **PA1←W**; 3V3→C3+/+VCC e GND→C3−/GND são iguais. A conexão física ao DevKit continua pelo mesmo caminho do CON1 (Q3 + U3, sinal invertido: OP alto → GPIO27 baixo).

**Isolação.** Com o PB0 ligado ao GPIO26 do DevKit (ou os dois USB no mesmo PC), os GNDs do Blue Pill e do DevKit ficam unidos e a barreira dos PC817 não é exercitada. Para a simulação isso é aceitável. **Com a placa EKM30 real, nunca ligue o GND à placa.** E **nunca conecte nada ao equipamento real energizado**.

## Comandos (console serial, 115200, uma linha por comando)

| Comando | Efeito |
|---|---|
| `STATUS`, `STATS`, `CSV` | estado da placa simulada, W, posição, rpm, Hz, PPR, bordas/s; contadores; linha CSV |
| `TAU:x`, `PPR:x` | constante de tempo da planta (s); pulsos por volta (1 a 64, provisório 1) |
| `CARGA:x` | 0 a 100 % de carga na planta (queda de até 30 % de rpm, corrente simulada sobe) |
| `PWM_INPUT:CURSOR` / `PWM_INPUT:DIRETO` | posição pelo ADC do PA1 / pelo duty do PB5 |
| `REL:AUTO` / `REL:IGNORA` | energização pelo PB0 / placa sempre energizada |
| `ZERO:ON` / `ZERO:OFF` | exige ou não o botão no zero ao energizar |
| `DAQ`, `DAQ:ON`, `DAQ:OFF` | dados a 20 Hz (equivalentes SIMULADOS) |
| `FALHA:OP_TRAVA_BAIXO` | OP preso em alto: GPIO27 do DevKit preso em baixo, sem bordas |
| `FALHA:OP_ABERTO` | sensor solto: OP em baixo, sem pulsos |
| `FALHA:LIMPA` | desfaz as falhas |
| `TESTE:CURSOR[:duty]`, `TESTE:CON1`, `TESTE:TUDO` | testes com PASS/FALHA |
| `AJUDA` | lista os comandos |

A corrente exibida é `I = V_motor / 7 Ω × (1 + 0,5 × carga/100)` com `V_motor` de 20 a 40 V conforme o rpm, marcada `[SIMULADO]`, como no S3. O `STATUS` mostra identidade, RPM, Hz, PPR e bordas/s (janela de 1 s). Mensagens de boot identificam o firmware como simulador.

## Removido em relação ao S3 (e por quê)

- `UART:ON/OFF`, `RPM:x`, `K:x` e os testes de UART: não há mestre UART no Blue Pill (a serial é a console) e a referência vem das faixas do seletor, não do K.
- `SINAL:HALL2` e `FALHA:CMD_*`/`FALHA:SEQ_REPETIDA`: o HALL2 dependia de PWM+RC no GPIO6 do S3 e das falhas do enlace, ambos sem contraparte aqui. O OP é quadrado e ideal, como o padrão do S3.
- O gerador de pulsos por software de 250 µs do S3 virou PWM de hardware no TIM2 (mais preciso); a planta roda a 1 kHz em vez de 4 kHz, sem mudança de comportamento (τ = 1 s).

## Validação em bancada (checklist)

1. **Pulsos no OP ao energizar**: com o DevKit comandando o relé K1 e o cursor fora do zero, conferir no PA0 (ou no GPIO27 do DevKit, invertido) a presença dos pulsos durante toda a aceleração, não só no regime. O `TESTE:CON1` conta 1 s de pulsos e compara com `rpm × PPR / 60`; o `DAQ` a 20 Hz mostra `op_hz` e `bordas_s` ao longo da rampa. Durante o `TESTE:CON1` a console congela 1 s (`delay(1000)`): a planta continua correndo na ISR do TIM3, só a DAQ/STATUS param de sair.
2. **Polaridade do relé**: GPIO26 em BAIXO = STATUS mostra `PB0(rele)=FECHADO` e a placa `OPERANDO`; fio removido = `ABERTO` (pull-up) e placa parada.

## Não cobre (pendente, herdado do S3)

- Mapa real "posição do VR1 → velocidade" e a faixa "Pulse": as faixas atuais ainda são PROVISÓRIAS.
- PPR real e tipo do sensor do CON1: o gerador é quadrado e ideal, PPR provisório 1.
- A corrente do motor é SIMULADA e informativa; não substitui a medição do SCT real.

## Compilar

```
pio run -d test/banco_provas_stm32
```
