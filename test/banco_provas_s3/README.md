# Banco de provas: ESP32-S3 simulador do motor EKM30

Este firmware é o **S3-SIMULADOR-MOTOR**. Ele lê o cursor W, simula a planta do motor, calcula RPM e Hz e gera as bordas do sensor no CON1. O firmware `test/supervisor_s3` é o **S3-MASTER**: comanda o DevKit pela UART e lê os pirômetros MLX90614. Não ligue os dois S3 como mestres no mesmo enlace UART.

Firmware de teste. O S3 ocupa o lugar da placa Electrolux, no lado "vivo" (vermelho) da **Folha D** da placa de interface, e enxerga só o que a placa real enxergaria. Ele não controla motor e não é ligado à rede elétrica.

- Lê o **cursor W** (GPIO4). A posição do "botão" é W / C3+, de forma ratiométrica, como um potenciômetro.
- Simula a **energização pelo relé K1**: o GPIO7 lê o GPIO13 (D13) do DevKit, com **comando de K1 ativo em BAIXO (módulo de relés ativo em nível baixo)**: GPIO13 (D13) em LOW = relé fechado = placa energizada; HIGH (ou fio ausente, pull-up interno) = relé aberto. Simula também o boot da placa (300 ms) e a regra "o botão precisa estar no zero ao energizar", que a partida segura do DevKit precisa respeitar.
- Simula a **planta** de primeira ordem (`K` em rpm por % de posição, `TAU` em s) e gera o **OP do sensor no CON1** (GPIO6, push-pull, ALTO = pulso). O sinal chega ao GPIO27 do DevKit pelo Q3 e pelo U3, invertido.
- Opcional: lê o PWM direto do GPIO25 do DevKit (GPIO5), só para diagnóstico.
- A UART do simulador começa desligada. `UART:ON` permanece somente para teste isolado do enlace; na montagem com dois S3 deve permanecer OFF, pois o MASTER é o único mestre UART.

## Ligações (S3 DevKitC-1 → placa de interface, lado vermelho da Folha D)

O S3 **alimenta** o lado da placa e é a referência dele.

| S3 | Placa de interface (lado da batedeira) | Função |
|---|---|---|
| **3V3** | **C3+** = VR1 furo 1 = pino 4 (coletor) do U2 | alimentação do canal 1 (na placa real: 5,14 V) |
| **GND** | **C3−** = VR1 furo 3 = R21 e C1 | **referência do W. Sem isso o W flutua** |
| **GPIO4** (ADC) | **W** = VR1 furo 2 (cursor, nó do C1) | posição do botão |
| **3V3** | **+VCC do CON1** (R24 → anodo do U3) | alimentação do canal 2 |
| **GND** | **GND do CON1** (emissor do Q3) | referência do canal 2 |
| **GPIO6** | **OP do CON1** (→ R23 → base do Q3) | sinal do sensor do motor |
| **GPIO7** | **GPIO13 (D13) do DevKit** (comando do relé K1) | "placa energizada": nível BAIXO = relé fechado (comando ativo em BAIXO, módulo de relés ativo em nível baixo); nível ALTO = aberto (opcional: `REL:IGNORA`) |
| GPIO5 | GPIO25 do DevKit, direto | opcional, diagnóstico do PWM |
| GPIO17 / GPIO18 | GPIO16 / GPIO17 do DevKit | opcional, UART (modo REMOTO) |

Em resumo, C3− e GND do CON1 vão ao GND do S3, e C3+ e +VCC do CON1 vão ao 3V3 do S3.

**Isolação.** Com o GPIO7 ligado ao GPIO13 (D13) do DevKit (ou com os dois USB no mesmo PC), os GNDs do S3 e do DevKit ficam unidos e a barreira dos PC817 não é exercitada. Para a simulação isso é aceitável. **Com a placa EKM30 real, nunca ligue o GND do DevKit à placa.**

**Valores esperados com C3+ = 3,3 V** (W ≈ 0,953 × C3+ × duty):

| Duty do DevKit | W esperado | Posição | rpm de regime (K = 66) |
|---|---|---|---|
| 0 % | 0 V | 0 % | 0 |
| 20 % (VEL 1 provisória) | ≈ 0,63 V | ≈ 19 % | ≈ 1260 |
| 25 % | ≈ 0,79 V | ≈ 24 % | ≈ 1570 |
| 35 % (VEL 2 provisória) | ≈ 1,10 V | ≈ 33 % | ≈ 2200 |
| 50 % | ≈ 1,57 V | ≈ 48 % | ≈ 3140 |
| 60 % (duty máximo) | ≈ 1,89 V | ≈ 57 % | ≈ 3770 |

O W real pode ficar um pouco diferente: o RC (47 kΩ / 1 µF, com R21 de 10 kΩ) carrega e descarrega por caminhos diferentes. A malha PI do DevKit corrige a diferença.

**Relé K1 e GPIO13 (D13):** o módulo de 4 relés do DevKit é ativo em nível baixo. Relé **fechado** = GPIO13 (D13) em **LOW** (o DevKit só faz isso no LIGA, após a partida segura); relé **aberto** = GPIO13 (D13) em **HIGH** (estado de repouso, seguro, e também o nível lido pelo GPIO7 quando o fio está ausente).

## Comandos (serial USB, 115200, uma linha por comando)

O motor simulado segue o fato do manual de serviço: **6600 rpm máximos** (Rev. 01, jul/2024, p. 7). A frequência do sensor é calculada por `Hz = RPM × PPR / 60`, e `STATUS`/`STATS` mostram as `bordas/s` geradas. O `PPR` inicial é 1 apenas como valor **PROVISÓRIO**, porque o manual não informa o PPR real.

### Faixas do seletor

O banco usa uma tabela provisória de 13 faixas: faixa 0 parada e faixas 1 a 12 com RPM de `6600 × faixa / 12`. Abaixo de 5% da posição há zona morta; acima dela a posição escolhe a faixa mais próxima. A faixa 12 e o Pulse usam o teto de 6600 rpm. A planta interna é de primeira ordem com `TAU` configurável e a carga reduz a referência de RPM.

`CARGA:x` aceita 0 a 100%. A simulação aplica queda máxima de 30% na RPM e eleva a corrente por um fator máximo de 50%. A corrente é exibida como `[SIMULADO]` e segue:

`I_motor = V_motor / 7 ohm × (1 + 0,5 × carga/100)`

com `V_motor` variando provisoriamente de 20 a 40 V conforme a RPM. Esses valores são coerentes com o manual, mas continuam sujeitos à medição.

`SINAL:QUADRADO` mantém o OP digital atual. `SINAL:HALL2` usa PWM de aproximadamente 30% no repouso e 100% durante o pulso. Para reproduzir a hipótese HALL2 no condicionamento, deve haver RC/divisor no GPIO6 antes do Q3; sem esse filtro, a portadora PWM também será observada como bordas pelo DevKit.

| Comando | Efeito |
|---|---|
| `STATUS`, `STATS`, `CSV` | estado da placa simulada, W, posição, rpm; contadores; linha CSV |
| `K:x`, `TAU:x`, `PPR:x` | planta: rpm por % de posição, constante de tempo, pulsos por volta |
| `REL:AUTO` / `REL:IGNORA` | energização pelo GPIO7 / placa sempre energizada |
| `ZERO:ON` / `ZERO:OFF` | exige ou não o botão no zero ao energizar |
| `UART:ON` / `UART:OFF`, `RPM:x` | UART mestre (modo REMOTO do DevKit) e rpm alvo enviado no CMD |
| `FALHA:OP_TRAVA_BAIXO` | OP preso em alto: GPIO27 do DevKit preso em baixo, sem bordas |
| `FALHA:OP_ABERTO` | sensor solto: OP em baixo, sem pulsos |
| `FALHA:CMD_CRC_ERRADO`, `FALHA:CMD_SEM_ENVIO`, `FALHA:SEQ_REPETIDA` | falhas do enlace UART |
| `FALHA:LIMPA` | desfaz as falhas |
| `TESTE:CURSOR:x` | confere o W contra o duty x % do DevKit (tolerância 0,1 V) |
| `TESTE:CON1` | confere a frequência gerada (rpm × PPR / 60) |
| `TESTE:UART`, `TESTE:TUDO` | testes com PASS/FALHA |

## Roteiro de teste com o DevKit

Rode os comandos do DevKit pelo console (COM4) ou pelo painel em `http://192.168.4.1`.

1. **W em repouso.** Com o DevKit em DESLIGADO, `STATUS` no S3 deve mostrar W ≈ 0 V e estável. Se variar, falta o C3− no GND do S3 ou o GPIO4 não está no W.
2. **Teste sem motor no DevKit:** `SEMMOTOR:ON`, depois `LIGA`. O DevKit faz duty 0 por 1 s e fecha o relé. O S3 mostra `PLACA BOOT` e depois `OPERANDO`.
3. **Canal 1:** `CAL:ON`, `DUTY:25`. No S3, `TESTE:CURSOR:25` deve dar PASS. Repita com 50 e 60.
4. **Canal 2:** a rpm simulada sobe com τ = 1 s. O DevKit deve mostrar `rpm` ≈ a `rpm` do S3 e `rot_valida`. `TESTE:CON1` no S3.
5. **Malha fechada:** `CAL:OFF`, `SEMMOTOR:OFF` com a máquina desligada, `LIGA`, `NIVEL:1`. O PI do DevKit deve levar a rpm a 1500 (alvo provisório da VEL 1). O ff() sozinho daria cerca de 1260.
6. **Degrau:** na aba Calibração, degrau para 3000. Do CSV, confira K = 66 rpm por % de posição e τ = 1 s.
7. **Partida segura:** `ZERO:ON` (padrão). A sequência do DevKit (duty 0 → relé → 1,5 s) nunca deve gerar `travadas` no S3. Para ver a trava, use `REL:IGNORA` e mexa o duty antes, ou feche o relé manualmente com o duty alto.
8. **Falhas:**
   - `FALHA:OP_ABERTO` com o DevKit em `NIVEL:1` (duty acima de 10 %): em 3 s o DevKit vai a FALHA SEM_ROTACAO.
   - Sobre-rotação: `K:150` no S3 e, no DevKit, `CAL:ON` e `DUTY:60`. A rpm passa de 7000 (≈ 8600) e o DevKit vai a FALHA SOBRE_ROTACAO.
   - Ao fim: `FALHA:LIMPA` e `K:66` no S3, e `REARMA` no DevKit.

9. **PPR:** mantenha `PPR:1` no S3 e no DevKit como valor provisório. Compare `STATUS` dos dois lados em baixa rotação e a 6600 rpm: com PPR=1, a referência é `Hz`/bordas/s ≈ 110 no teto. Se houver divergência, aplique `PPR:x` nos dois lados. Não aumente o RPM máximo para contornar sobre-rotação; investigue PPR, ruído e GPIO27.

## Não cobre (pendente)

- Mapa real "posição do VR1 → velocidade" da placa Electrolux e a faixa "Pulse": as 13 faixas atuais ainda são PROVISÓRIAS.
- `PPR` real do sensor e tipo do sensor do CON1 (Hall ou bobina): o gerador é quadrado e ideal.
- A forma HALL2 ainda é uma aproximação por PWM+RC; o PPR real e os níveis do sensor precisam ser medidos.
- A corrente do motor no banco é informativa e SIMULADA; não substitui a medição do SCT real.
