# Relatório para retomada no Kiro IDE — arquitetura com dois ESP32-S3

Data: 01/12/2026  
Projeto: `controlador-pi-esp32-ekm30`  
Prompt de origem: `.agents/tasks/prompt-fidelizacao-ekm30.md`

## Objetivo desta etapa

Separar explicitamente os dois ESP32-S3 usados no ensaio:

1. `S3-SIMULADOR-MOTOR`: simula a placa da batedeira e o motor EKM30, gera a frequência do sensor de rotação e fornece RPM, Hz e bordas/s.
2. `S3-MASTER`: permanece como supervisor do sistema, único mestre UART do DevKit e leitor dos dois pirômetros infravermelhos MLX90614.

O S3 simulador não substitui o supervisor e não deve disputar o enlace UART com ele.

## Identidades e responsabilidades

### S3-SIMULADOR-MOTOR

Firmware: `test/banco_provas_s3`  
Placa: ESP32-S3 DevKitC-1  
Responsabilidades:

- ler o cursor W do canal 1;
- detectar a energização comandada pelo relé K1;
- aplicar a planta simulada do motor;
- limitar a rotação simulada a 6600 rpm;
- calcular a frequência do sensor pela fórmula:

  `Hz = RPM × PPR / 60`

- gerar pulsos no sinal OP do CON1;
- mostrar RPM simulada, Hz e `bordas/s`;
- manter a UART desligada por padrão na montagem com dois S3.

### S3-MASTER

Firmware: `test/supervisor_s3`  
Placa: ESP32-S3 DevKitC-1  
Responsabilidades:

- ser o único mestre da UART do DevKit;
- enviar CMDs ao nó do motor a cada 50 ms;
- receber e validar TEL;
- executar a lógica do supervisor;
- ler os dois MLX90614;
- executar o PI de água e a lógica paraconsistente;
- comandar estados, doses, ACK, LEDs e buzzer.

## Ligações de bancada

### S3-SIMULADOR-MOTOR ↔ DevKit do nó

| S3 simulador | DevKit do nó | Função |
|---|---|---|
| GPIO6 | GPIO27 | OP do sensor de rotação |
| GPIO7 | GPIO26 | leitura do comando do relé K1 |
| GND | GND | referência comum de bancada |
| GPIO4 | W do canal 1 | cursor do botão simulado |
| 3V3 | C3+ e +VCC do CON1 | alimentação lógica da simulação |
| GND | C3− e GND do CON1 | referência do cursor e CON1 |

Para testar a cadeia original da Folha D, o GPIO6 deve passar pelo caminho Q3/U3 conforme a topologia do banco. Para teste direto de diagnóstico, o README do banco documenta a ligação GPIO6 → GPIO27.

### S3-MASTER ↔ DevKit do nó

| S3 master | DevKit do nó | Função |
|---|---|---|
| GPIO17 TX | GPIO16 RX2 | CMD |
| GPIO18 RX | GPIO17 TX2 | TEL |
| GND | GND | referência comum do enlace UART |

Os dois S3 podem compartilhar o GND da bancada de testes. Essa montagem não deve ser usada para a placa EKM30 real energizada, porque a placa real é potencialmente ligada à rede.

### MLX90614 no S3-MASTER

O firmware existente do supervisor mantém:

- MLX1, massa: SDA/SCL nos GPIO8/GPIO9;
- MLX2, água: SDA/SCL nos GPIO15/GPIO16;
- pull-ups de 4,7 kΩ;
- UART oficial nos GPIO17/GPIO18.

## Alterações já realizadas

### `test/banco_provas_s3/include/config.h`

- Adicionado `cfg::IDENTIDADE = "S3-SIMULADOR-MOTOR"`.
- `PPR_PADRAO = 1` permanece explicitamente PROVISÓRIO, pois o manual não informa PPR.
- `RPM_MAX_SIMULADO` foi limitado a `6600 rpm`, conforme manual de serviço Rev. 01, página 7.

### `test/banco_provas_s3/src/main.cpp`

- Adicionada contagem de `g_bordas_s` na janela de 1 segundo.
- `STATUS` agora mostra identidade, RPM, Hz, PPR e bordas/s.
- `STATS` agora mostra pulsos acumulados e bordas/s.
- Mensagem de boot identifica o firmware como simulador e informa que o MASTER oficial é `supervisor_s3`.
- A fórmula existente do gerador permanece `f = rpm × PPR / 60`.

### `test/banco_provas_s3/README.md`

- Identifica o firmware como `S3-SIMULADOR-MOTOR`.
- Explica que `test/supervisor_s3` é o `S3-MASTER`.
- Proíbe a montagem dos dois S3 como mestres no mesmo enlace UART.
- Documenta o limite de 6600 rpm e a fórmula de Hz.
- Mantém `UART:ON` apenas para teste isolado; na montagem final de dois S3 deve permanecer `UART:OFF` no simulador.

## Resultados de compilação

Executado de fato:

```powershell
cd test\banco_provas_s3
pio run -e esp32s3
```

Resultado: `SUCCESS`.

Executado de fato:

```powershell
cd test\supervisor_s3
pio run -e esp32s3
```

Resultado: `SUCCESS`.

Ainda não foi executado upload físico para nenhuma porta COM nesta etapa.

## Procedimento de gravação

Gravar o simulador no primeiro S3:

```powershell
cd "C:\Users\alxab\Documents\senai_6-sem_2026\print-6sem\print-6\controlador-pi-esp32-ekm30\test\banco_provas_s3"
pio run -e esp32s3 -t upload --upload-port COM_SIMULADOR
pio device monitor -p COM_SIMULADOR -b 115200
```

Gravar o MASTER no segundo S3:

```powershell
cd "C:\Users\alxab\Documents\senai_6-sem_2026\print-6sem\print-6\controlador-pi-esp32-ekm30\test\supervisor_s3"
pio run -e esp32s3 -t upload --upload-port COM_MASTER
pio device monitor -p COM_MASTER -b 115200
```

Substituir `COM_SIMULADOR` e `COM_MASTER` pelas portas reais. Não é seguro presumir COM4/COM9 sem consultar `pio device list`.

## Sequência de teste

1. Gravar os dois S3 com firmwares diferentes.
2. Gravar o DevKit com o firmware do nó.
3. Manter `UART:OFF` no S3 simulador.
4. Configurar o simulador para `PPR:1`.
5. Configurar o DevKit para `PPR:1` somente como valor provisório de bancada.
6. Confirmar no simulador:

   ```text
   STATUS
   ```

   O texto deve conter `IDENTIDADE=S3-SIMULADOR-MOTOR`.

7. Com o cursor em zero, confirmar `rpm_simulada=0`, `OP=0 Hz` e `bordas/s=0`.
8. Colocar o DevKit em modo de teste seguro e aplicar uma posição baixa.
9. Confirmar no simulador que RPM, Hz e bordas/s crescem de forma coerente.
10. Confirmar no DevKit `STATUS`: RPM medida próxima da RPM simulada e `bordas/s` válido.
11. Só depois testar o S3-MASTER com `UART:ON` no MASTER, nunca no simulador.
12. Se houver `SOBRE_ROTACAO`, parar e conferir PPR antes de aumentar qualquer limite.

## Relação esperada entre grandezas

Com PPR provisório igual a 1:

| RPM | Hz | bordas/s |
|---:|---:|---:|
| 600 | 10 | aproximadamente 10 |
| 1500 | 25 | aproximadamente 25 |
| 3000 | 50 | aproximadamente 50 |
| 6600 | 110 | aproximadamente 110 |

Se o PPR real for diferente de 1, Hz e bordas/s devem ser multiplicados pelo PPR real, e o mesmo PPR deve ser aplicado no DevKit.

## Causa provável da falha anterior de sobre-rotação

A falha pode ocorrer se:

- o PPR persistido no DevKit não for igual ao PPR do simulador;
- o GPIO27 estiver recebendo ruído ou sinal do relé em vez do OP do sensor;
- os dois firmwares S3 estiverem confundidos ou ligados com UARTs concorrentes;
- o simulador estiver usando uma configuração antiga com limite de 12000 rpm;
- o caminho GPIO6/Q3/U3/GPIO27 estiver invertido ou mal conectado.

Não corrigir isso elevando `RPM_MAX`. Primeiro conferir `STATUS`, PPR, Hz e bordas/s.

## Pendências para o Kiro continuar

- Medir o PPR real do sensor da batedeira; o manual não informa esse valor.
- Implementar a forma de sinal `HALL2` prevista em R23.4.
- Substituir a planta linear por 12 faixas + Pulse conforme R23.2.
- Adicionar `CARGA:x` e a corrente simulada coerente com RPM/carga.
- Remover ou isolar completamente o modo UART opcional do simulador quando a arquitetura de dois S3 for considerada definitiva.
- Atualizar `test/supervisor_s3` para os campos novos do TEL quando T35 for implementada.
- Executar `pio test -e native`, builds do nó, build do banco e build do supervisor após cada tarefa integrada.
- Fazer teste físico somente com fonte e ligações de bancada seguras; não conectar GND do DevKit à placa EKM30 real energizada.

## Estado atual da spec

- T28: concluída e validada anteriormente.
- T36: parcialmente iniciada; a identidade dos dois S3 e a geração limitada a 6600 rpm foram atualizadas, mas o banco fiel R23 ainda não está completo.
- T29–T35 e T37–T38: permanecem pendentes conforme a spec.

## Conclusão para o Kiro

O papel dos dois ESP32-S3 está definido e documentado. O simulador do motor é `test/banco_provas_s3`; o supervisor/master com pirômetros é `test/supervisor_s3`. O simulador foi compilado com sucesso após as alterações e está pronto para gravação e teste de bancada. A calibração de PPR e a confirmação física do sinal GPIO6 → GPIO27 continuam obrigatórias antes de declarar a RPM medida como fiel ao motor real.
