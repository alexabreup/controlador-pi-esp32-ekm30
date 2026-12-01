# Relatório de retomada — fidelização do nó EKM30

Data: 01/12/2026  
Projeto: `controlador-pi-esp32-ekm30`  
Escopo: prompt `prompt-fidelizacao-ekm30.md`, requisitos R18–R25 e tarefas T28–T38.

## 1. Resumo executivo

A retomada foi iniciada a partir do estado existente do projeto. A implementação concluída nesta sessão corresponde à T28, com as correções seguras A1–A4 do diagnóstico R22:

- o firmware padrão usa medição real do SCT;
- o ambiente separado `esp32dev_banco` mantém a corrente simulada;
- o GPIO27 usa pull-up interno além do pull-up externo obrigatório;
- o aviso de UART sem retorno aparece somente em REMOTO;
- o override de comandos locais em modo REMOTO fica visível no painel e no console;
- foi criado o comando `DEVOLVE_S3` para devolver o controle ao supervisor.

As tarefas T29–T38 ainda não foram implementadas. Portanto, o seletor de 12 velocidades, Pulse, modo POTENCIOMETRO, curva medida do canal 1, falha `SEM_ENERGIA`, protocolo estendido, banco fiel e demais itens R18–R25 continuam pendentes.

## 2. Alterações realizadas

### 2.1 Arquivos de firmware

`src/seguranca.h`

- Adicionado `TipoCmd::DEVOLVE_S3`.
- Adicionado `Status::web_override_remoto` para telemetria.

`src/seguranca.cpp`

- Implementado o tratamento de `DEVOLVE_S3`.
- O comando só remove o override quando o sistema está em REMOTO.
- Em LOCAL, o comando gera o aviso informativo correspondente.
- O estado do override passou a ser publicado no snapshot de telemetria.

`src/web.cpp`

- O JSON inclui `web_override_remoto`.
- A API aceita o comando web `devolve_s3`.

`src/console.cpp`

- Adicionado o comando de console `DEVOLVE_S3`.
- O comando `STATUS` informa quando comandos locais estão ignorando CMDs do S3.

`include/config.h`

- Removida a declaração duplicada de `SCT_GANHO_A_POR_V`.
- Mantido o valor derivado do modelo provisório `SCT_CORRENTE_NOMINAL_A / SCT_SAIDA_NOMINAL_V`.

### 2.2 Interface web

`data/app.js`

- A condição de “UART sem retorno” agora exige `t.modo === 'REMOTO'`.
- Em REMOTO com override ativo, o painel mostra:

  `Comando local ativo: CMDs do S3 ignorados.`

- O painel acrescenta o botão `Devolver controle ao S3`.

`data/index.html`

- A faixa de corrente simulada foi tornada permanente e explícita:

  `CORRENTE SIMULADA: sem proteção de sobrecorrente; não ligar o motor real.`

### 2.3 Especificação

`.kiro/specs/no-motor-ekm30/tasks.md`

- T28 foi marcada como concluída.
- T29–T38 foram acrescentadas como tarefas pendentes.

## 3. Estado por tarefa

| Tarefa | Estado | Resultado |
|---|---|---|
| T28 | Concluída | Correções A1–A4, aviso de corrente simulada, override visível e `DEVOLVE_S3`. |
| T29 | Pendente | Lógica pura do seletor, curva, Pulse, SEM_ENERGIA e patamares. |
| T30 | Pendente | Constantes provisórias e persistência NVS. |
| T31 | Pendente | Integração de modos, níveis, Pulse, interruptor e falhas. |
| T32 | Pendente | Varredura do seletor e curva do canal 1. |
| T33 | Pendente | JSON, rotas e comandos completos. |
| T34 | Pendente | Interface visual completa. |
| T35 | Pendente | Protocolo CMD/TEL e supervisor. |
| T36 | Pendente | Banco de provas fiel à placa original. |
| T37 | Pendente | Design, dimensionamento e roteiro de bancada. |
| T38 | Pendente | Verificação final e inventário de provisórios. |

## 4. Testes executados

Foi usado o compilador nativo com:

```powershell
$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH
```

Resultados efetivamente observados:

| Verificação | Resultado |
|---|---|
| `pio run -e esp32dev` | SUCCESS |
| `pio run -e esp32dev_esptimer` | SUCCESS |
| `pio run -e esp32dev_banco` | SUCCESS |
| `pio test -e native` | 160/160 testes passaram |
| `node --check data/app.js` | SUCCESS |

O primeiro build revelou uma duplicidade preexistente de `SCT_GANHO_A_POR_V`; ela foi corrigida e os builds foram executados novamente com sucesso.

Não foram executados nesta sessão:

- build do supervisor S3;
- testes de integração com placa física;
- ensaio com batedeira real;
- medição do CN1, Q3, U3, GPIO27, cursor do VR1 ou tacômetro;
- `pio run -t buildfs` após a alteração da interface;
- testes específicos do novo botão web em navegador real.

## 5. Requisitos atendidos nesta retomada

### R22.1 — corrente simulada separada

Atendido parcialmente no código existente e validado nesta sessão:

- `esp32dev` usa `SIMULAR_SCT_BANCO=0` por padrão;
- `esp32dev_banco` usa `SIMULAR_SCT_BANCO=1`;
- o painel identifica explicitamente a corrente simulada;
- os três ambientes compilam.

Ainda falta validar o campo correspondente no TEL e no supervisor S3, conforme previsto na continuação de T35.

### R22.2 — pull-up do GPIO27

Atendido. `rotacao::iniciar()` configura `INPUT_PULLUP`. O resistor externo de 10 kΩ continua obrigatório e documentado.

### R22.3 — aviso de UART

Atendido no frontend. Em LOCAL, a ausência de CMD/TEL não é apresentada como “UART sem retorno”. Em REMOTO, o diagnóstico continua sendo apresentado.

### R22.4 — override remoto

Atendido no firmware, JSON, console e painel:

- comandos locais de atuação em REMOTO ativam o override;
- o estado fica visível em `web_override_remoto`;
- `STATUS` informa o override;
- `DEVOLVE_S3` e `devolve_s3` removem o override.

## 6. Valores provisórios que continuam pendentes

Os valores abaixo não foram inventados nem considerados calibrados. Eles devem permanecer identificados como provisórios até medição na batedeira real ou no banco fiel.

| Parâmetro | Estado atual | Procedimento de validação |
|---|---|---|
| Número real de detentes | Não confirmado | Contar as posições mecânicas do knob e registrar a posição do Pulse. |
| Posição e comportamento do Pulse | Não confirmado | Identificar se é momentâneo, antes do 1 ou depois do 7; testar com continuidade e observação do comando. |
| Duty/tensão do cursor | Modelo linear provisório | Medir a tensão no cursor do VR1 em todas as posições e registrar `VCUR`. |
| RPM por posição | Não calibrado | Usar tacômetro em cada posição do botão real. |
| PPR do sensor | Não confirmado | Medir Hz e RPM e calcular `PPR = Hz × 60 / RPM`. |
| Forma de onda do sensor CN1 | Não confirmada | Medir pinos 1, 2 e 3 com isolamento adequado; nunca aterrar osciloscópio na placa viva. |
| Limiares da entrada Q3/GPIO27 | Não confirmados | Medir simultaneamente sensor, base do Q3 e GPIO27. |
| `I_MOTOR_MIN_A` | Pendente | Medir corrente real com relé fechado, motor energizado e interruptor aberto/fechado em condições controladas. |
| `PULSE_MAX_MS` | Provisório | Definir por ensaio seguro e confirmar o comportamento do Pulse da batedeira. |
| Constantes da planta do banco | Provisórias | Medir a curva cursor → faixa → RPM e ajustar τ, limiares e perturbação de carga. |
| Curva do PC817/U2 | Não medida | Medir duty → tensão efetiva do cursor, incluindo o efeito de `t_off` do PC817. |

## 7. Roteiro de medição necessário

Antes de conectar instrumentos à placa viva:

1. Confirmar continuidade do microrruptor com o cabeçote abaixado e levantado.
2. Medir CN1 nos pinos 1, 2 e 3 com transformador isolador ou ponta diferencial.
3. Nunca conectar o terra de um osciloscópio comum diretamente à placa viva.
4. Girar o motor manualmente e, quando seguro, energizar para obter forma de onda, níveis e PPR.
5. Medir simultaneamente a base do Q3 e o GPIO27.
6. Medir a tensão no cursor do VR1 original em todas as posições do botão.
7. Medir RPM com tacômetro em cada posição.
8. Determinar o local e o comportamento do Pulse.
9. Só depois calibrar a tabela do seletor e os limites de acessório.

## 8. Divergências entre spec e código

1. A spec exige T28–T38, mas somente T28 foi implementada nesta retomada. As demais foram registradas como pendentes.
2. A spec prevê aviso de corrente simulada também no TEL. Nesta etapa foi ajustada a indicação no painel; a extensão do TEL/S3 permanece para T35.
3. A spec pede commits por tarefa. O diretório do projeto não contém `.git`; por isso nenhum commit foi criado e não houve reescrita de histórico.
4. A spec pede build do banco e supervisor ao alterar esses componentes. O banco do nó foi compilado; o supervisor S3 não foi alterado nesta etapa e não foi compilado.

## 9. Próxima sequência recomendada

1. Implementar T29 inteiramente em `lib/logica`, com testes Unity antes da integração.
2. Implementar T30 e revisar a política de flash R13 para todas as tabelas novas.
3. Integrar T31 em `seguranca`, mantendo o estado seguro em um ciclo.
4. Expor T32/T33 no firmware e só então construir a interface T34.
5. Atualizar CMD/TEL e os golden frames em T35.
6. Adaptar o banco S3 em T36.
7. Atualizar design e README em T37.
8. Executar T38 com todos os builds, testes, `buildfs` e inventário final.

## 10. Perguntas abertas para aprovação do usuário

- O hardware de detecção isolada após o microrruptor, descrito em R21.4, está aprovado apenas como proposta documental ou deve ser detalhado para uma placa futura?
- Qual é a posição real do Pulse no botão da batedeira?
- O Pulse é momentâneo e deve ser reproduzido exclusivamente enquanto o botão web/UART estiver ativo?
- O usuário possui osciloscópio com ponta diferencial ou transformador isolador para as medições da placa viva?
- O repositório Git foi movido, ou deve ser inicializado/restaurado antes dos commits por tarefa?

## 11. Conclusão

A T28 foi concluída, compilada nos ambientes relevantes e acompanhada de 160 testes nativos aprovados. O projeto está pronto para iniciar a T29, mas ainda não deve ser considerado uma reprodução fiel da batedeira EKM30: os dados elétricos e mecânicos principais continuam provisórios e as funcionalidades R18–R25 restantes ainda precisam ser implementadas e validadas em bancada.

## 12. Atualização posterior — arquitetura com dois ESP32-S3

Foi definida e registrada a separação dos dois S3:

| Identidade | Firmware | Função | UART com o DevKit | Sensores/saídas |
|---|---|---|---|---|
| `S3-SIMULADOR-MOTOR` | `test/banco_provas_s3` | Simula a placa/motor, calcula RPM e Hz e gera o sensor CON1 | Desligada por padrão; somente teste isolado | Cursor W, GPIO7 de energização, GPIO6 de pulsos |
| `S3-MASTER` | `test/supervisor_s3` | Supervisor do processo e mestre do nó | Único mestre UART oficial | Dois MLX90614, PI de água, estados e comandos |

O simulador foi ajustado para:

- limitar a RPM simulada a 6600 rpm, valor do motor indicado no manual de serviço, página 7;
- calcular a frequência por `Hz = RPM × PPR / 60`;
- exibir `bordas/s` geradas na última janela de um segundo;
- identificar-se no boot e no comando `STATUS` como `S3-SIMULADOR-MOTOR`;
- manter `UART:OFF` na montagem de dois S3, evitando dois mestres no mesmo enlace;
- manter `PPR=1` apenas como valor provisório, pois o manual não informa o PPR real.

Os dois firmwares S3 foram compilados com sucesso:

- `test/banco_provas_s3`: `pio run -e esp32s3` — SUCCESS;
- `test/supervisor_s3`: `pio run -e esp32s3` — SUCCESS.

Para o teste atual, o PPR do nó DevKit e o PPR do simulador devem ser iguais. Como ambos começam provisoriamente em 1, conferir no DevKit com `PPR:1` antes de ligar o modo REMOTO. Não elevar `RPM_MAX` para mascarar uma falha de PPR ou de ruído no GPIO27.
