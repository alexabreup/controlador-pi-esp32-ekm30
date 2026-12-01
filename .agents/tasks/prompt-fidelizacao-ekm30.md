# Prompt: fidelizar o nó EKM30 à batedeira real (Kiro IDE e Codex)

Projeto: `controlador-pi-esp32-ekm30` (ESP32 DevKit V1, nó do motor, PlatformIO, `espressif32@6.9.0`).
Leia antes de qualquer alteração: `README.md`, `.kiro/steering/regras-firmware.md`, `.kiro/specs/no-motor-ekm30/{requirements,design,tasks}.md`, `.agents/tasks/uart-sem-retorno-investigacao.md`, `test/banco_provas_s3/README.md`.

## Como usar este prompt

- **Kiro IDE (modo Spec):** primeiro atualize a spec existente `no-motor-ekm30`. Acrescente os requisitos R18 a R25 abaixo, em EARS, no `requirements.md`; a seção correspondente no `design.md`; e as tarefas T28 a T38 no `tasks.md`. **Pare e peça aprovação** antes de implementar. Depois execute uma tarefa por vez, seguindo o steering.
- **Codex:** se o `tasks.md` já tiver as tarefas T28 a T38, implemente-as em ordem. Se não tiver, crie-as a partir deste arquivo e implemente. Faça um commit por tarefa, com mensagem em português que cite o requisito (ex.: `T29: seletor de 12 posições em lib/logica (R18)`).
- **Os dois:** ao fim de cada tarefa, rode `pio run -e esp32dev`, `pio run -e esp32dev_esptimer` e `pio test -e native` (compilador: `$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH`). Também compile o banco (`test/banco_provas_s3`) e o supervisor (`test/supervisor_s3`) quando forem alterados. Só marque `[x]` com tudo passando. **Se não houver compilador ou placa no ambiente, diga isso explicitamente; nunca afirme que um teste passou sem tê-lo rodado.**

## Regras invioláveis

1. Siga `.kiro/steering/regras-firmware.md` integralmente: núcleo 1 só controle; nada bloqueante em controle e em ISR; constantes com unidade em `include/config.h`; lógica pura em `lib/logica/` com testes Unity; estado seguro em no máximo um ciclo.
2. **Não invente dados da batedeira.** O que está na seção "Fatos do manual" pode ser usado citando a página. Todo o resto (tensões das posições, rpm por posição, PPR, local do Pulse, limiares) entra em `config.h` marcado como `PROVISÓRIO`, com flag `*_prov` no JSON e o selo "prov." na interface, até ser calibrado na bancada.
3. Não altere plataforma, core nem bibliotecas. Não altere o hardware da placa de interface (Folha D): mudanças de hardware entram só como **proposta documentada**, e o firmware precisa funcionar sem elas (entrada desabilitada por `constexpr bool`).
4. Compatibilidade do protocolo UART: um S3 antigo que manda o byte 13 = 0 tem que continuar funcionando exatamente como hoje.
5. Política de flash (R13) vale para todos os parâmetros novos.
6. Textos da interface e comentários em português. Sem emoji. Interface em HTML/CSS/JS puro, como hoje (`data/`).
7. Não mexa em `.pio/`, não reescreva histórico do git e não apague arquivos sem perguntar.

## Fatos do manual de serviço (Electrolux EKM30/EKM40/EKM41, Rev01, jul/2024)

| Fato | Página |
|---|---|
| 127 V (faixa 117 a 133 V), 60 Hz, 750 W; função "12 velocidades + pulse" | 4 |
| Diagrama: rede (marrom) → **interruptor** (microrruptor de alavanca, fios marrons) → ACN da placa de potência; azul → ACL. Motor 6600 rpm / 220 W entre M1 (branco) e M2 (preto). **Sensor de velocidade do motor: 2 fios brancos no CN1** | 7 |
| CN1 tem 3 pinos; os fios brancos estão nos pinos 1 e 2. Teste de diodo entre 1 e 2 ≈ 800 (mV), polarizado. **É componente semicondutor, não bobina.** O tipo (ex.: Hall de 2 fios) não é informado | 16, 17 |
| Tensão no motor (127 V): 20 a 40 V, variando com a velocidade (medida de multímetro em onda recortada pelo triac: referência relativa, não RMS verdadeiro). Resistência do motor ≈ 7 Ω | 15, 17 |
| Interruptor: continuidade só quando acionado | 15 |
| Nunca ligar sem a tigela travada e o cabeçote em posição de operação (o microrruptor provavelmente é acionado pelo cabeçote abaixado: **confirmar por continuidade**) | 6 |
| Velocidade controlada por botão rotativo (potenciômetro VR1 na placa de potência). Uso: gancho até 2, espátula até 4, fouet até 6. Com farinha, 60 s na velocidade 1 antes de subir. Desligar girando até "0" | 5, 6, 7 |
| Carga pesada: no máximo 10 min contínuos e 20 min de descanso (já implementado como "regime") | 3 |

Botão real (foto do usuário): ponteiro no knob; escala impressa com "1" a "7" e pontos intermediários entre as marcas (contar na peça). O número de detentes e a posição do Pulse (momentâneo? antes do 1? depois do 7?) **não estão confirmados**.

## Diagnóstico que motiva as mudanças

`SEM_ROTACAO` significa: relé fechado, duty > 10 % e nenhuma borda aceita no GPIO27 por mais de 500 ms, durante 3 s. PPR errado **não** causa essa falha; ele causaria `SOBRE_ROTACAO`. Achados:

- **A1 (segurança):** `SIMULAR_SCT_BANCO` vale 1 no build padrão. Com o motor real, a corrente é sintética (duty × 0,05 A, no máximo 3 A) e a sobrecorrente de 5 A nunca atua. Também esconde o melhor diagnóstico: corrente > 0 com rpm = 0 indica sensor mudo; corrente ≈ 0 indica motor sem energia.
- **A2:** o GPIO27 depende só do pull-up externo de 10 kΩ; `rotacao::iniciar()` não liga o interno.
- **A3:** `data/app.js:597` mostra "UART sem retorno" também em modo LOCAL (correção já descrita em `.agents/tasks/uart-sem-retorno-investigacao.md`, ainda não aplicada).
- **A4:** em REMOTO, qualquer comando da web ou do console liga `web_override_remoto` (`seguranca.cpp:208`) e o S3 passa a ser ignorado sem aviso visível.
- **A5:** o banco usa `ENTRADA_PWM_DIRETO_PADRAO = true` e o `tools/diag_fios.py` liga GPIO6 → GPIO27 direto. O banco nunca exercitou U2, RC do cursor, Q3 e U3. O README principal ("sem o PC817 U3") contradiz o `config.h` do banco ("pelo Q3 e pelo U3").
- **A6:** o banco tem planta linear (`K = 66 rpm/%`, `tau = 1 s`) e um gerador de pulsos limitado a cerca de 500 Hz (tick de 250 µs, pulso de 1 ms). A placa real tem 12 faixas + Pulse.
- **A7:** o canal 1 supõe `V_cursor = 4,9 V × duty`. O tempo de desligamento do PC817 a 1 kHz distorce o duty efetivo, de forma não linear e dependente da peça. A curva real duty → V_cursor precisa ser medida e usada.
- **A8 (hipótese de hardware, medir antes de mudar):** se o sensor for Hall de 2 fios em modo corrente, a tensão no CN1 oscila entre dois níveis **não nulos**. Se esses níveis estiverem os dois acima do limiar de base do Q3 (via R23), o Q3 conduz sempre e o GPIO27 não vê borda nenhuma, o que gera exatamente `SEM_ROTACAO`.
- **A9 (arquitetura):** a placa original lê o sensor do CN1 e controla o triac, então ela **já regula a rotação** da posição do botão. O PI do ESP32 roda em cascata com essa malha interna. O modo fiel à batedeira é reproduzir o **potenciômetro** (posição → tensão no cursor); o PI de rpm vira modo experimental.

## Requisitos novos (escrever em EARS na spec)

### R18. Seletor de velocidades (reprodução do botão)
- R18.1 O sistema SHALL ter uma tabela `SELETOR` com 14 posições: `0`, `1` a `12` e `P` (Pulse). Cada posição tem: rótulo exibido, marca impressa equivalente (1 a 7 ou ponto, para os limites de acessório), duty do canal 1, rpm de referência (só para o modo PI) e flag de provisório. Os padrões ficam em `config.h` (todos `PROVISÓRIO`). Os valores calibrados ficam na NVS.
- R18.2 `NIVEL_MAX` SHALL passar de 2 para 12. `NIVEL:n` (0 a 12) seleciona a posição. Os botões VEL 1 e VEL 2 atuais viram atalhos de posições configuráveis.
- R18.3 Pulse SHALL ser momentâneo: vale só enquanto o comando for mantido (web: botão pressionado, com renovação a cada 200 ms; UART: bit do CMD presente em cada quadro). Ao soltar, ao perder a renovação ou ao atingir `PULSE_MAX_MS` (PROVISÓRIO), volta à posição 0.
- R18.4 WHERE um acessório estiver selecionado na interface (gancho, espátula, fouet), o sistema SHALL recusar posições cuja marca impressa exceda o máximo do manual (2, 4 e 6), com aviso.
- R18.5 O sistema SHALL manter a regra "botão no zero ao energizar" (duty 0 antes de fechar o relé), e DESLIGAR SHALL passar pela posição 0 antes de abrir o relé.
- R18.6 (Opcional) Assistente "partida com farinha": 60 s na posição 1 antes da posição pedida, cancelável.

### R19. Modo de comando de velocidade
- R19.1 O sistema SHALL ter dois modos: `POTENCIOMETRO` (padrão), em que duty = duty da posição, o PI fica desligado e a rpm só é monitorada; e `PI_RPM`, que é o comportamento atual, com a rpm de referência da posição como alvo.
- R19.2 A troca de modo SHALL ser aceita só em DESLIGADO com relé aberto. `RPM:x` e `DEGRAU:x` continuam exigindo `PI_RPM`.
- R19.3 As proteções (sem rotação, sobre-rotação, sobrecorrente, regime, homem-morto, comunicação) SHALL valer nos dois modos.

### R20. Curva medida do canal 1
- R20.1 O sistema SHALL guardar uma tabela medida duty → V_cursor (2 a 16 pontos, NVS), registrada no modo calibração (`VCUR:x` registra a tensão lida no multímetro para o duty atual; `VCUR:SALVA`, `VCUR:LIMPA`).
- R20.2 Uma função pura em `lib/logica` SHALL interpolar nos dois sentidos (duty → V e V → duty), com validação de monotonicidade e testes. Sem tabela válida, o sistema SHALL usar o modelo linear atual e marcar "modelo linear (não medido)" na interface.
- R20.3 `PWM_FREQ_HZ` SHALL continuar em `config.h`. Documente no design o efeito do t_off do PC817 e proponha medir também a 250 Hz (o RC de 47 ms filtra bem), sem trocar o padrão sem medição.

### R21. Comandos elétricos e energia do motor
- R21.1 O painel SHALL mostrar a cadeia elétrica da batedeira como lâmpadas de estado: REDE/TOMADA (nó alimentado), INTERRUPTOR DO CABEÇOTE (fechado / aberto / "não monitorado"), RELÉ K1, MOTOR (corrente RMS válida acima de `I_MOTOR_MIN_A`), SENSOR (bordas/s) e SELETOR (posição atual).
- R21.2 Entrada opcional `PIN_INTERRUPTOR` (sugestão: GPIO32), habilitada por `constexpr bool INTERRUPTOR_MONITORADO = false`. Quando habilitada: LIGA SHALL ser recusado com o interruptor aberto ("Cabeçote/interruptor aberto"), e a abertura em operação SHALL zerar o duty e abrir o relé no mesmo ciclo, indo para DESLIGADO com aviso (não é FALHA). A detecção deve aceitar um sinal de 120 Hz vindo de um optoacoplador de entrada AC (presença = borda nos últimos 25 ms).
- R21.3 IF relé fechado, duty > `SEM_ROT_DUTY_MIN`, corrente **real e válida** abaixo de `I_MOTOR_MIN_A` (PROVISÓRIO) por `SEM_ROT_TEMPO_MS`, THEN o sistema SHALL registrar a falha nova **bit 7 `FALHA_SEM_ENERGIA`** ("motor sem energia: interruptor, relé, carvão ou placa") em vez de `SEM_ROTACAO`. Com corrente presente e sem pulsos, continua `SEM_ROTACAO`, com aviso "motor com corrente, sensor sem pulsos (CN1/Q3/U3/GPIO27)". Com corrente simulada, essa regra não é avaliada.
- R21.4 Proposta de hardware (só documentação, nada no firmware depende dela): detecção isolada de rede depois do microrruptor (optoacoplador com entrada AC, ou PC817 com diodo em antiparalelo e resistores de série dimensionados para 127 V, potência e tensão de trabalho adequadas, peças comuns em São Paulo). Inclua o dimensionamento no `design.md` e marque como "a aprovar pelo usuário".

### R22. Correções do diagnóstico
- R22.1 (A1) `env:esp32dev` SHALL compilar com `SIMULAR_SCT_BANCO=0` (medição real). Criar `env:esp32dev_banco` com `SIMULAR_SCT_BANCO=1`. Com corrente simulada, painel e console SHALL mostrar faixa permanente "CORRENTE SIMULADA: sem proteção de sobrecorrente, não ligar o motor real", e o TEL SHALL indicar isso (bit no byte reservado do TEL ou campo novo; documentar).
- R22.2 (A2) `rotacao::iniciar()` SHALL ligar o pull-up interno do GPIO27 (ajuda contra fio solto, não substitui o externo).
- R22.3 (A3) O aviso "UART sem retorno" SHALL aparecer só em REMOTO. Em LOCAL, bytes recebidos viram aviso informativo de ruído no GPIO16.
- R22.4 (A4) Com `web_override_remoto` ativo, painel e console SHALL mostrar "Comando local ativo: CMDs do S3 ignorados", com botão/comando para devolver o controle ao S3.
- R22.5 O painel SHALL mostrar, ao lado da falha, o diagnóstico provável a partir de corrente, bordas/s, relé e interruptor (tabela no design).

### R23. Banco de provas fiel (`test/banco_provas_s3`)
- R23.1 A entrada padrão SHALL ser o cursor W via U2 e RC (`ENTRADA_PWM_DIRETO_PADRAO = false`). O PWM direto fica só como diagnóstico. Corrigir README principal, README do banco e `tools/diag_fios.py` para uma única topologia documentada.
- R23.2 A planta SHALL simular a placa original: posição do cursor → faixa (12 faixas + P, limiares em tabela PROVISÓRIA no `config.h` do banco), zona morta abaixo da faixa 1, malha interna da placa regulando a rpm da faixa com constante de tempo configurável, limite de 6600 rpm (motor, p. 7) e perturbação de carga (`CARGA:x` em %, com queda e recuperação de rpm).
- R23.3 O gerador do sensor SHALL ser feito por periférico de hardware do S3 (LEDC, RMT ou MCPWM), alcançando pelo menos 6600 × 16 / 60 ≈ 1,8 kHz com erro < 1 %. Remover o limite de cerca de 500 Hz e atualizar o `TESTE:CON1`.
- R23.4 Formas de sinal selecionáveis (`SINAL:QUADRADO|HALL2`). `HALL2` gera dois níveis não nulos (ex.: GPIO + divisor resistivo ou PWM + RC, documentado) para reproduzir a hipótese A8 no Q3.
- R23.5 Simular o interruptor do cabeçote (`CABECOTE:ABERTO|FECHADO`) e a corrente do motor proporcional à rpm e à carga (saída analógica opcional para o condicionamento do SCT ou valor só informativo), coerentes com R21.

### R24. Interface
- R24.1 Na aba Comando, um seletor visual que reproduz o botão real: posição 0, marcas impressas 1 a 7 com os pontos intermediários e as 12 posições clicáveis. Cada posição mostra rótulo, duty, rpm medida e "prov." quando aplicável. Botão "PULSE" de manter pressionado.
- R24.2 Seletor de acessório (gancho/espátula/fouet/nenhum) com os limites do R18.4. Seletor de modo POTENCIOMETRO/PI_RPM (só em DESLIGADO).
- R24.3 Lâmpadas da cadeia elétrica (R21.1) e faixa de corrente simulada (R22.1).
- R24.4 Aba Calibração: varredura do seletor (R25.4), curva do canal 1 (R20) e edição/salvamento da tabela `SELETOR`.
- R24.5 O modo demo do `app.js` SHALL simular as 12 posições e o Pulse.

### R25. Console, protocolo e calibração
- R25.1 Console: `NIVEL:0..12`, `PULSE:ON|OFF`, `MODO_VEL:POT|PI`, `ACESSORIO:GANCHO|ESPATULA|FOUET|NENHUM`, `VCUR:x|SALVA|LIMPA`, `SELETOR:n:duty`, `SELETOR:SALVA`, `VARRE:ini,fim,passo,espera_ms`.
- R25.2 CMD: o byte 13 (hoje reservado) SHALL ser: bit 7 = "seletor válido"; bits 0-3 = posição (0 a 12, 13 = Pulse). Com bit 7 = 0 (S3 antigo), o comportamento é o atual (vale `rpm_alvo`). Atualizar `lib/logica/protocolo`, golden frames (`tools/gera_golden.py`, calculados em Python), testes, `tools/sim_mestre.py`, `test/supervisor_s3` e as tabelas do README.
- R25.3 TEL: publicar posição do seletor, modo de velocidade, estado do interruptor e corrente simulada, sem mudar o tamanho de 28 bytes, se couber em bits livres. Se não couber, versionar o quadro de forma explícita e justificar no design.
- R25.4 Varredura do seletor (ensaio novo, só em CALIBRACAO, com o motor real ou com o banco): subir o duty em passos, esperar a acomodação, gravar (duty, rpm, corrente) em CSV servido da RAM, e uma função pura SHALL detectar os patamares de rpm (as faixas da placa). O duty sugerido para cada posição é o **meio do patamar**, longe dos limiares. A interface mostra a proposta e o usuário confirma antes de salvar.

## Tarefas (acrescentar ao `tasks.md`)

- [ ] T28. Correções seguras A1 a A4 (R22.1 a R22.4): envs do SCT, pull-up do GPIO27, aviso de UART, aviso de override. Testes do que for lógica pura.
- [ ] T29. `lib/logica`: tabela do seletor (validação, nível → duty/rpm, limites por acessório), interpolação da curva do canal 1, lógica do Pulse momentâneo, regra SEM_ENERGIA × SEM_ROTACAO, detecção de patamares da varredura. Testes Unity para cada uma, incluindo casos de borda.
- [ ] T30. `config.h` e `persist`: constantes novas (PROVISÓRIAS), NVS, pendências da R13.
- [ ] T31. `seguranca`: modos POT/PI, níveis 0 a 12, Pulse, interruptor opcional, falha bit 7 e diagnóstico provável. Garantir estado seguro em um ciclo.
- [ ] T32. `ensaio`: varredura do seletor (CSV) e registro da curva do canal 1.
- [ ] T33. `web` (JSON, rotas) e `console`.
- [ ] T34. Interface: seletor visual, Pulse, acessório, modo, lâmpadas, calibração, demo.
- [ ] T35. Protocolo: byte 13 do CMD, bits do TEL, golden frames, testes, `sim_mestre.py`, `supervisor_s3`.
- [ ] T36. Banco fiel (R23) e alinhamento de README, README do banco e `diag_fios.py`.
- [ ] T37. Documentação: design (A7 a A9, dimensionamento do R21.4, tabela de diagnóstico provável) e README com o **roteiro de medição na batedeira real**: (1) continuidade do microrruptor com o cabeçote abaixado/levantado; (2) osciloscópio no CN1, pinos 1, 2 e 3, **com transformador isolador ou ponta diferencial, nunca o terra do osciloscópio na placa viva**, girando o motor a mão e energizado, para obter forma de onda, níveis e PPR; (3) base do Q3 e GPIO27 ao mesmo tempo; (4) tensão no cursor do VR1 original em cada posição do botão; (5) tacômetro em cada posição; (6) local e comportamento do Pulse.
- [ ] T38. Verificação final: build dos três envs do nó, banco e supervisor; `pio test -e native`; `pio run -t buildfs`; lista de tudo que ficou PROVISÓRIO e precisa de medição.

## Entrega esperada ao fim

1. Resumo por tarefa: arquivos alterados, requisito atendido, testes rodados de fato (com contagem) e o que não pôde ser rodado.
2. Tabela de valores PROVISÓRIOS que dependem de medição, com o procedimento de cada um (T37).
3. Qualquer ponto em que a spec e o código divergiram e a decisão tomada.
4. Perguntas abertas para o usuário (ex.: aprovação do hardware do R21.4, posição real do Pulse).
