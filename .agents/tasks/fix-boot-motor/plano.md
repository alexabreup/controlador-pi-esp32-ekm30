# Plano: corrigir a falha de boot do nó do motor (EKM30) e fazer o controle respeitar os dados reais do motor

Repositório: `c:\Users\alxab\Documents\senai_6-sem_2026\print-6sem\print-6\controlador-pi-esp32-ekm30`
Baseline verificada hoje (antes de qualquer mudança): `pio test -e native` = 160/160 passando; `pio run -e esp32dev` SUCCESS; `pio run -e esp32dev_banco` SUCCESS. Compilador nativo: `$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH`.

O repositório NÃO é um repositório git ainda. A primeira tarefa cria o repositório (`git init` + commit da baseline) para que as demais possam commitar ao fim de cada tarefa, como o usuário pediu.

## Causa raiz da falha de boot (LED amarelo → desliga → rearme)

Sequência reproduzida por leitura do código-fonte (não foi possível testar fisicamente aqui; a correção é verificável em bancada):

1. O DevKit comanda o módulo de 4 relés por `PIN_RELE_K1 = 26` com `RELE_ATIVO_ALTO = false` (`include/config.h`): relé FECHADO = GPIO26 em nível BAIXO; relé ABERTO (estado seguro) = GPIO26 em nível ALTO.
2. O S3-SIMULADOR-MOTOR (`test/banco_provas_s3/src/main.cpp`, bloco 1 da `planta_tick`) decide "placa energizada" lendo o GPIO7 com `INPUT_PULLDOWN` e `energizada = gpio_get_level(PIN_RELE_IN)` — ou seja, considera nível ALTO = energizada.
3. Resultado invertido: com o relé ABERTO o S3 acha a placa energizada; no instante em que o DevKit fecha K1 (LIGA), o GPIO26 vai para BAIXO, o S3 entende DESENERGIZADA, zera a referência e para de gerar pulsos no OP do CON1.
4. No nó: LIGA → PARTINDO (LED amarelo fixo) → relé fecha → OPERANDO. Sem bordas no GPIO27, `controla_rpm` opera em malha aberta pelo ff() (20 % para 1500 rpm) e o duty sobe acima de 10 %. Com duty > 10 %, relé fechado e rpm = 0 por 3 s, `logica::sem_rotacao` dispara `FALHA_SEM_ROTACAO` → `entrar_em_falha`: duty 0, relé aberto, estado FALHA, LED vermelho, só sai por REARMA. É exatamente "led vai para amarelo, desliga e exige rearme".
5. Contribuinte secundário (env `esp32dev` puro): com `SIMULAR_SCT=0` e o GPIO34 flutuando no banco (não há sensor físico), o RMS pode passar de `I_MAX_PADRAO = 5 A` e disparar `FALHA_SOBRECORRENTE` também em FALHA. O banco de provas deve ser gravado com `pio run -e esp32dev_banco -t upload` (corrente simulada).

Correção: inverter o sentido no firmware do S3 (pull-up e nível BAIXO = energizada) e atualizar a documentação de ligações. Isso é a tarefa 1.

## Tarefas (ordem por dependência)

- [ ] 1. **Baseline e repositório.** `git init` no diretório do projeto, `git add` de tudo que o `.gitignore` não exclui e commit inicial "Baseline: no EKM30 antes do fix-boot-motor" (160 testes nativos e builds verificando antes). Sem mudança de código.
      Verificar: `git log --oneline -1` mostra o commit; `git status` limpo.

- [ ] 2. **Correção da inversão do relé no S3-SIMULADOR-MOTOR.** Em `test/banco_provas_s3/src/main.cpp`: trocar `pinMode(cfg::PIN_RELE_IN, INPUT_PULLDOWN)` por `INPUT_PULLUP` e a leitura para `energizada = (gpio_get_level(...) == 0)` (GPIO26 do DevKit BAIXO = K1 fechado = placa energizada; fio ausente = HIGH = desenergizada). Ajustar o texto de `STATUS` (GPIO7: FECHADO quando nível BAIXO). Atualizar `test/banco_provas_s3/README.md` (e o `.agents/tasks/relatorio-kiro-fidelizacao-ekm30.md` se citar a polaridade) com a regra "comando de K1 ativo em BAIXO". Commit.
      Arquivos: `test/banco_provas_s3/src/main.cpp`, `test/banco_provas_s3/README.md`.
      Verificar: `cd test\banco_provas_s3; pio run -e esp32s3` SUCCESS. Em bancada: com o DevKit desligado, `STATUS` no S3 mostra GPIO7 ABERTO; ao dar LIGA no painel, mostra FECHADO e a rpm simulada cresce.

- [ ] 3. **Mapeamento de 13 posições (12 velocidades + Pulse) como lógica pura.** Novo par `lib/logica/velocidades.{h,cpp}` (sem Arduino): `rpm_da_velocidade(v, rpm_max_motor, n_vel)` (v = 0 → 0; 1..12 → rpm_max_motor × v/12; 13 = PULSE → rpm_max_motor), `v_motor_da_velocidade(v, ...)` (20–40 V conforme a posição, interpolação linear: 0 V no zero, 20 V na velocidade 1, 40 V na 12/Pulse), `pulse_passo(...)` (Pulse momentâneo: ativo só com renovação a cada `PULSE_RENOVA_MS`; cai ao perder renovação, ao soltar ou após `PULSE_MAX_MS`; volta à posição 0). Testes Unity em `test/test_logica/test_velocidades.cpp` cobrindo: v=0, cada extremo, monotonicidade, 20/40 V, Pulse liga/desliga/expira/renova.
      Constantes em `include/config.h` (com unidade, marcando PROVISÓRIO o que depende de medição): `VELOCIDADES = 12`, `POSICAO_PULSE = 13`, `RPM_MOTOR_MAX = 6600.0f` (rpm, manual p. 7), `V_MOTOR_MIN_V = 20.0f`, `V_MOTOR_MAX_V = 40.0f`, `R_MOTOR_OHM = 7.0f` (±10 %), `PULSE_RENOVA_MS = 200`, `PULSE_MAX_MS = 5000`.
      Verificar: `pio test -e native` (160 + novos) tudo PASSED; `pio run -e esp32dev` SUCCESS.

- [ ] 4. **Integração do mapeamento no nó: níveis 1..12, Pulse e teto de rpm do motor.** `src/seguranca.{h,cpp}`: `NIVEL` aceita 0..12 e aplica `rpm_alvo = logica::rpm_da_velocidade(...)` (limitado a `RPM_MOTOR_MAX`, e não mais a 7000 genérico); novo `TipoCmd::PULSE` (momentâneo, renovação pela web/console; expira em `PULSE_MAX_MS`); `limita_rpm_alvo` limita a `min(par.rpm_max, RPM_MOTOR_MAX)`. `src/web.cpp`: validação do `nivel` até 12, comando `pulse` (a web renova a cada 200 ms enquanto pressionado). `src/console.cpp`: `NIVEL:0..12`, `PULSE:ON|OFF`. `include/config.h`: `NIVEL_MAX = 12`, `DUTY_MAX_PADRAO = 100.0f`, `DUTY_TETO_ABSOLUTO = 100.0f` (no banco a posição é duty/100: 6600 rpm exige 100 %; comentário avisando para recalibrar com o motor real). A tabela ff() padrão passa a ser gerada dos 13 pontos (rpm_i, duty_i = rpm_i/66) quando não houver tabela salva. Tests: `pio test -e native`; `pio run -e esp32dev` e `pio run -e esp32dev_banco` SUCCESS. Commit.

- [ ] 5. **Proteção térmica 10/20 min só acima do limiar.** `include/config.h`: `REGIME_DUTY_MINIMO_PCT = 30.0f` (%, ajustável: acima disso conta como carga pesada). `src/seguranca.cpp`: chamar `logica::regime_passo` com `motor_ligado = rele::fechado() && pwm_vr1::duty_atual() > REGIME_DUTY_MINIMO_PCT`. Teste Unity do regime já existe; acrescentar caso com duty abaixo do limiar não contando (o teste chama a função pura — passar o bool já cobre; se necessário, testar a regra pura nova `carga_pesada(duty, limiar)`).
      Verificar: `pio test -e native` PASSED; `pio run -e esp32dev` SUCCESS. Commit.

- [ ] 6. **S3 fiel: 13 faixas na planta, HALL2, CARGA:x e corrente coerente.** `test/banco_provas_s3`: (a) `include/config.h`: tabela PROVISÓRIA de 13 faixas (posição do botão 0..1 → faixa 0..12, pulse no topo) com limiar por faixa e rpm de cada faixa = 6600 × faixa/12; `R_MOTOR_SIM_OHM = 7.0f`; `V_MOTOR_SIM_MIN/MAX = 20/40 V`. (b) `src/main.cpp`: substituir a planta linear `ref = K × posição` pelo mapeamento por faixas com regulação interna de primeira ordem para o rpm da faixa (limite 6600 rpm); comando serial `CARGA:x` (0..100 %): perturbação de rpm (queda e recuperação com a mesma constante de tempo) e corrente simulada `I = V_motor / 7 Ω × (1 + 0,5 × carga/100)` exibida em STATUS/DAQ/CSV como `i_motor_sim_a` [SIMULADO]; comando `SINAL:QUADRADO|HALL2`: HALL2 gera dois níveis não nulos no OP (nível baixo ≈ 30 % do alto, via PWM+RC ou divisor, documentado) para reproduzir a hipótese A8 (Q3 sem borda → SEM_ROTACAO no nó). (c) README do banco atualizado (faixas, CARGA, SINAL, polaridade). No nó: `include/config.h` `SCT_SIM_A_POR_DUTY = 0.057f` (A/%: 100 % ≈ 40 V/7 Ω ≈ 5,7 A) e `I_MAX_PADRAO = 6.5f` (A; coerente com a simulação e R ≈ 7 Ω em 20–40 V; 750 W/127 V não se aplica ao motor).
      Verificar: `cd test\banco_provas_s3; pio run -e esp32s3` SUCCESS; `pio run -e esp32dev` e `pio run -e esp32dev_banco` SUCCESS; `pio test -e native` PASSED. Commit.

- [ ] 7. **Aviso "uart sem retorno" no painel (só REMOTO; ruído em LOCAL).** `data/app.js` (bloco do `msg-uart`, ~linha 596): o aviso de sem retorno já está condicionado a `t.modo === 'REMOTO'` — acrescentar o ramo do LOCAL: `else if (t.modo === 'LOCAL' && (u.bytes > 0))` mostra aviso informativo "Ruído na UART (GPIO16): N bytes descartados" (nível `notice-info`); nenhum aviso em LOCAL com `bytes = 0`. Repassar ao usuário que é preciso `pio run -e esp32dev -t uploadfs` (a placa ainda roda o app.js antigo, por isso a mensagem continuava). Commit.
      Verificar: `pio run -e esp32dev -t buildfs` SUCCESS; em bancada, após `uploadfs`, o painel em LOCAL não mostra "sem retorno" e mostra o aviso de ruído se `bytes_rx` crescer.

- [ ] 8. **Calibração de PPR e roteiro de conferência (sem elevar RPM_MAX).** Documentar no `README.md` e no README do banco o roteiro: (1) `PPR:1` no S3 e no DevKit (provisório); (2) LIGA em velocidade baixa; (3) conferir no S3 `STATUS` (rpm simulada, Hz, bordas/s) contra o `STATUS` do DevKit (RPM, hz, bordas/s); (4) com 6600 rpm e bordas/s ≈ 110, PPR = 1 confirmado; se divergirem, ajustar `PPR:x` dos DOIS lados; (5) `RPM_MAX` permanece 7000 — nunca elevar para "resolver" sobre-rotação; a causa esperada é PPR divergente ou ruído no GPIO27. Commit (documentação).

- [ ] 9. **Verificação final.** Rodar e registrar: `pio test -e native` (todos PASSED), `pio run -e esp32dev`, `pio run -e esp32dev_banco`, `pio run -e esp32dev_esptimer`, `pio run -e esp32dev -t buildfs`, `pio run` do banco e do supervisor (`test\banco_provas_s3`, `test\supervisor_s3`, env `esp32s3`). Atualizar `.kiro/specs/no-motor-ekm30/tasks.md` (novas tarefas marcadas) e o README principal (polaridade do relé no S3, 13 posições, proteção térmica com limiar, aviso UART, roteiro PPR). Commit final.

## Padrões a manter (regras do firmware)

- Núcleo 1 só controle; nada bloqueante; sem alocação dinâmica; sem impressão em controle/ISR; ISR em IRAM; volatile + seção crítica; constantes com unidade em `include/config.h`; lógica pura em `lib/logica/` com testes Unity; estado seguro em um ciclo; textos em português; não mexer em plataforma/core/bibliotecas; `pio run -e esp32dev` + `pio test -e native` ao fim de cada tarefa.

## Digest (arquivos x blocos)

| Arquivo | Bloco a mudar | Teste/cobertura |
|---|---|---|
| `test/banco_provas_s3/src/main.cpp` | `setup()` `pinMode(PIN_RELE_IN, INPUT_PULLDOWN)` → `INPUT_PULLUP`; `planta_tick` bloco 1 `energizada` (nível BAIXO); bloco 3 `ref` (faixas); `STATUS`/`DAQ`/`CSV` (CARGA, i_motor_sim, SINAL) | build `esp32s3`; conferência em bancada |
| `test/banco_provas_s3/include/config.h` | polaridade, tabela de faixas, `R_MOTOR_SIM_OHM`, `V_MOTOR_SIM_*`, `SINAL` padrão | build |
| `lib/logica/velocidades.{h,cpp}` (novo) | funções puras do mapeamento e do Pulse | `test/test_logica/test_velocidades.cpp` (novo) |
| `include/config.h` | `NIVEL_MAX`, `DUTY_MAX_PADRAO`, `DUTY_TETO_ABSOLUTO`, `RPM_MOTOR_MAX`, `V_MOTOR_*`, `R_MOTOR_OHM`, `PULSE_*`, `REGIME_DUTY_MINIMO_PCT`, `SCT_SIM_A_POR_DUTY`, `I_MAX_PADRAO` | compila nos 3 envs |
| `src/seguranca.cpp`/`.h` | `tratar_comando` NIVEL/PULSE; `limita_rpm_alvo`; chamada do `regime_passo`; `monta_ff` padrão de 13 pontos | native (via lib/logica) + build |
| `src/web.cpp` | validação `nivel` 0..12; mapa `pulse` | build |
| `src/console.cpp` | `NIVEL:0..12`, `PULSE:ON|OFF` | build |
| `data/app.js` | bloco `msg-uart` (~596-630): ramo LOCAL com ruído | `buildfs` + bancada |
| `README.md`, `test/banco_provas_s3/README.md` | polaridade do relé, roteiro PPR, uploadfs, faixas/CARGA/SINAL | leitura |
| `.kiro/specs/no-motor-ekm30/tasks.md` | tarefas novas marcadas | leitura |

Verificado hoje: `pio test -e native` 160/160; `pio run -e esp32dev` SUCCESS; `pio run -e esp32dev_banco` SUCCESS. Nada foi alterado no código até este plano.
