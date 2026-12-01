# Investigação: "uart sem retorno cmd=0, tel=0 bytes_rx=1, descartados=1, CRC=0 (modo LOCAL"

## Resposta curta

A mensagem não é uma falha de comunicação nem um erro do firmware: é um **aviso cosmético do painel web** que aparece por construção no modo LOCAL sem supervisor. O painel (`data/app.js`, função `atualizaPainel`) considera "sem retorno" sempre que `u.cmd == 0` **ou** `u.tel == 0` (nenhum CMD válido recebido desde o boot). No modo LOCAL, com o UART2 ligado mas sem ESP32-S3 no outro lado, esses contadores são sempre 0, então a condição `semRetorno` é verdadeira **do boot em diante, para sempre**. O texto "(modo LOCAL: a UART não é usada para comandar)" que fecha a mensagem é o próprio painel admitindo que o aviso não se aplica. O byte solto (`bytes_rx=1, descartados=1`) é um único byte de ruído/glitch no GPIO16 (RX2), descartado corretamente pelo parser porque não é o cabeçalho `A5`. Não há eco nem espera de resposta: o nó é escravo, nunca pergunta nada pela UART.

**Causa provável:** condição de exibição do aviso no frontend não é condicionada ao modo; no LOCAL ela dispara sempre. Correção recomendada: exibir o aviso "sem retorno" apenas no modo REMOTO (ou apenas quando `bytes_rx > 0` em LOCAL, como aviso de ruído na linha).

---

## 1. Onde a mensagem é gerada

`data/app.js`, dentro do bloco "// Enlace UART: nunca esconde os demais diagnósticos, só acrescenta o aviso" (linhas ~222-240):

```js
var idade = u.idade_ms;
var semRetorno = !(u.cmd > 0) || !(u.tel > 0);
...
if (semRetorno) {
  mu.className = t.modo === 'REMOTO' ? 'msg-falha' : 'msg-aviso';
  mu.textContent = 'UART sem retorno: CMD=' + (u.cmd || 0) + ', TEL=' + (u.tel || 0) +
    ', bytes_rx=' + (u.bytes || 0) + ', descartados=' + (u.desc || 0) + ', CRC=' + (u.crc || 0) +
    (t.modo === 'REMOTO' ? '. Confira TX/RX cruzados...' : ' (modo LOCAL: a UART não é usada para comandar).');
}
```

Os dados vêm do JSON de telemetria montado em `src/web.cpp` (linhas ~171-189): `uart["cmd"] = u.cmd_ok` (CMD válidos), `uart["tel"] = u.tel_enviados` (TELs enviados), `uart["bytes"] = u.bytes_rx`, `uart["desc"] = u.bytes_descartados`, `uart["crc"] = u.crc_erro`. Os contadores vivem em `remoto.h` (`struct Contadores`) e são incrementados pela `tarefa_uart` (`src/enlace_uart.cpp`).

## 2. Significado dos campos no caso observado

| Campo | Valor | Significado |
|---|---|---|
| `cmd=0` | `cmd_ok` | Nenhum quadro CMD válido (CRC ok, seq nova) chegou na UART2 desde o boot. |
| `tel=0` | `tel_enviados` | Nenhum TEL foi enviado — **correto**: o TEL só existe como resposta a um CMD válido (`enlace_uart.cpp`, `responde()` é chamada só de `trata_cmd`). Sem mestre, não há TEL. |
| `bytes_rx=1` | `bytes_rx` | Um único byte bruto chegou no GPIO16 (RX2) em algum momento desde o boot. |
| `descartados=1` | `bytes_descartados` | Esse byte não era `0xA5` (sincronia) e o parser o jogou fora (`protocolo.cpp`, `Parser::alimenta`, estado 0: `else descartados_++`). |
| `CRC=0` | `crc_erro` | Nenhum quadro com CRC errado — coerente: nenhum quadro chegou. |

O byte único é compatível com: glitch de ruído/glitch na linha flutuante (o RX tem pull-up interno, `enlace_uart.cpp` linha 179, então ocioso em nível alto; um pulso negativo curto pode virar um byte 0x00), ESD, ou um byte espúrio de boot de outro equipamento se algo estiver ligado no GPIO16. Como parou em 1 e não cresce, é evento único, não baud errado (que gera `erros_uart` crescente) nem stream de lixo (que faria `bytes_rx` crescer).

## 3. Por que a UART roda no modo LOCAL

- `src/main.cpp` linha ~67: `enlace::iniciar()` é chamado incondicionalmente no setup (junto com `corrente::iniciar()` e `web::iniciar()`). A `tarefa_uart` (núcleo 0, `NUCLEO_COMUNICACAO`) passa a ler eventos da UART2 sempre, em qualquer modo.
- No modo LOCAL, o CMD do S3 é **ignorado**: em `src/seguranca.cpp` (linha ~648) a caixa de correio `remoto::ler()` só é consultada `if (par.modo_remoto)`. O prazo de comunicação (150 ms) é substituído pelo homem-morto da web (heartbeat 500 ms, prazo 2 s), conforme o README.
- O modo é persistido em NVS (`persist.cpp`, `NVS_MODO`, padrão `MODO_REMOTO_PADRAO = false` no `include/config.h` linha ~221) e pode ser trocado em runtime pela interface/console (`MODO`). Por isso o link fica sempre de pé: o operador pode mudar para REMOTO sem reboot.
- Ou seja: **não há "espera de resposta"** no LOCAL. A UART não bloqueia nada (leituras com timeout 0, `uart_read_bytes(PORTA, e.bloco, pedir, 0)`); a tarefa de controle (núcleo 1) nunca toca a UART. O único efeito do modo LOCAL é que nenhum CMD nunca é validado, logo `cmd=0` e `tel=0` — exatamente a condição que o painel chama de "sem retorno".

## 4. O modo LOCAL é relevante?

Sim, como contexto: a mensagem é **resíduo do diagnóstico do modo REMOTO**. O branch do `timeout` logo abaixo (`else if (timeout && t.modo === 'REMOTO')`) já é corretamente condicionado ao modo; o branch do `semRetorno` não é — ele dispara em qualquer modo, apenas degradando a cor/estilo para "aviso" no LOCAL. Ou seja: no LOCAL sem S3 conectado, o aviso aparece 100% das vezes, desde o boot, por design (um design questionável).

## 5. Como reproduzir/analisar

1. Boot do DevKit em modo LOCAL (padrão), nada conectado em GPIO16/17, abrir `http://192.168.4.1` → o aviso aparece com `cmd=0, tel=0, CRC=0`. `bytes_rx` normalmente fica 0; o `1` do caso do usuário foi o glitch único.
2. No console serial, `STATS` imprime `bytes_rx/descartados/erros_uart` (`src/console.cpp` linhas 88-92) — confirme que `bytes_rx` não cresce e `erros_uart = 0`.
3. Para o aviso sumir hoje: mudar para REMOTO com o banco de provas S3 mandando CMD (`tools/sim_mestre.py` ou `test/banco_provas_s3`), ou simplesmente ignorá-lo.
4. Para injetar um byte de ruído: encostar brevemente um fio no GPIO16 ou ligar/desligar algo na mesma alimentação; `bytes_rx` e `descartados` sobem juntos, `cmd/tel/CRC` continuam 0.

## 6. Conclusões e recomendações

**Causa provável:** condição `semRetorno = !(u.cmd > 0) || !(u.tel > 0)` no `data/app.js` não é condicionada ao modo; no LOCAL (sem supervisor, cenário do usuário) ela é sempre verdadeira. O byte extra é ruído único no GPIO16, descartado corretamente pelo parser. Não há defeito funcional no firmware: no LOCAL a UART não comanda nada e a tarefa de controle não depende dela.

**Correções recomendadas (nenhuma implementada — investigação read-only):**

1. **Frontend (correção principal, 1 linha):** em `data/app.js`, condicionar o aviso ao modo, como o branch do timeout já faz:
   ```js
   var semRetorno = t.modo === 'REMOTO' && (!(u.cmd > 0) || !(u.tel > 0));
   ```
   Alternativa mais rica: no LOCAL, só mostrar um aviso **informativo de ruído** se `u.bytes > 0` ("ruído na UART: N bytes descartados no GPIO16"), pois a linha deveria estar ociosa.

2. **Não desativar a UART no LOCAL.** O modo é trocável em runtime pela web/console sem reboot (`MODO`), e a tarefa_uart não custa nada no núcleo 0 (não bloqueia, timeout 0 nas leituras, watchdog alimentado por evento/timeout). Desligar o link exigiria reinicializar o driver ao trocar de modo, ganho zero. Manter como está é o caminho correto; o ajuste é na lógica de exibição do erro, não no firmware.

3. Se quiser reduzir o ruído na linha: o pull-up interno já existe; em bancada sem S3, deixar o GPIO16 desconectado é suficiente (1 byte desde o boot é ignorável).

**Como validar a correção (quando implementada):** `pio run -e esp32dev` compila; a mudança é em `data/app.js`, então basta carregar a LittleFS (`pio run -e esp32dev -t uploadfs`) e conferir no painel que o aviso não aparece em LOCAL e aparece em REMOTO sem supervisor. Testes nativos (`pio test -e native`, com `$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH`) não cobrem o frontend e continuam passando.

---

## Evidência (arquivos/símbolos citados)

- `data/app.js` — bloco do aviso `msg-uart` (~linhas 222-240); condição `semRetorno`.
- `src/web.cpp` — montagem do JSON `uart` (~linhas 171-189).
- `src/enlace_uart.cpp` — `tarefa_uart`, `le_e_processa` (timeout 0), `trata_cmd` → `responde` (TEL só após CMD), `iniciar` (pull-up RX, linhas 163-185).
- `src/main.cpp` — `enlace::iniciar()` chamado sempre (linha ~67).
- `src/seguranca.cpp` — `if (par.modo_remoto)` antes de consumir o CMD (linha ~648); troca de modo persistida (linha ~328).
- `src/persist.cpp` / `include/config.h` — `NVS_MODO`, `MODO_REMOTO_PADRAO = false`, `PIN_UART2_RX = 16`, `PIN_UART2_TX = 17`, `UART_BAUD = 921600`.
- `lib/logica/protocolo.cpp` — `Parser::alimenta`: byte fora de `A5 5A` incrementa `descartados_` (estados 0/1/2).
- `src/console.cpp` — `STATS UART bruto: bytes_rx/descartados/erros_uart`.
- `README.md` — tabela de diagnóstico do enlace UART (linhas ~252-261) e regra do modo LOCAL (homem-morto no lugar do prazo de comunicação).
