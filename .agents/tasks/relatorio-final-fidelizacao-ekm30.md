# Relatório final — fidelização EKM30

Data: 2026-12-01
Projeto: `controlador-pi-esp32-ekm30`

## Resultado

Desenvolvimento FEAT-001 a FEAT-004 concluído e validado. O sistema permanece seguro para bancada: relé aberto e duty zero são alcançáveis em qualquer falha. Nenhum upload físico foi declarado, pois não foi identificada uma porta COM nesta execução.

## Entregas

- Relé K1 corrigido para módulo ativo-baixo: GPIO26 LOW fecha/energiza e HIGH abre; o simulador S3 lê GPIO7 com pull-up.
- Lógica pura com 13 posições: nível 0 parado, níveis 1–12, e Pulse momentâneo; alvo limitado a 6600 rpm, tensão interpolada de 20–40 V e feedforward provisório.
- Proteção térmica: 10 minutos acima do limiar configurado e 20 minutos de resfriamento; corrente simulada ajustada e limite coerente com 6,5 A.
- Banco S3 com faixas de RPM, `CARGA:x`, corrente simulada coerente, `SINAL:QUADRADO` e `SINAL:HALL2`, com documentação da hipótese RC/divisor.
- Painel: “UART sem retorno” somente em REMOTO; em LOCAL, bytes inválidos são aviso informativo de ruído e linha ociosa não gera alerta.
- README atualizado com `uploadfs`, polaridade K1, roteiro de PPR nos dois lados e proibição de elevar `RPM_MAX` para mascarar sobre-rotação.

## Verificação

Todos passaram:

- `pio test -e native`: 176/176
- `pio run -e esp32dev`
- `pio run -e esp32dev_banco`
- `pio run -e esp32dev_esptimer`
- `pio run -e esp32dev -t buildfs`
- `test/banco_provas_s3`: `pio run -e esp32s3`
- `test/supervisor_s3`: `pio run -e esp32s3`
- `node --check data/app.js`
- `git diff --check`

## Calibração de PPR

Usar `PPR:1` nos dois lados como valor provisório. Comparar `STATUS`, rpm, Hz e bordas/s em baixa rotação e a 6600 rpm. Com PPR=1, o teto corresponde a aproximadamente 110 bordas/s. Se houver divergência, ajustar `PPR:x` no S3 e no DevKit simultaneamente. Nunca elevar `RPM_MAX` como correção.

## Commits

- `24bf370` — baseline
- `11044bb` — correção da polaridade do relé no S3
- `56fb0dc` — 13 posições, Pulse e proteção térmica
- `c7b0a15` — faixas, carga, HALL2 e corrente simulada
- `5f26e09` — FEAT-004: painel, documentação, PPR e verificação final
