# Supervisor MASTER da amassadeira (ESP32-S3)

Firmware do S3 master: logica paraconsistente (celulas P e Q), controle de agua (PI com feed-forward),
LEDs D1 a D3, buzzer, ACK, comando de rotacao ao DevKit V1 por UART e dois MLX90614.
Nao e o banco de provas. Nao liga na rede eletrica.

## Pinos

| Funcao | GPIO | Observacao |
|---|---|---|
| MLX1 (massa), SDA / SCL | 8 / 9 | Wire, 100 kHz, pull-up 4,7 kOhm |
| MLX2 (agua), SDA / SCL | 15 / 16 | Wire1, 100 kHz, pull-up 4,7 kOhm |
| LED D1 verde | 11 | com resistor |
| LED D2 amarelo | 12 | com resistor |
| LED D3 vermelho | 13 | com resistor |
| Buzzer (2N2222) | 14 | |
| Botao ACK | 21 | pull-up interno, ativo em nivel baixo |
| UART TX -> DevKit RX2 (GPIO16) | 17 | |
| UART RX <- DevKit TX2 (GPIO17) | 18 | |
| GND | GND | comum com o DevKit e o notebook. Nunca C3- |

## Gravar no S3 master (COM9)

Feche qualquer monitor aberto no COM9, depois:

```
cd "C:\Users\alxab\Documents\senai_6-sem_2026\print-6sem\print-6\controlador-pi-esp32-ekm30\test\supervisor_s3"
pio run -e esp32s3 -t upload --upload-port COM9
pio device monitor -p COM9 -b 115200
```

## Comandos (serial USB)

- `LIGA`, `DESLIGA`, `NIVEL:0|1|2`, `ACK`, `STATUS`

## Valores PROVISORIOS (calibrar na bancada)

Todos estao em `include/config.h` com a marca PROVISORIO. Os que mais mudam o comportamento:

- Massa `MASSA_G = 2000 g`, calores especificos `CP_MASSA` e `CP_AGUA`.
- Temperatura alvo `TEMP_SET_C = 25,5 C`, piso `TEMP_PISO_C = 24,5 C`.
- Ganhos do PI: `KP_G_POR_C = 5`, `KI_G_POR_C_S = 0,05`, periodo de 30 s.
- Vazao da bomba: `MS_POR_GRAMA = 100` (10 g/s). Medir e corrigir.
- Celula Q: `I_REF0_A = 3,0`, `I_REF_K_A = 1,0`, `H_BASE = 0,40`, `H_TETO = 0,80`, `H_INICIAL = 0,30`.
- Rotacao: `RPM_VEL1 = 1500`, `RPM_VEL2 = 3000`. Medir no tacometro.

Os valores de I_ref(h) e de h_base e h_teto nao vieram da monografia. Foram escolhidos aqui para o firmware
rodar. Antes de usar o resultado, substituir pela tabela real.

## Nao cobre (pendente)

- Watchdog de software.
- Parte de dosagem por sensor real de vazao: a agua entregue vem do acumulado de bomba que o DevKit envia.
- Testes nativos (Unity) da logica.
- Compilacao e gravacao: esta versao nao foi compilada nem gravada.
