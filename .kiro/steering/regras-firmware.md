# Regras do firmware do nó do motor (EKM30)

Valem para todo código novo ou alterado neste projeto.

- Nada bloqueante, nenhuma alocação dinâmica e nenhuma impressão na tarefa de controle nem em ISR.
- ISRs em IRAM e curtas. Dados compartilhados com ISR são `volatile` e acessados em seção crítica.
- Toda constante física, pino, limite e período fica em `include/config.h`, com a unidade no comentário.
- Lógica pura (PI, anti-windup, ff(), cálculo de rpm, CRC, empacotar e desempacotar quadros, regras de falha) fica em `lib/logica/`, sem dependência de Arduino, coberta por testes Unity em `env:native`.
- O estado seguro (duty 0, relé aberto) tem de ser alcançável de qualquer estado, em no máximo um ciclo de controle.
- Comentários e textos da interface em português.
- Não alterar plataforma, versão do core nem bibliotecas sem perguntar ao usuário. Plataforma atual: `espressif32@6.9.0` (Arduino-ESP32 2.0.17, ESP-IDF 4.4).
- Núcleo 1 só para controle. Wi-Fi, web, UART, telemetria e console ficam no núcleo 0.
- Troca de dados entre núcleos: seção crítica curta (`portMUX`) ou fila com timeout zero. O controle nunca espera a rede.
- Um passo de cada vez: compilar (`pio run -e esp32dev`) e testar (`pio test -e native`) ao fim de cada tarefa de `.kiro/specs/no-motor-ekm30/tasks.md` e só então marcá-la.
- Compilador para os testes nativos neste PC: `$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH`.
