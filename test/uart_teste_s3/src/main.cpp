// Probe UART do S3 para o no do motor.
// S3 TX GPIO17 -> DevKit RX2 GPIO16
// S3 RX GPIO4  <- DevKit TX2 GPIO17
// Envia bytes de teste, sem comandos validos de motor.
#include <Arduino.h>

constexpr uint8_t PIN_UART_RX = 4;
constexpr uint8_t PIN_UART_TX = 17;
constexpr uint32_t UART_BAUD = 921600;

uint32_t ultimo_envio = 0;
uint32_t enviados = 0;
uint32_t recebidos = 0;

void setup() {
    Serial.begin(115200);
    Serial1.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    Serial.println("Probe UART S3: TX=GPIO17 RX=GPIO4 921600 8N1");
}

void loop() {
    while (Serial1.available()) {
        Serial1.read();
        ++recebidos;
    }

    if (millis() - ultimo_envio >= 1000) {
        ultimo_envio = millis();
        static constexpr uint8_t teste[] = {'P', 'I', 'N', 'G', '_', 'S', '3', '\n'};
        Serial1.write(teste, sizeof(teste));
        Serial1.flush();
        enviados += sizeof(teste);
        Serial.println("USB_PING");
        Serial.printf("UART enviados=%lu recebidos=%lu\n",
                      static_cast<unsigned long>(enviados),
                      static_cast<unsigned long>(recebidos));
    }
}
