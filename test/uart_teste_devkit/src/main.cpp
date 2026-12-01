// Teste temporario: UART2 RX=GPIO16, TX=GPIO17, 921600 8N1.
#include <Arduino.h>

constexpr uint8_t PIN_RX = 16;
constexpr uint8_t PIN_TX = 17;
constexpr uint32_t BAUD = 921600;

uint32_t bytes_rx = 0;
uint32_t bytes_tx = 0;
uint32_t ultimo_status = 0;

void setup() {
    Serial.begin(115200);
    Serial2.begin(BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
    Serial.println("Teste UART2 DevKit: RX=GPIO16 TX=GPIO17 921600 8N1");
}

void loop() {
    while (Serial.available()) {
        const int c = Serial.read();
        if (c >= 0) {
            ++bytes_rx;
            Serial.println("USB_ACK");
            ++bytes_tx;
        }
    }

    while (Serial2.available()) {
        const int c = Serial2.read();
        if (c >= 0) {
            ++bytes_rx;
            Serial2.write(static_cast<uint8_t>(c));
            ++bytes_tx;
        }
    }

    if (millis() - ultimo_status >= 1000) {
        ultimo_status = millis();
        Serial.printf("UART2 bytes_rx=%lu bytes_tx=%lu\n",
                      static_cast<unsigned long>(bytes_rx),
                      static_cast<unsigned long>(bytes_tx));
    }
}
