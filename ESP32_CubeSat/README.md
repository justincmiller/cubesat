# ESP32 CubeSat UDP <-> UART2 Bridge

Hosts a Wi-Fi SoftAP (`CubeSat_UDP_AP`, `192.168.4.1:8888`) and bidirectionally
bridges framed `CubeSatLink` traffic between UDP (latching the latest UDP sender
as peer) and `UART2` (`TX=GPIO17`, `RX=GPIO16`, `115200 8N1`) connected to the
CubeSat STM32 Nucleo (`USART6` / `J18`).

Connect ESP32 UART2 TX (GPIO17) to Controller USART6 RX (PA12) and ESP32 RX (GPIO16) to Controller TX (PA11). Use a common ground and 115200 baud, 8N1. The Controller shield exposes USART6 at J18. Leave its pin 2 disconnected and power the ESP32 separately.

Run `idf.py build` and `idf.py flash` from this directory in an ESP-IDF environment. [Repository build instructions](../README.md#building) · [Ground Station bridge](../ESP32_groundstation/README.md)
