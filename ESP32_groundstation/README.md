# ESP32 Ground Station UDP <-> UART2 Bridge

Connects as a Wi-Fi STA to the CubeSat SoftAP (`CubeSat_UDP_AP`, `192.168.4.1:8888`)
and bridges framed `CubeSatLink` traffic between UDP and `UART2` (`TX=GPIO17`, `RX=GPIO16`, `115200 8N1`)
connected to the Ground Station STM32 Nucleo (`USART6`).
