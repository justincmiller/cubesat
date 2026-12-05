# ESP32 CubeSat UDP <-> UART2 Bridge

Hosts a Wi-Fi SoftAP (`CubeSat_UDP_AP`, `192.168.4.1:8888`) and bidirectionally
bridges framed `CubeSatLink` traffic between UDP (latching the latest UDP sender
as peer) and `UART2` (`TX=GPIO17`, `RX=GPIO16`, `115200 8N1`) connected to the
CubeSat STM32 Nucleo (`USART6` / `J18`).
