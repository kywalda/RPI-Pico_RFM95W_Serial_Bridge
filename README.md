# RPI-Pico_RFM95W_Serial_Bridge
Lora Bridge to transmit GNSS RTCM Data from Base to Rover based on RPI Pico
![LoRa-Bridge](./RPI_LoRa_Bridge.png)

*  115200 Baud
*  1KB RTCM-Buffer
*  500kHz Bandwidth

# LoRa Bandbreiten-Vergleich

Vergleich der drei Bandbreiten bei SF7, 255 Byte:
| BW | ModCfg1 | Errata | Airtime/Paket | 2 Fragmente | Duty Cycle @1Hz |
|---|---|---|---|---|---|
| 125 kHz | `0x72` | nein | ~220 ms | ~440 ms | ~44% ⚠️ |
| 250 kHz | `0x82` | nein | ~110 ms | ~220 ms | ~22% ✅ |
| 500 kHz | `0x92` | **ja** | ~55 ms | ~110 ms | ~11% ✅ |

