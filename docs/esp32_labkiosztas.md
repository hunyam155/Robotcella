# Az ESP32-S3 lábkiosztása a Robot I/O panelen

A Robot I/O panelen egy ESP32-S3-DevKitC-1 (v1.0) fejlesztőmodul ül két foglalatban (J1, J3). A táblázat a szakdolgozat 5.3. alfejezetéhez tartozik (a dolgozatban korábban a 3. mellékletben szerepelt).

| Jel | GPIO | Csatlakozó | Megjegyzés |
|---|---|---|---|
| STEP1 / DIR1 | 16 / 15 | J1/9, J1/8 | 1. tengely |
| STEP2 / DIR2 | 7 / 6 | J1/7, J1/6 | 2. tengely |
| STEP3 / DIR3 | 5 / 4 | J1/5, J1/4 | 3. tengely |
| DRV_EN | 17 | J1/10 | közös engedélyezés (ENN), aktív alacsony; R5 felhúzó → alapból tiltva |
| TMC_TX / TMC_RX | 18 / 21 | J1/11, J3/18 | egyvezetékes UART, a TX 1 kΩ-on (R1) át; címek: J6 = 0, J10 = 1, J13 = 2 |
| W5500 SCK / MOSI / MISO | 12 / 11 / 13 | J1/18, J1/17, J1/19 | SPI |
| W5500 CS / INT / RST | 10 / 14 / 47 | J1/16, J1/20, J3/17 | SPI vezérlőjelek |
| DRIVE_FAULT | 48 | J3/16 | kimenet a PLC felé (optocsatolón át) |
| SDA / SCL | 8 / 9 | J1/12, J1/15 | I²C (TCA9548A, INA219) |
| LIM1 / LIM2 / LIM3 | 38 / 39 / 40 | J3/10, J3/9, J3/8 | végálláskapcsolók (optocsatolón át) |
| SAFETY_OK | 41 | J3/7 | a biztonsági lánc állapota (optocsatolón át) |
| ENABLE_IN | 42 | J3/6 | engedélyezés a PLC-től (optocsatolón át) |
| ONEWIRE | 2 | J3/5 | DS18B20 hőmérők |
| NTC | 1 | J3/4 | analóg bemenet (ADC1) |

Bekötetlen: J1/13 (GPIO3) és J1/14 (GPIO46), mert indítási üzemmódot meghatározó (strapping) lábak; J3/11-13 (GPIO37-35), mert az oktális PSRAM-mal szerelt modulokon ezeket a memória használja; J3/14-15 (GPIO0, GPIO45), mert szintén indítási lábak; J3/2-3 (a soros konzol) és J3/19-20 (az USB). A fejlesztőpanel RGB LED-je a v1.0 változaton a GPIO48-ra (DRIVE_FAULT), a v1.1-en a GPIO38-ra (LIM1) csatlakozik; mivel a LED adatbemenete nagy impedanciájú, a működést nem zavarja, legfeljebb a LED villan fel. A beépített fejlesztőmodul a v1.0 változat, így a LED a DRIVE_FAULT vonalra csatlakozik.

Források: Espressif Systems, ESP32-S3 Hardware Design Guidelines (Schematic Checklist: Strapping Pins); Espressif Systems, ESP32-S3-DevKitC-1 v1.1 User Guide (Header Block, J1 és J3).
