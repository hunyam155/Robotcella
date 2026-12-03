# Robotcella – 3 szabadságfokú paralelogramma-robot

A szakdolgozat (Széchenyi István Egyetem, villamosmérnöki BSc) programkódjai.
A cella: a kamera (Raspberry Pi 5) megkeresi a munkadarabot, a PLC (S7-1200) kiszámolja az inverz kinematikát, az ESP32-S3 a három csuklót zárt hurokban a célra viszi. Mindhárom eszköz Modbus TCP-n kommunikál.

Bemutató videó: https://youtu.be/6Or4pVmUwA8

| Mappa | Tartalom |
|---|---|
| `esp32/` | `robot_io_firmware.ino`: a robot I/O panel firmware-e (v1.2g): Modbus TCP szerver, zárt hurkú csuklószabályozás, hibakezelés. `hajtas_teszt.ino`: hajtásteszt a szabályozó méréseihez. Arduino, ESP32S3 Dev Module. |
| `plc/` | SCL-blokkok (TIA Portal V17): kommunikáció az ESP32-vel és a Pi-vel, inverz kinematika, XYZ-mozgatás, felvétel–lerakás ciklus. |
| `raspberry_pi/` | Látórendszer (Python, OpenCV): kamera, kalibráció, felismerés, Modbus TCP szerver. Indítás: `python main.py szerver`. |
| `kinematika/` | Az inverz kinematika numerikus ellenőrzése (Python). |

A regisztertérképek és a működés részletes leírása a szakdolgozatban található.
