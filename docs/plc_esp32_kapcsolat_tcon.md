# A PLC–ESP32 kapcsolat leírója (TCON_IP_v4)

Az S7-1200 MB_CLIENT utasításának kapcsolatleírója az `MB_Data` adatblokkban (a szakdolgozat 8.2.1. pontjához; a dolgozatban korábban az 5. melléklet 23. táblázata volt). A Raspberry Pi kapcsolata ugyanilyen, csak ID = 2 és RemoteAddress = 192.168.0.50.

| Mező | Érték | Jelentés |
|---|---|---|
| InterfaceId | 64 | a PLC PROFINET-interfészének hardverazonosítója (eszközkonfiguráció, System constants) |
| ID | 1 | a kapcsolat azonosítója (1-4095) |
| ConnectionType | 11 | TCP; Modbus TCP-hez csak ez megengedett |
| ActiveEstablished | TRUE | a PLC kezdeményezi a kapcsolatot |
| RemoteAddress | 192.168.0.40 | az ESP32 IP-címe |
| RemotePort | 502 | a Modbus TCP szabványos portja |
| LocalPort | 0 | a PLC szabad helyi portot választ |
