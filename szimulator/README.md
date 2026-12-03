# A firmware PC-s szimulátora

A `robot_io_firmware.ino` **változtatás nélkül** lefordul PC-re: az Arduino-, ETH-, SPI- és Wire-függvényeket a `*.h` fájlok utánozzák, a `sim.cpp` pedig a „robotot” (három csukló fizikája, jeladók, végálláskapcsolók) és a „PLC-t” (Modbus TCP kliens) adja, és automatikus teszteket futtat (kézfogás, referenciafelvétel, mozgás, hibakezelés, kivételek, kommunikációs időtúllépés).

```bash
sh futtat.sh      # Linux / macOS / WSL, g++ kell (C++17)
```

A `futtat.sh` a firmware-t `sketch.cpp` néven bemásolja, lefordítja és lefuttatja. Az eredmény v1.2g-vel: **67 rendben, 0 hibás** (`eredmeny_2026-11-17_v12g.txt`).
