"""Kis, függőség nélküli Modbus TCP szerver a PLC MB_CLIENT-je számára.

Miért nem pymodbus? A pymodbus 3.x verziói között többször változott az API
(osztálynevek, slave → device_id, a címeltolás / zero_mode kezelése). Itt
csak néhány funkciókód kell, ezért ~150 sorban, átláthatóan megírható, és a
címzés egyértelmű: a PDU-ban érkező cím = a regiszter indexe (0-tól).
A PLC MB_CLIENT 40201-es címe → 200-as regiszter.

Támogatott funkciókódok: 03 / 04 olvasás, 06 egy regiszter írása,
16 több regiszter írása, 23 olvasás+írás. Írni csak a PLC → Pi tartományt
(200–209) lehet; a többi címre 02-es (érvénytelen cím) kivétel jön.

Keret (Modbus Application Protocol, TCP): MBAP fejléc 7 bájt
  tranzakció-azonosító (2) | protokoll = 0 (2) | hossz (2) | egységazonosító (1)
utána a PDU: funkciókód (1) + adatok. Minden szám big-endian.
"""
import logging
import socket
import socketserver
import struct
import threading
import time

log = logging.getLogger("modbus")

REG_DB = 300
IRHATO = range(200, 210)          # PLC → Pi


class Regiszterek:
    """Szálbiztos holding-regisztertömb (16 bites, előjel nélküli tárolás)."""

    def __init__(self, db=REG_DB):
        self._r = [0] * db
        self._zar = threading.Lock()
        self.irasra = threading.Event()        # jelzés a főciklusnak: a PLC írt

    def olvas(self, cim, db):
        with self._zar:
            return self._r[cim:cim + db]

    def ir(self, cim, ertekek):
        with self._zar:
            for i, v in enumerate(ertekek):
                self._r[cim + i] = int(v) & 0xFFFF

    def ir_tobb(self, blokkok: dict):
        """Több blokk írása EGYSZERRE (egy zárolás alatt): {kezdőcím: [értékek], ...}.
        Így a PLC sosem olvas félig frissített eredményt."""
        with self._zar:
            for cim, ertekek in blokkok.items():
                for i, v in enumerate(ertekek):
                    self._r[cim + i] = int(v) & 0xFFFF

    def novel(self, cim):
        with self._zar:
            self._r[cim] = (self._r[cim] + 1) & 0xFFFF

    def __len__(self):
        return len(self._r)


def int16(v):
    """Előjeles érték (pl. −1234) → 16 bites szó (kettes komplemens), telítéssel."""
    v = int(round(v))
    v = max(-32768, min(32767, v))
    return v & 0xFFFF


def int16_vissza(w):
    return w - 0x10000 if w & 0x8000 else w


class _Kezelo(socketserver.BaseRequestHandler):
    def setup(self):
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.request.settimeout(None)
        log.info("Kliens csatlakozott: %s:%d", *self.client_address[:2])

    def finish(self):
        log.info("Kliens bontott: %s:%d", *self.client_address[:2])

    def _pontosan(self, n):
        adat = b""
        while len(adat) < n:
            resz = self.request.recv(n - len(adat))
            if not resz:
                raise ConnectionError
            adat += resz
        return adat

    def handle(self):
        srv = self.server
        try:
            while True:
                fej = self._pontosan(7)
                tid, proto, hossz, egyseg = struct.unpack(">HHHB", fej)
                if hossz < 2 or hossz > 260:
                    log.warning("Érvénytelen MBAP hossz: %d – kapcsolat bontása", hossz)
                    return
                pdu = self._pontosan(hossz - 1)
                if proto != 0:
                    continue
                valasz = srv.feldolgoz(pdu)
                self.request.sendall(struct.pack(">HHHB", tid, 0, len(valasz) + 1, egyseg) + valasz)
                srv.utolso_keres = time.monotonic()
        except (ConnectionError, OSError):
            pass


class ModbusSzerver(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, regek: Regiszterek, port=502, cim_eltolas=0, host="0.0.0.0"):
        self.regek = regek
        self.eltolas = int(cim_eltolas)
        self.utolso_keres = 0.0
        super().__init__((host, port), _Kezelo)

    # --- PDU feldolgozás --------------------------------------------------
    @staticmethod
    def _kivetel(fc, kod):
        return struct.pack(">BB", fc | 0x80, kod)

    def _cim_ok(self, cim, db, irasra=False):
        if cim < 0 or cim + db > len(self.regek):
            return False
        return not irasra or all(c in IRHATO for c in range(cim, cim + db))

    def feldolgoz(self, pdu):
        fc = pdu[0]
        try:
            if fc in (3, 4):
                cim, db = struct.unpack(">HH", pdu[1:5])
                cim -= self.eltolas
                if not 1 <= db <= 125:
                    return self._kivetel(fc, 3)
                if not self._cim_ok(cim, db):
                    return self._kivetel(fc, 2)
                ert = self.regek.olvas(cim, db)
                return struct.pack(f">BB{db}H", fc, 2 * db, *ert)
            if fc == 6:
                cim, ertek = struct.unpack(">HH", pdu[1:5])
                cim -= self.eltolas
                if not self._cim_ok(cim, 1, True):
                    return self._kivetel(fc, 2)
                self.regek.ir(cim, [ertek])
                self.regek.irasra.set()
                return pdu[:5]
            if fc == 16:
                cim, db, bajt = struct.unpack(">HHB", pdu[1:6])
                cim -= self.eltolas
                if not 1 <= db <= 123 or bajt != 2 * db or len(pdu) < 6 + bajt:
                    return self._kivetel(fc, 3)
                if not self._cim_ok(cim, db, True):
                    return self._kivetel(fc, 2)
                self.regek.ir(cim, struct.unpack(f">{db}H", pdu[6:6 + bajt]))
                self.regek.irasra.set()
                return struct.pack(">BHH", fc, cim + self.eltolas, db)
            if fc == 23:
                r_cim, r_db, w_cim, w_db, bajt = struct.unpack(">HHHHB", pdu[1:10])
                r_cim -= self.eltolas
                w_cim -= self.eltolas
                if not (1 <= r_db <= 125 and 1 <= w_db <= 121 and bajt == 2 * w_db):
                    return self._kivetel(fc, 3)
                if not (self._cim_ok(w_cim, w_db, True) and self._cim_ok(r_cim, r_db)):
                    return self._kivetel(fc, 2)
                self.regek.ir(w_cim, struct.unpack(f">{w_db}H", pdu[10:10 + bajt]))
                self.regek.irasra.set()
                ert = self.regek.olvas(r_cim, r_db)
                return struct.pack(f">BB{r_db}H", fc, 2 * r_db, *ert)
            return self._kivetel(fc, 1)             # nem támogatott funkciókód
        except struct.error:
            return self._kivetel(fc, 3)

    # --- indítás háttérszálon --------------------------------------------
    def inditas(self):
        t = threading.Thread(target=self.serve_forever, name="modbus", daemon=True)
        t.start()
        return t
