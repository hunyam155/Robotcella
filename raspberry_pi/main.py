#!/usr/bin/env python3
"""A robotcella látórendszerének főprogramja.

  python main.py egyszer [kep.png]
        Egy mérés: kiírja a talált darabokat robotkoordinátában (mm), és hogy
        a robot eléri-e őket. Eredménykép: debug/eredmeny.png

  python main.py elo
        Folyamatos felismerés, élőkép a böngészőben: http://192.168.0.50:8080
        (a színek és a darabok elhelyezésének kipróbálására). Kilépés: Ctrl+C

  python main.py szerver [--port 1502] [--kep kep.png]
        Modbus TCP szerver a PLC-nek: a PLC triggerére mér, az eredményt a
        200-as regisztertérképen adja át. Közben a legutóbbi eredménykép a
        böngészőben látszik (8080-as port). --kep: kamera helyett egy képfájl
        (teszteléshez). A 502-es porthoz a systemd-szolgáltatás kell (lásd
        latorendszer.service), kézi próbához használd a --port 1502-t.

Regisztertérkép (holding, 0-tól; PLC: 40201 = 200):
  PLC → Pi: 200 parancs (bit0 TRIGGER, bit3 RESET), 201 sorszám, 202 PLC heartbeat
  Pi → PLC: 210 állapot (bit0 READY, bit1 BUSY, bit2 RESULT_VALID, bit3 NO_OBJECT,
            bit4 CAM_FAULT, bit5 NOT_REACHABLE), 211 visszaigazolt sorszám,
            212 Pi heartbeat, 213 elérhető darabok száma, 214 class_id,
            215 konfidencia %, 216 X (0,1 mm), 217 Y (0,1 mm), 218 szög (0,01°),
            219 feldolgozási idő (ms)
"""
import argparse
import csv
import importlib
import logging
import logging.handlers
import math
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from beallitasok import konfig
from calib import Kalibracio, marker_detektor
from kinematika import ik_ok

MAPPA = Path(__file__).parent
DEBUG = MAPPA / "debug"
EREDMENYEK = MAPPA / "eredmenyek"

# állapotszó bitjei (210)
READY, BUSY, RESULT_VALID, NO_OBJECT, CAM_FAULT, NOT_REACHABLE = (1 << i for i in range(6))
TRIGGER, RESET = 0x0001, 0x0008

SZIN_BGR = {"piros": (0, 0, 255), "sarga": (0, 215, 255), "zold": (0, 190, 0), "kek": (255, 90, 0)}
log = logging.getLogger("latas")


@dataclass
class Eredmeny:
    det: object                       # Detection (a felismerőtől)
    nev: str
    x: float                          # a darab tetejének közepe, mm (robotkoordináta)
    y: float
    z: float                          # a darab magassága = a vákuumkorong célmagassága
    r: float                          # távolság a J1 tengelyétől, mm
    meret_mm: float                   # a képről mért méret: átmérő / hatszögnél laptávolság
    szog: float                       # hatszögnél az oldal normálisa az X-tengelyhez (fok), körnél 0
    alak: str
    meret_ok: bool
    konf: float
    elerheto: bool
    ok: str = ""                      # miért nem elérhető / miért nem jó
    szogek: Optional[tuple] = None
    xk: float = 0.0                   # a kamera koordinátarendszerében (csak a rajzhoz)
    yk: float = 0.0


@dataclass
class Meres:
    eredmenyek: list = field(default_factory=list)
    valasztott: Optional[Eredmeny] = None
    marker_ok: bool = True
    marker_szoveg: str = ""
    kep_ms: float = 0.0
    feldolg_ms: float = 0.0
    elmozdulas_px: float = 0.0
    kep: Optional[np.ndarray] = None

    @property
    def elerhetok(self):
        return [e for e in self.eredmenyek if e.elerheto and e.meret_ok]


class Latorendszer:
    def __init__(self, cfg, kep_fajl=None):
        self.cfg = cfg
        self.c = cfg["cella"]
        self.f = cfg["felismero"]
        self.kal = Kalibracio.betolt()
        self.darabok = {d["id"]: d for d in cfg["darabok"]}
        meret = tuple(cfg["kamera"]["felbontas"])
        self.roi = self.kal.roi_maszk(meret, self.c["munkaterulet_x"], self.c["munkaterulet_y"],
                                      marker_mm=self.c["marker_mm"],
                                      marker_szel_mm=self.c.get("marker_kivagas_mm"),
                                      robot_r_mm=self.c.get("robot_r_mm"), robot_z_mm=self.c.get("robot_z_mm", 160.0))
        pxmm = {i: self.kal.px_per_mm(d["magassag_mm"]) for i, d in self.darabok.items()}
        modul = importlib.import_module(f"detector_{self.f.get('tipus', 'opencv')}")
        self.det = modul.Detektor(cfg, roi_maszk=self.roi, px_per_mm=pxmm)
        self.mdet = marker_detektor()
        self.nevl = {int(i): tuple(map(float, v)) for i, v in self.c["markerek"].items()}
        il = self.c.get("robot_illesztes") or {}
        self.il_s = float(il.get("skala", 1.0))
        self.il_sz = math.radians(float(il.get("forgatas_fok", 0.0)))
        self.il_t = (float(il.get("tx_mm", 0.0)), float(il.get("ty_mm", 0.0)))
        self.kep_fajl = kep_fajl
        self.kamera = None
        self._statikus = None

    def robotba(self, x, y):
        """Kamera -> robot (a 9 pontos robotos kalibráció hasonlósági transzformációja)."""
        c, s = math.cos(self.il_sz), math.sin(self.il_sz)
        return (self.il_s * (c * x - s * y) + self.il_t[0],
                self.il_s * (s * x + c * y) + self.il_t[1])

    # --- kamera ------------------------------------------------------------
    def kamera_indit(self):
        if self.kep_fajl:
            self._statikus = cv2.imread(str(self.kep_fajl))
            if self._statikus is None:
                raise RuntimeError(f"nem olvasható kép: {self.kep_fajl}")
            return
        from camera import Kamera
        self.kamera = Kamera(self.cfg["kamera"])

    def kamera_leallit(self):
        if self.kamera is not None:
            try:
                self.kamera.leallit()
            except Exception:
                pass
            self.kamera = None

    def kep(self):
        if self._statikus is not None:
            return self._statikus.copy()
        if self.kamera is None:
            raise RuntimeError("a kamera nincs elindítva")
        return self.kamera.kep()[0]

    # --- egy mérés ------------------------------------------------------------
    def mer(self):
        t0 = time.perf_counter()
        kep = self.kep()
        t1 = time.perf_counter()
        m = self.feldolgoz(kep)
        m.kep_ms = (t1 - t0) * 1000
        return m

    def feldolgoz(self, kep):
        t0 = time.perf_counter()
        m = Meres(kep=kep)
        if self.c.get("kovetes", True):            # követő kalibráció (a kamera kis mozgását kompenzálja)
            m.marker_ok, m.elmozdulas_px, _, m.marker_szoveg = self.kal.poz_frissites(
                kep, self.nevl, self.c.get("marker_hiba_px", 3.0), self.c.get("max_elmozdulas_px", 40.0), self.mdet)
        else:
            m.marker_ok, m.elmozdulas_px, _, m.marker_szoveg = self.kal.marker_ellenorzes(
                kep, self.c.get("marker_hiba_px", 3.0), self.mdet)
        for t in self.det.detect(kep):
            d = self.darabok[t.class_id]
            h = float(d["magassag_mm"])
            nevl = float(d["meret_mm"])
            if t.kontur is not None and len(t.kontur) >= 8:
                (x, y), meret, szog = self.kal.felso_lap(t.kontur, h, d["alak"], nevl)
            else:                                   # más felismerő, csak középponttal:
                x, y = self.kal.pixel_sikra([[t.cx_px, t.cy_px]], h / 2)[0]   # a fél magasság síkján
                meret, szog = nevl, t.angle_deg
            xk, yk = float(x), float(y)
            x, y = self.robotba(xk, yk)              # innentől robotkoordináta
            tures = self.f.get("meret_tures", 0.25)
            elteres = abs(meret - nevl) / nevl
            meret_ok = elteres <= tures
            konf = t.confidence * max(0.0, 1 - 0.5 * elteres / tures)
            szogek, ok = ik_ok(x, y, h)
            if not meret_ok:
                ok = f"meret {meret:.0f} mm"
            m.eredmenyek.append(Eredmeny(t, d["nev"], float(x), float(y), h, math.hypot(x, y),
                                         float(meret), float(szog), d["alak"], meret_ok, round(konf, 3),
                                         szogek is not None, ok, szogek, xk, yk))
        jelolt = [e for e in m.elerhetok if e.konf >= self.f.get("min_konfidencia", 0.4)]
        # választás: a legközelebbi elérhető darab (determinisztikus: azonos képre mindig ugyanaz);
        # cella.yaml felismero.valasztas: konfidencia → a legnagyobb konfidenciájú
        if self.f.get("valasztas", "legkozelebbi") == "konfidencia":
            jelolt.sort(key=lambda e: (-e.konf, e.r))
        else:
            jelolt.sort(key=lambda e: (e.r, -e.konf))
        m.valasztott = jelolt[0] if jelolt else None
        m.feldolg_ms = (time.perf_counter() - t0) * 1000
        return m

    # --- eredménykép --------------------------------------------------------
    def rajzol(self, m: Meres, felirat=""):
        rajz = m.kep.copy()
        # munkaterület (keresési terület) halványan
        konturok, _ = cv2.findContours(self.roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(rajz, konturok, -1, (160, 160, 160), 1, cv2.LINE_AA)
        # az elérhető gyűrű (20 mm magasan, |θ1| ≤ 98°)
        for r in (94.0, 245.0):
            sz = np.radians(np.linspace(-98, 98, 80))
            p = self.kal.sik_pixelre(np.column_stack([r * np.cos(sz), r * np.sin(sz), np.full_like(sz, 20)]))
            cv2.polylines(rajz, [p.astype(np.int32)], False, (120, 200, 120), 1, cv2.LINE_AA)
        for e in m.eredmenyek:
            szin = SZIN_BGR.get(self.darabok[e.det.class_id]["szin"], (255, 255, 255))
            if e.det.kontur is not None:
                cv2.polylines(rajz, [e.det.kontur.astype(np.int32)], True, szin, 2, cv2.LINE_AA)
            # a mért tető a képre visszavetítve (fehér kör / hatszög) és a középpontja
            if e.alak == "kor":
                sz, rr = np.linspace(0, 2 * np.pi, 48), np.full(48, e.meret_mm / 2)
            else:                                   # csúcsok: a lapnormálishoz képest ±30°-ra
                sz = np.radians(e.szog + 30 + 60 * np.arange(6))
                rr = np.full(6, e.meret_mm / math.sqrt(3))
            kor = self.kal.sik_pixelre(np.column_stack([e.xk + rr * np.cos(sz), e.yk + rr * np.sin(sz),
                                                        np.full_like(sz, e.z)]))
            vast = 3 if e is m.valasztott else 1
            cv2.polylines(rajz, [kor.astype(np.int32)], True, (255, 255, 255), vast, cv2.LINE_AA)
            u, v = self.kal.sik_pixelre([[e.xk, e.yk, e.z]])[0]
            cv2.drawMarker(rajz, (int(u), int(v)), (255, 255, 255), cv2.MARKER_CROSS, 14, 2)
            sorok = [f"{e.nev} X{e.x:.1f} Y{e.y:.1f}",
                     f"r={e.r:.0f} {e.konf * 100:.0f}% " + ("OK" if e.elerheto and e.meret_ok else e.ok)]
            if e is m.valasztott:
                sorok[0] = "-> PLC: " + sorok[0]
            x0 = int(min(max(u - 80, 5), rajz.shape[1] - 230))
            y0 = int(max(v - e.meret_mm * 1.3 - 30, 40))
            for n, s in enumerate(sorok):
                hely = (x0, y0 + 20 * n)
                cv2.putText(rajz, s, hely, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(rajz, s, hely, cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (255, 255, 255) if e.elerheto and e.meret_ok else (80, 80, 255), 1, cv2.LINE_AA)
        fej = (f"{datetime.now():%Y-%m-%d %H:%M:%S}  talalt: {len(m.eredmenyek)}, elerheto: {len(m.elerhetok)}"
               f"  |  kep {m.kep_ms:.0f} ms + feldolgozas {m.feldolg_ms:.0f} ms  |  markerek "
               + ("OK" if m.marker_ok else "ELMOZDULT!") + (f"  |  {felirat}" if felirat else ""))
        cv2.rectangle(rajz, (0, 0), (rajz.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(rajz, fej, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255) if m.marker_ok else (0, 0, 255), 1, cv2.LINE_AA)
        return rajz


# ----------------------------------------------------------------------
#  Naplózás, CSV
# ----------------------------------------------------------------------
def naplo_beallit():
    (MAPPA / "naplo").mkdir(exist_ok=True)
    fmt = logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s", "%H:%M:%S")
    gyoker = logging.getLogger()
    gyoker.setLevel(logging.INFO)
    k = logging.StreamHandler()
    k.setFormatter(fmt)
    f = logging.handlers.RotatingFileHandler(MAPPA / "naplo" / "latorendszer.log", maxBytes=2_000_000,
                                             backupCount=3, encoding="utf-8")
    f.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s"))
    gyoker.handlers[:] = [k, f]


def csv_sor(m: Meres, seq=""):
    EREDMENYEK.mkdir(exist_ok=True)
    ut = EREDMENYEK / "meresek.csv"
    uj = not ut.exists()
    v = m.valasztott

    def sz(x, n=1):
        return f"{x:.{n}f}".replace(".", ",")
    with open(ut, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        if uj:
            w.writerow(["datum", "sorszam", "talalt", "elerheto", "class_id", "nev", "konf",
                        "x_mm", "y_mm", "r_mm", "meret_mm", "kep_ms", "feldolg_ms", "kamera_elmozdulas_px"])
        w.writerow([f"{datetime.now():%Y-%m-%d %H:%M:%S.%f}"[:-3], seq, len(m.eredmenyek), len(m.elerhetok),
                    v.det.class_id if v else "", v.nev if v else "", sz(v.konf, 2) if v else "",
                    sz(v.x) if v else "", sz(v.y) if v else "", sz(v.r) if v else "",
                    sz(v.meret_mm) if v else "", sz(m.kep_ms, 0), sz(m.feldolg_ms, 0),
                    f"{m.elmozdulas_px:.1f}".replace(".", ",") if m.marker_ok else "HIBA"])


def kiir(m: Meres):
    print(f"\nMarkerek: {'OK' if m.marker_ok else 'ELMOZDULTAK!'} ({m.marker_szoveg})")
    print(f"Idő: kép {m.kep_ms:.0f} ms + feldolgozás {m.feldolg_ms:.0f} ms\n")
    if not m.eredmenyek:
        print("Nincs találat. (Tipp: python szin_hangolo.py – a színtartományok kimérése)")
        return
    print(f"{'darab':6s} {'X mm':>7s} {'Y mm':>7s} {'r mm':>6s} {'Ø mm':>5s} {'konf':>5s}  elérhető")
    for e in m.eredmenyek:
        jel = "->" if e is m.valasztott else "  "
        print(f"{jel}{e.nev:5s} {e.x:7.1f} {e.y:7.1f} {e.r:6.1f} {e.meret_mm:5.1f} {e.konf * 100:4.0f}%  "
              + ("igen" if e.elerheto and e.meret_ok else f"NEM ({e.ok})"))
    if m.valasztott:
        v = m.valasztott
        print(f"\nA PLC ezt kapná: class_id {v.det.class_id} ({v.nev}), X = {v.x:.1f} mm, Y = {v.y:.1f} mm, "
              f"θ = {v.szogek[0]:.1f}°; {v.szogek[1]:.1f}°; {v.szogek[2]:.1f}°")


# ----------------------------------------------------------------------
#  Üzemmódok
# ----------------------------------------------------------------------
def mod_egyszer(cfg, kep_fajl):
    lr = Latorendszer(cfg, kep_fajl)
    lr.kamera_indit()
    try:
        m = lr.mer()
    finally:
        lr.kamera_leallit()
    kiir(m)
    rajz = lr.rajzol(m)
    DEBUG.mkdir(exist_ok=True)
    EREDMENYEK.mkdir(exist_ok=True)
    cv2.imwrite(str(DEBUG / "eredmeny.png"), rajz)
    nev = f"eredmeny_{datetime.now():%Y%m%d_%H%M%S}"
    cv2.imwrite(str(EREDMENYEK / f"{nev}.png"), rajz)
    if not kep_fajl:
        cv2.imwrite(str(EREDMENYEK / f"{nev}_nyers.png"), m.kep)
    csv_sor(m, "egyszer")
    print(f"\nEredménykép: debug/eredmeny.png (és eredmenyek/{nev}.png)")


def mod_elo(cfg, kep_fajl):
    lr = Latorendszer(cfg, kep_fajl)
    port = cfg.get("elokep", {}).get("port", 8080)
    from elokep import Elokep
    elo = Elokep(port)
    print(f"Élőkép: http://192.168.0.50:{port}  (a böngészőben, a laptopon). Kilépés: Ctrl+C")
    lr.kamera_indit()
    n, t_ki = 0, time.time()
    try:
        while True:
            m = lr.mer()
            elo.frissit(lr.rajzol(m))
            n += 1
            if time.time() - t_ki > 5:
                print(f"  {n / (time.time() - t_ki):.1f} kép/s, utolsó: {len(m.eredmenyek)} találat, "
                      f"{m.feldolg_ms:.0f} ms feldolgozás, markerek {'OK' if m.marker_ok else 'HIBA'}")
                n, t_ki = 0, time.time()
            if kep_fajl:
                time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nKilépés.")
    finally:
        lr.kamera_leallit()


def mod_szerver(cfg, port, kep_fajl):
    from modbus_server import ModbusSzerver, Regiszterek, int16
    naplo_beallit()
    mb = cfg.get("modbus", {})
    port = port or mb.get("port", 502)
    regek = Regiszterek()
    try:
        srv = ModbusSzerver(regek, port, mb.get("cim_eltolas", 0))
    except PermissionError:
        raise SystemExit(f"A {port}-es port normál felhasználóként nem nyitható meg. Kézi próbához: "
                         f"python main.py szerver --port 1502   (a PLC-hez: a systemd-szolgáltatás, 502)")
    srv.inditas()
    log.info("Modbus TCP szerver fut: 0.0.0.0:%d (PLC 40201 = 200-as regiszter)", port)

    elo = None
    try:
        from elokep import Elokep
        elo = Elokep(cfg.get("elokep", {}).get("port", 8080))
    except OSError as e:
        log.warning("Az élőkép nem indult el: %s", e)

    hb_s = mb.get("pi_heartbeat_ms", 100) / 1000

    def heartbeat():
        while True:
            regek.novel(212)
            time.sleep(hb_s)
    threading.Thread(target=heartbeat, name="heartbeat", daemon=True).start()

    lr = Latorendszer(cfg, kep_fajl)
    kamera_hiba = False

    def kamera_probal():
        nonlocal kamera_hiba
        try:
            lr.kamera_leallit()
            lr.kamera_indit()
            kamera_hiba = False
            log.info("Kamera elindult.")
        except Exception as e:
            kamera_hiba = True
            log.error("A kamera nem indult el: %s", e)

    kamera_probal()
    allapot = (CAM_FAULT if kamera_hiba else READY)
    regek.ir(210, [allapot])
    utolso_seq = None
    reset_elozo = False
    plc_hb_elozo, plc_hb_ido, plc_kapcsolat = regek.olvas(202, 1)[0], time.monotonic(), False
    utolso_kamera_proba = time.monotonic()

    try:
        while True:
            regek.irasra.wait(0.05)
            regek.irasra.clear()
            cmd, seq, plc_hb = regek.olvas(200, 3)

            # PLC heartbeat figyelése (csak naplózás)
            most = time.monotonic()
            if plc_hb != plc_hb_elozo:
                plc_hb_elozo, plc_hb_ido = plc_hb, most
                if not plc_kapcsolat:
                    plc_kapcsolat = True
                    log.info("PLC heartbeat érkezik (202).")
            elif plc_kapcsolat and most - plc_hb_ido > 2.0:
                plc_kapcsolat = False
                log.warning("A PLC heartbeat (202) 2 s óta nem változik.")

            # kamerahiba esetén 5 s-onként újrapróbálás
            if kamera_hiba and most - utolso_kamera_proba > 5:
                utolso_kamera_proba = most
                kamera_probal()
                regek.ir(210, [CAM_FAULT if kamera_hiba else READY])

            # RESET (felfutó él): hibák és eredménybitek törlése
            reset = bool(cmd & RESET)
            if reset and not reset_elozo:
                log.info("RESET a PLC-ről.")
                if kamera_hiba:
                    kamera_probal()
                regek.ir_tobb({213: [0] * 7, 210: [CAM_FAULT if kamera_hiba else READY]})
            reset_elozo = reset

            # TRIGGER + új sorszám → mérés
            if not (cmd & TRIGGER) or seq == utolso_seq:
                continue
            utolso_seq = seq
            t0 = time.perf_counter()
            regek.ir(210, [(0 if kamera_hiba else READY) | BUSY])
            try:
                if kamera_hiba:
                    raise RuntimeError("kamerahiba")
                m = lr.mer()
            except Exception as e:
                kamera_hiba = True
                log.error("Mérés sikertelen (#%d): %s", seq, e)
                ms = (time.perf_counter() - t0) * 1000
                regek.ir_tobb({213: [0, 0, 0, 0, 0, 0, min(int(ms), 65535)], 210: [CAM_FAULT, seq]})
                continue
            ms = (time.perf_counter() - t0) * 1000
            v = m.valasztott
            n = len([e for e in m.elerhetok if e.konf >= lr.f.get("min_konfidencia", 0.4)])
            if not m.marker_ok:
                allapot = CAM_FAULT
                eredm = [0, 0, 0, 0, 0, 0]
                log.warning("#%d: a markerek elmozdultak (%s) → CAM_FAULT", seq, m.marker_szoveg)
            elif v is None:
                allapot = READY | NO_OBJECT | (NOT_REACHABLE if m.eredmenyek else 0)
                eredm = [0, 0, 0, 0, 0, 0]
            else:
                allapot = READY | RESULT_VALID
                eredm = [n, v.det.class_id, int(round(v.konf * 100)), int16(v.x * 10), int16(v.y * 10),
                         int16(v.szog * 100)]
            # előbb az eredmény, utána EGYSZERRE az állapot és a visszaigazolt sorszám
            regek.ir_tobb({213: eredm + [min(int(ms), 65535)], 210: [allapot, seq]})
            if v is not None and m.marker_ok:
                log.info("#%d: %s X=%.1f Y=%.1f mm, konf %.0f%%, %d elérhető / %d talált, %.0f ms",
                         seq, v.nev, v.x, v.y, v.konf * 100, n, len(m.eredmenyek), ms)
            elif m.marker_ok:
                log.info("#%d: nincs elérhető darab (%d talált), %.0f ms", seq, len(m.eredmenyek), ms)
            csv_sor(m, seq)
            try:
                rajz = lr.rajzol(m, f"#{seq}")
                if elo is not None:
                    elo.frissit(rajz)
                DEBUG.mkdir(exist_ok=True)
                cv2.imwrite(str(DEBUG / "utolso_eredmeny.jpg"), rajz)
            except Exception as e:
                log.warning("Az eredménykép nem készült el: %s", e)
    except KeyboardInterrupt:
        log.info("Leállítás (Ctrl+C).")
    finally:
        regek.ir(210, [0])
        lr.kamera_leallit()
        srv.shutdown()


def main():
    p = argparse.ArgumentParser(description="Robotcella látórendszer")
    p.add_argument("mod", choices=["egyszer", "elo", "szerver"])
    p.add_argument("kepfajl", nargs="?", help="kép a kamera helyett (egyszer / elo)")
    p.add_argument("--kep", help="kép a kamera helyett (szerver)")
    p.add_argument("--port", type=int, help="Modbus port (alapból a cella.yaml szerint, 502)")
    a = p.parse_args()
    cfg = konfig()
    if a.mod == "egyszer":
        mod_egyszer(cfg, a.kepfajl)
    elif a.mod == "elo":
        mod_elo(cfg, a.kepfajl)
    else:
        mod_szerver(cfg, a.port, a.kep or a.kepfajl)


if __name__ == "__main__":
    main()
