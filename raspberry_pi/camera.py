#!/usr/bin/env python3
"""Kamera-modul a robotcella látórendszeréhez (Raspberry Pi 5 + Camera Module 3).

Két szerepe van:
  1. Modulként (from camera import Kamera) a többi program ezzel készít képet:
     teljes látómező, fix fókusz, rögzített expozíció és fehéregyensúly.
  2. Parancssori segédeszközként a kamera beállításához:

     python camera.py info        – a kamera adatai, a választott mód és a látómező ellenőrzése
     python camera.py auto        – automatikus fókusz/expozíció/fehéregyensúly, az értékek kiírása
     python camera.py fokusz      – fókuszpásztázás élességméréssel, a legélesebb állás kiírása
     python camera.py foto [N]    – N kép mentése a rögzített beállításokkal a kepek/ mappába

A rögzített értékek a config.yaml "kamera" szakaszában vannak.
"""
import argparse
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

KONFIG_UT = Path(__file__).with_name("config.yaml")
KEP_MAPPA = Path(__file__).with_name("kepek")


def konfig_betolt(ut=KONFIG_UT):
    with open(ut, encoding="utf-8") as f:
        return yaml.safe_load(f)


def elesseg(kep, arany=0.5):
    """Élességmérték: a Laplace-szűrt kép varianciája a kép középső részén.
    Minél nagyobb, annál élesebb. Csak azonos jelenetre mért értékek hasonlíthatók össze."""
    h, w = kep.shape[:2]
    dh, dw = int(h * arany / 2), int(w * arany / 2)
    kozep = kep[h // 2 - dh:h // 2 + dh, w // 2 - dw:w // 2 + dw]
    szurke = cv2.cvtColor(kozep, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(szurke, cv2.CV_64F).var())


class Kamera:
    """Picamera2 köré épített kamera, rögzített beállításokkal.

    A kép BGR sorrendű numpy tömb (a Picamera2 "RGB888" formátuma
    a memóriában B, G, R sorrendű), így közvetlenül használható OpenCV-vel.
    """

    def __init__(self, beall: dict, rogzitett: bool = True):
        from picamera2 import Picamera2
        from libcamera import controls

        self._c = controls
        self.beall = beall
        self.cam = Picamera2()
        self.erzekelo_modok = self.cam.sensor_modes  # csak indítás előtt kérdezhető le

        fo = tuple(beall["felbontas"])
        mod = tuple(beall["erzekelo_mod"])
        try:
            # Újabb Picamera2: az érzékelőmódot a "sensor" paraméter rögzíti.
            cfg = self.cam.create_video_configuration(
                main={"size": fo, "format": "RGB888"},
                sensor={"output_size": mod, "bit_depth": 10},
                buffer_count=4)
        except TypeError:
            # Régebbi Picamera2: a nyers kép méretével választjuk ki a módot.
            cfg = self.cam.create_video_configuration(
                main={"size": fo, "format": "RGB888"},
                raw={"size": mod},
                buffer_count=4)
        self.cam.configure(cfg)
        self.cam.start()
        time.sleep(0.5)
        if rogzitett:
            self.rogzit()

    # ---- életciklus -------------------------------------------------------
    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.leallit()

    def leallit(self):
        try:
            self.cam.stop()
        finally:
            self.cam.close()

    # ---- beállítások -----------------------------------------------------
    def eldob(self, n: int = 4):
        """Néhány képkocka eldobása, hogy egy beállításváltás biztosan érvényesüljön."""
        for _ in range(n):
            self.cam.capture_metadata()

    def rogzit(self):
        """A config.yaml-ban megadott fix fókusz, expozíció, erősítés és fehéregyensúly."""
        b = self.beall
        exp = int(b["expozicio_us"])
        keret = max(33333, exp + 2000)        # a képidő ne korlátozza az expozíciót
        self.cam.set_controls({
            "AfMode": self._c.AfModeEnum.Manual,
            "LensPosition": float(b["fokusz_dioptria"]),
            "AeEnable": False,
            "ExposureTime": exp,
            "AnalogueGain": float(b["erosites"]),
            "AwbEnable": False,
            "ColourGains": tuple(float(x) for x in b["szinerosites"]),
            "FrameDurationLimits": (keret, keret),
        })
        self.eldob(6)

    def automatikus(self, fokusz: bool = True) -> dict:
        """Automatikus expozíció és fehéregyensúly (és fókusz), majd a beállt értékek kiolvasása."""
        self.cam.set_controls({"AeEnable": True, "AwbEnable": True,
                               "FrameDurationLimits": (33333, 33333)})
        af_ok = None
        if fokusz:
            self.cam.set_controls({"AfMode": self._c.AfModeEnum.Auto})
            af_ok = self.cam.autofocus_cycle()
        time.sleep(2.0)                        # az AE/AWB beállásának ideje
        self.eldob(10)
        md = self.cam.capture_metadata()
        return {
            "fokusz_dioptria": round(float(md.get("LensPosition", float("nan"))), 2),
            "expozicio_us": int(md["ExposureTime"]),
            "erosites": round(float(md["AnalogueGain"]), 2),
            "szinerosites": [round(float(g), 3) for g in md["ColourGains"]],
            "af_sikeres": af_ok,
        }

    def fokusz_tartomany(self):
        lo, hi, _ = self.cam.camera_controls["LensPosition"]
        return float(lo), float(hi)

    def fokusz_pasztazas(self, tol: float, ig: float, lepes: float):
        """A lencse végigléptetése; minden állásban élességmérés. [(dioptria, élesség), ...]"""
        self.cam.set_controls({"AfMode": self._c.AfModeEnum.Manual})
        # a lencse a kezdőállásba egy nagyobb ugrással megy: itt hosszabban várunk,
        # különben az első mérés még a mozgó lencséről készül (túl kicsi élesség)
        self.cam.set_controls({"LensPosition": float(tol)})
        self.eldob(20)
        eredmeny = []
        for lp in np.arange(tol, ig + 1e-6, lepes):
            self.cam.set_controls({"LensPosition": float(lp)})
            self.eldob(6)                      # a lencse mozgásának ideje
            kep, _ = self.kep()
            eredmeny.append((round(float(lp), 3), elesseg(kep)))
        return eredmeny

    # ---- képkészítés -----------------------------------------------------
    def kep(self):
        """Egy FRISS kép (a hívás után indult képkocka) és a hozzá tartozó metaadatok."""
        try:
            req = self.cam.capture_request(flush=True)
        except TypeError:                      # régebbi Picamera2, nincs flush paraméter
            self.eldob(2)
            req = self.cam.capture_request()
        try:
            kep = req.make_array("main")
            md = req.get_metadata()
        finally:
            req.release()
        return kep, md


# ======================================================================
#  Parancssori segédeszközök
# ======================================================================
def parancs_info(beall):
    with Kamera(beall, rogzitett=False) as k:
        prop = k.cam.camera_properties
        print(f"Kamera: {prop.get('Model')}, érzékelő: {prop.get('PixelArraySize')}")
        print("Érzékelőmódok:")
        for m in k.erzekelo_modok:
            print(f"   {m['size']}  {m['fps']:.1f} fps  kivágás: {m['crop_limits']}")
        cfg = k.cam.camera_configuration()
        print(f"Választott mód: {cfg['sensor']}, kimeneti kép: {cfg['main']['size']}")
        _, md = k.kep()
        crop = md.get("ScalerCrop")
        teljes = prop.get("PixelArraySize")
        print(f"ScalerCrop (a kép forrásterülete az érzékelőn): {crop}")
        if crop and teljes and crop[2] >= teljes[0] - 16:
            print("OK: a teljes látómezőt használja.")
        else:
            print("FIGYELEM: a kép kivágott területből készül! Ellenőrizd az erzekelo_mod értékét.")
        print(f"Fókusztartomány (dioptria): {k.fokusz_tartomany()}")


def parancs_auto(beall):
    with Kamera(beall, rogzitett=False) as k:
        print("Automatikus fókusz, expozíció és fehéregyensúly... (kb. 5 s)")
        e = k.automatikus(fokusz=True)
    print(f"Autofókusz sikeres: {e.pop('af_sikeres')}")
    lp = e["fokusz_dioptria"]
    if lp and lp > 0:
        print(f"Becsült tárgytávolság: {1 / lp:.2f} m")
    print("\nMásold be ezeket a config.yaml 'kamera' szakaszába:\n")
    print(f"  fokusz_dioptria: {e['fokusz_dioptria']}")
    print(f"  expozicio_us: {e['expozicio_us']}")
    print(f"  erosites: {e['erosites']}")
    print(f"  szinerosites: {e['szinerosites']}")
    if e["erosites"] > 2.5:
        print("\nTipp: nagy az erősítés (zajos kép). Több fénnyel jobb lesz.")


def parancs_fokusz(beall, durva=0.5, finom=0.05):
    with Kamera(beall, rogzitett=False) as k:
        k.cam.set_controls({"AeEnable": True, "AwbEnable": True})
        time.sleep(1.5)                        # az AE/AWB beállásának ideje
        lo, hi = k.fokusz_tartomany()
        print(f"1. durva pásztázás {lo:.1f}–{hi:.1f} dioptria, {durva} lépéssel...")
        d = k.fokusz_pasztazas(lo, hi, durva)
        legjobb = max(d, key=lambda t: t[1])[0]
        tol, ig = max(lo, legjobb - durva), min(hi, legjobb + durva)
        print(f"2. finom pásztázás {tol:.2f}–{ig:.2f} dioptria, {finom} lépéssel...")
        f = k.fokusz_pasztazas(tol, ig, finom)
    maxe = max(e for _, e in f)
    for lp, e in f:
        print(f"   {lp:5.2f} dpt  {'#' * int(40 * e / maxe):<40} {e:8.1f}")
    lp, e = max(f, key=lambda t: t[1])
    tav = f"{1 / lp:.2f} m" if lp > 0 else "végtelen"
    print(f"\nLegélesebb: {lp:.2f} dioptria (kb. {tav}).")
    print(f"Írd a config.yaml-ba:  fokusz_dioptria: {lp:.2f}")


def parancs_foto(beall, db, kozt):
    KEP_MAPPA.mkdir(exist_ok=True)
    with Kamera(beall, rogzitett=True) as k:
        for i in range(db):
            kep, md = k.kep()
            nev = KEP_MAPPA / f"{datetime.now():%Y%m%d_%H%M%S}_{i:02d}.png"
            cv2.imwrite(str(nev), kep)
            print(f"{nev.name}: élesség {elesseg(kep):7.1f}, átlagos fényerő {kep.mean():5.1f}/255, "
                  f"expozíció {md.get('ExposureTime')} µs, fókusz {md.get('LensPosition', float('nan')):.2f}")
            if i < db - 1:
                time.sleep(kozt)


def main():
    p = argparse.ArgumentParser(description="Kamerabeállító segédeszköz")
    p.add_argument("parancs", choices=["info", "auto", "fokusz", "foto"])
    p.add_argument("db", nargs="?", type=int, default=1, help="képek száma (foto)")
    p.add_argument("--kozt", type=float, default=1.0, help="szünet a képek között, s (foto)")
    a = p.parse_args()
    beall = konfig_betolt()["kamera"]
    if a.parancs == "info":
        parancs_info(beall)
    elif a.parancs == "auto":
        parancs_auto(beall)
    elif a.parancs == "fokusz":
        parancs_fokusz(beall)
    else:
        parancs_foto(beall, a.db, a.kozt)


if __name__ == "__main__":
    main()
