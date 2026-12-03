#!/usr/bin/env python3
"""Belső kamerakalibráció ChArUco táblával (a fejlesztési terv 3. lépése).

Előfeltétel: a kamera VÉGLEGES helyén van, a fókusz, az expozíció és a
fehéregyensúly a config.yaml-ban rögzítve (camera.py fokusz / auto).
A kalibráció csak ezekhez a beállításokhoz érvényes: ha a fókuszt vagy a
felbontást később megváltoztatod, újra kell csinálni.

  python calib_belso.py gyujt [--db 25]
      Képeket gyűjt, miközben a táblát a kamera alatt mozgatod. Csak akkor
      ment, ha a tábla jól látszik, NEM mozog (nincs bemozdulás), és új
      helyzetben van az előző mentéshez képest. A sorok mutatják, a kép
      mely részeit fedted már le (3 × 3-as rács).

  python calib_belso.py szamol [--kihagy]
      Kiszámolja a kameramátrixot és a torzítási együtthatókat, kiírja a
      visszavetítési hibát (cél: < 0,5 px), és elmenti:
        calib_belso.npz               – a kalibráció (a többi program ezt tölti be)
        debug/kalib_hibak.csv         – képenkénti hiba (a dolgozathoz)
        debug/torzitas_elotte_utana.png – előtte–utána ábra (a dolgozathoz)
      --kihagy: a kiugróan rossz képeket elhagyja, és újraszámol.
"""
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

MAPPA = Path(__file__).parent
KEP_MAPPA = MAPPA / "kalib_kepek"
DEBUG = MAPPA / "debug"
MIN_SAROK = 12          # ennél kevesebb sarokkal a kép nem kerül be (a 24-ből)
NYUGALOM_PX = 1.0       # két egymás utáni kép között a sarkok max. elmozdulása
UJ_HELYZET_PX = 60      # ennyivel kell elmozdulnia a táblának az előző mentéshez képest


def konfig():
    with open(MAPPA / "config.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def tabla_es_detektor(k):
    c = k["charuco"]
    szotar = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, c["szotar"]))
    tabla = cv2.aruco.CharucoBoard((c["oszlop"], c["sor"]), float(c["negyzet_mm"]),
                                   float(c["marker_mm"]), szotar)
    return tabla, cv2.aruco.CharucoDetector(tabla)


def detektal(detektor, kep):
    szurke = cv2.cvtColor(kep, cv2.COLOR_BGR2GRAY) if kep.ndim == 3 else kep
    sarkok, idk, _, _ = detektor.detectBoard(szurke)
    if idk is None or len(idk) == 0:
        return None, None
    return sarkok.reshape(-1, 2), idk.flatten()


def racs_szoveg(racs):
    return " / ".join("".join("#" if v else "." for v in sor) for sor in racs)


# ======================================================================
def gyujt(db):
    from camera import Kamera
    k = konfig()
    _, det = tabla_es_detektor(k)
    KEP_MAPPA.mkdir(exist_ok=True)
    meglevo = sorted(KEP_MAPPA.glob("*.png"))
    if meglevo:
        print(f"Figyelem: a kalib_kepek/ mappában már van {len(meglevo)} kép; az újak hozzáadódnak.")
    w, h = k["kamera"]["felbontas"]
    racs = np.zeros((3, 3), dtype=bool)
    elozo_mentett = None      # {id: (x, y)}
    elozo_kep = None
    mentve = 0
    print("Mozgasd lassan a táblát a kamera alatt: a kép minden részébe (sarkok, szélek!),")
    print("néha döntsd meg 20–30°-kal. Minden új helyzetben tartsd egy pillanatig mozdulatlanul.\n")
    with Kamera(k["kamera"]) as kam:
        while mentve < db:
            kep, _ = kam.kep()
            sarkok, idk = detektal(det, kep)
            n = 0 if idk is None else len(idk)
            if n < MIN_SAROK:
                print(f"\r  tábla: {n:2d} sarok – nem látszik eléggé            ", end="", flush=True)
                elozo_kep = None
                continue
            akt = dict(zip(idk.tolist(), map(tuple, sarkok)))
            # 1) nyugalom: az előző képkockához képest ne mozogjon
            if elozo_kep is not None:
                kozos = set(akt) & set(elozo_kep)
                mozgas = max(np.hypot(*np.subtract(akt[i], elozo_kep[i])) for i in kozos) if kozos else 99
            else:
                mozgas = 99
            elozo_kep = akt
            if mozgas > NYUGALOM_PX:
                print(f"\r  tábla: {n:2d} sarok – tartsd mozdulatlanul…            ", end="", flush=True)
                continue
            # 2) új helyzet: az előző mentéshez képest mozduljon el
            if elozo_mentett is not None:
                kozos = set(akt) & set(elozo_mentett)
                elter = np.mean([np.hypot(*np.subtract(akt[i], elozo_mentett[i])) for i in kozos]) if kozos else 999
                if elter < UJ_HELYZET_PX:
                    print(f"\r  tábla: {n:2d} sarok – vidd új helyre / döntsd meg      ", end="", flush=True)
                    continue
            nev = KEP_MAPPA / f"charuco_{datetime.now():%Y%m%d_%H%M%S}_{len(meglevo) + mentve + 1:03d}.png"
            cv2.imwrite(str(nev), kep)
            mentve += 1
            elozo_mentett = akt
            for x, y in sarkok:
                racs[min(int(3 * y / h), 2), min(int(3 * x / w), 2)] = True
            print(f"\r[{mentve:2d}/{db}] mentve: {nev.name}, {n} sarok | lefedettség: {racs_szoveg(racs)}")
            time.sleep(0.5)
    if not racs.all():
        print("\nFigyelem: a kép néhány része (.) még nincs lefedve. Futtasd újra, és vidd oda a táblát.")
    print("\nKész. Következő: python calib_belso.py szamol")


# ======================================================================
def kalibral(tabla, adatok, meret):
    obj = [a[1] for a in adatok]
    img = [a[2] for a in adatok]
    rms, K, dist, rv, tv = cv2.calibrateCamera(obj, img, meret, None, None)
    hibak = []
    for (nev, o, i), r, t in zip(adatok, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, dist)
        hibak.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return rms, K, dist, hibak


def szamol(kihagy):
    k = konfig()
    tabla, det = tabla_es_detektor(k)
    fajlok = sorted(KEP_MAPPA.glob("*.png"))
    if not fajlok:
        raise SystemExit("Nincs kép a kalib_kepek/ mappában. Előbb: python calib_belso.py gyujt")
    adatok, meret = [], None
    for f in fajlok:
        kep = cv2.imread(str(f))
        meret = (kep.shape[1], kep.shape[0])          # (szélesség, magasság)!
        sarkok, idk = detektal(det, kep)
        if idk is None or len(idk) < MIN_SAROK:
            print(f"  kihagyva (kevés sarok): {f.name}")
            continue
        obj, img = tabla.matchImagePoints(sarkok.reshape(-1, 1, 2), idk.reshape(-1, 1))
        adatok.append((f.name, obj.astype(np.float32), img.astype(np.float32)))
    if len(adatok) < 10:
        raise SystemExit(f"Csak {len(adatok)} használható kép van; legalább 10 kell (ajánlott 20–30).")

    rms, K, dist, hibak = kalibral(tabla, adatok, meret)
    if kihagy:
        hatar = max(1.0, 3 * float(np.median(hibak)))
        jo = [a for a, e in zip(adatok, hibak) if e <= hatar]
        if len(jo) < len(adatok) and len(jo) >= 10:
            print(f"  {len(adatok) - len(jo)} kiugró kép elhagyva (hiba > {hatar:.2f} px), újraszámolás…")
            adatok = jo
            rms, K, dist, hibak = kalibral(tabla, adatok, meret)

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    hfov = 2 * np.degrees(np.arctan(meret[0] / (2 * fx)))
    vfov = 2 * np.degrees(np.arctan(meret[1] / (2 * fy)))
    print(f"\nFelhasznált képek: {len(adatok)}, képméret: {meret[0]} x {meret[1]}")
    print(f"Visszavetítési hiba (RMS): {rms:.3f} px  ->  {'MEGFELELŐ (< 0,5 px)' if rms < 0.5 else 'NAGY – lásd a tippeket lent'}")
    print(f"fx = {fx:.1f}, fy = {fy:.1f} px   cx = {cx:.1f}, cy = {cy:.1f} px")
    print(f"Látószög ebből: {hfov:.1f}° x {vfov:.1f}° (Camera Module 3 normál: kb. 66° x 41°)")
    print(f"Torzítás (k1, k2, p1, p2, k3): {np.round(dist.ravel(), 4).tolist()}")

    np.savez(MAPPA / "calib_belso.npz", K=K, dist=dist, kepmeret=np.array(meret), rms=rms,
             kepek=len(adatok), datum=str(datetime.now()))
    DEBUG.mkdir(exist_ok=True)
    with open(DEBUG / "kalib_hibak.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f, delimiter=";")
        wr.writerow(["kep", "sarkok", "hiba_px"])
        for (nev, o, _), e in zip(adatok, hibak):
            wr.writerow([nev, len(o), f"{e:.4f}".replace(".", ",")])

    # előtte–utána ábra: a legutolsó kép (vagy a munkaterületről készült kép, ha van)
    munkater = sorted((MAPPA / "kepek").glob("*.png")) if (MAPPA / "kepek").exists() else []
    forras = munkater[-1] if munkater else fajlok[-1]
    kep = cv2.imread(str(forras))
    uj_K, _ = cv2.getOptimalNewCameraMatrix(K, dist, meret, 0)
    korr = cv2.undistort(kep, K, dist, None, uj_K)
    for im, felirat in ((kep, "eredeti"), (korr, "torzitaskorrekcio utan")):
        cv2.putText(im, felirat, (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 0, 255), 3)
    cv2.imwrite(str(DEBUG / "torzitas_elotte_utana.png"), np.hstack([kep, korr]))

    print("\nMentve: calib_belso.npz, debug/kalib_hibak.csv, debug/torzitas_elotte_utana.png")
    if rms >= 0.5:
        print("Tippek: legyen a tábla sík és merev; fix fókusz; ne mozogjon mentéskor;")
        print("        több kép a kép sarkaiban és széleinél; próbáld a --kihagy kapcsolóval.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Belső kalibráció ChArUco táblával")
    p.add_argument("parancs", choices=["gyujt", "szamol"])
    p.add_argument("--db", type=int, default=25, help="gyűjtendő képek száma")
    p.add_argument("--kihagy", action="store_true", help="kiugró képek elhagyása")
    a = p.parse_args()
    gyujt(a.db) if a.parancs == "gyujt" else szamol(a.kihagy)
