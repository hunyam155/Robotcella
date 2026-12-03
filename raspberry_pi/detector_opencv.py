"""Klasszikus OpenCV-felismerő: HSV-színszűrés → kontúr → méret- és alakellenőrzés.

Cserélhető felismerő: a többi program csak ezt látja:
    det = Detektor(cfg, roi_maszk=..., px_per_mm=...)
    talalatok = det.detect(kep)          # list[Detection], pixelben
A pixel → mm átváltás NEM itt van, hanem a calib.py-ban.

Lépések (a dolgozatba):
  1. enyhe elmosás (zaj ellen), BGR → HSV
  2. színenként küszöbölés (cella.yaml: szinek), csak a munkaterületen belül
  3. morfológiai nyitás (apró pöttyök) és zárás (rések)
  4. külső kontúrok; szűrés terület (a várt mérethez képest) és tömörség szerint
  5. középpont a nyomatékokból, szög a minAreaRect-ből (csak a hatszögnél)
"""
from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np


@dataclass
class Detection:
    class_id: int                 # 0..n (cella.yaml: darabok)
    confidence: float             # 0..1
    cx_px: float                  # a folt középpontja, pixel
    cy_px: float
    angle_deg: float              # -180..180 (körnél 0)
    nev: str = ""
    kontur: Optional[np.ndarray] = field(default=None, repr=False)   # N×2 pixel (a pontos mm-hez)


def _kernel(n):
    n = max(1, int(n))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (n, n))


def _savos(x, also, felso, szel):
    """1, ha also ≤ x ≤ felso; a határokon kívül 'szel' távolságon belül lineárisan 0-ra csökken."""
    if also <= x <= felso:
        return 1.0
    d = also - x if x < also else x - felso
    return float(max(0.0, 1.0 - d / szel))


class Detektor:
    def __init__(self, cfg: dict, roi_maszk=None, px_per_mm=None):
        self.f = cfg["felismero"]
        self.szinek = cfg["szinek"]
        self.darabok = cfg["darabok"]
        self.roi = roi_maszk
        # px_per_mm: szám (az asztal szintjén) vagy {class_id: lépték a darab tetején}
        alap = px_per_mm if isinstance(px_per_mm, (int, float)) else self.f.get("px_per_mm", 2.2)
        self.leptek = {d["id"]: (px_per_mm.get(d["id"], alap) if isinstance(px_per_mm, dict) else alap)
                       for d in self.darabok}

    # ------------------------------------------------------------------
    def szin_maszk(self, hsv, szin):
        m = np.zeros(hsv.shape[:2], np.uint8)
        for t in self.szinek[szin]:
            m |= cv2.inRange(hsv, np.array(t[:3], np.uint8), np.array(t[3:], np.uint8))
        if self.roi is not None:
            m &= self.roi
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, _kernel(self.f.get("nyitas_px", 5)))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, _kernel(self.f.get("zaras_px", 9)))
        return m

    def vart_terulet_px(self, d):
        s = self.leptek[d["id"]]
        a = d["meret_mm"]
        mm2 = np.pi * a * a / 4 if d["alak"] == "kor" else np.sqrt(3) / 2 * a * a
        return mm2 * s * s

    # ------------------------------------------------------------------
    def detect(self, frame) -> list:
        """Az összes felismert darab, konfidencia szerint csökkenő sorrendben."""
        e = int(self.f.get("elmosas_px", 5)) | 1
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (e, e), 0), cv2.COLOR_BGR2HSV)
        talalatok = []
        maszkok = {}
        for d in self.darabok:
            if d["szin"] not in maszkok:
                maszkok[d["szin"]] = self.szin_maszk(hsv, d["szin"])
            konturok, _ = cv2.findContours(maszkok[d["szin"]], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            vart = self.vart_terulet_px(d)
            for k in konturok:
                A = cv2.contourArea(k)
                arany = A / vart
                if not self.f["terulet_min"] <= arany <= self.f["terulet_max"]:
                    continue
                burok = cv2.contourArea(cv2.convexHull(k))
                tomor = A / burok if burok > 0 else 0
                if tomor < self.f["tomorseg_min"]:
                    continue
                # konfidencia: mennyire „szép” a folt (méret és tömörség)
                k_terulet = _savos(arany, 0.85, 1.6, 0.6)
                k_tomor = _savos(tomor, 0.95, 1.0, 0.10)
                konf = round(float(np.sqrt(k_terulet * k_tomor)), 3)
                M = cv2.moments(k)
                cx, cy = M["m10"] / M["m00"], M["m01"] / M["m00"]
                szog = 0.0
                if d["alak"] == "hatszog":
                    (_, _), (_, _), a = cv2.minAreaRect(k)
                    szog = float(((a + 30) % 60) - 30)          # a hatszög 60°-onként ismétlődik
                talalatok.append(Detection(d["id"], konf, float(cx), float(cy), szog, d["nev"],
                                           k.reshape(-1, 2).astype(np.float64)))
        talalatok.sort(key=lambda t: -t.confidence)
        self.utolso_maszkok = maszkok          # a hangoláshoz / ábrákhoz
        return talalatok
