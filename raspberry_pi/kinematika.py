#!/usr/bin/env python3
"""Elérhetőség-ellenőrzés: ugyanaz a számítás, mint a PLC FC_InverzKinematika-ja.

A Pi csak olyan darabot adhat át, amelyet a robot el is ér: az ESP32 a
tartományon kívüli célszöget elutasítja (hibakód 2). A csuklókorlátok a
valódi roboton mért értékek (firmware v1.3b óta a J3 alsó határa 8,1°).
A méreteknek egyezniük kell a PLC FC_InverzKinematika konstansaival –
módosításkor mindkét helyen át kell írni!

  python kinematika.py            – ellenőrző számpéldák
  python kinematika.py 170 60 20  – egy pont (x, y, z mm-ben)
"""
import math
import sys

L, A0, H0, AE, DE = 120.0, 0.0, 150.0, 32.5, 40.0     # mm (H0: 11. 22. óta 150, a talapzat +10 mm)
G_MIN, G_MAX = 30.0, 145.0                             # könyökszög γ = 180 − θ2 − θ3
LIM = {1: (-100.0, 100.0), 2: (-10.0, 110.0), 3: (8.1, 120.0)}   # fok, mért (v1.3b)
MARGIN = 2.0                                           # fok ráhagyás minden korlátnál


def ik_ok(x, y, z):
    """(szögek vagy None, ok). Az ok üres, ha elérhető; különben röviden, miért nem."""
    t1 = math.degrees(math.atan2(y, x))
    rho = math.hypot(x, y) - A0 - AE
    zeta = z + DE - H0
    D = math.hypot(rho, zeta)
    if D >= 2 * L:
        return None, "tul messze"
    phi, beta = math.atan2(zeta, rho), math.acos(D / (2 * L))
    t2, t3 = math.degrees(phi + beta), math.degrees(beta - phi)
    g = 180.0 - t2 - t3
    for i, t in ((1, t1), (2, t2), (3, t3)):
        lo, hi = LIM[i]
        if not lo + MARGIN <= t <= hi - MARGIN:
            return None, f"theta{i} = {t:.1f} fok"
    if not G_MIN + MARGIN <= g <= G_MAX - MARGIN:
        return None, f"konyok = {g:.1f} fok"
    return (t1, t2, t3), ""


def ik(x, y, z):
    """None, ha nem elérhető; különben (θ1, θ2, θ3) fokban (az átadó leírás függvénye)."""
    return ik_ok(x, y, z)[0]


def fk(t1, t2, t3):
    """Előre kinematika: csuklószögekből a TCP (x, y, z) mm-ben (ellenőrzéshez)."""
    phi = math.radians(t2 - t3) / 2
    beta = math.radians(t2 + t3) / 2
    D = 2 * L * math.cos(beta)
    r = D * math.cos(phi) + A0 + AE
    z = D * math.sin(phi) + H0 - DE
    a = math.radians(t1)
    return r * math.cos(a), r * math.sin(a), z


if __name__ == "__main__":
    if len(sys.argv) == 4:
        x, y, z = map(float, sys.argv[1:])
        sz, ok = ik_ok(x, y, z)
        print(f"({x}; {y}; {z}) mm -> " + (f"θ = {sz[0]:.2f}°; {sz[1]:.2f}°; {sz[2]:.2f}°" if sz
                                            else f"NEM elérhető ({ok})"))
    else:
        sz = ik(170, 60, 20)
        print("ik(170, 60, 20) =", tuple(round(v, 2) for v in sz), " (várt: 19.44; 12.53; 75.21)")
        print("fk vissza       =", tuple(round(v, 2) for v in fk(*sz)))
        print("parkolás (−98; 108; 10,1) TCP =", tuple(round(v, 1) for v in fk(-98, 108, 10.1)))
        for z in (0, 20, 25, 30):
            r_ok = [r for r in range(0, 300) if ik(r, 0, z)]
            print(f"z = {z:2d} mm: elérhető r = {min(r_ok)} … {max(r_ok)} mm (θ1 = 0°, ráhagyással)")
