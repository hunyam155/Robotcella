# -*- coding: utf-8 -*-
"""A 6. fejezet inverz kinematikájának numerikus ellenőrzése.

A direkt kinematikával (64 bites lebegőpontos számítás) véletlen csuklószögekből
TCP-pontokat számolunk, ezekre lefuttatjuk az inverz kinematikát a PLC REAL
típusának megfelelő 32 bites pontossággal (ugyanazokkal a lépésekkel, mint az
SCL-függvény), végül a kapott szögekből ismét kiszámítjuk a pozíciót.
"""
import numpy as np

L, A0, H0, AE, DE = 120.0, 0.0, 140.0, 32.5, 40.0     # mm, a 6.1. alfejezet táblázata szerint
N_FL, MU, I = 200, 16, 89 / 20                         # lépés/fordulat, mikrolépés, áttétel


def fk(t1, t2, t3):
    """Direkt kinematika: csuklószögek [rad] -> TCP (x, y, z) [mm]."""
    r = A0 + L * np.cos(t2) + L * np.cos(t3) + AE
    z = H0 + L * np.sin(t2) - L * np.sin(t3) - DE
    return r * np.cos(t1), r * np.sin(t1), z


def ik(x, y, z, dt=np.float32):
    """Inverz kinematika, a megadott lebegőpontos pontossággal."""
    x, y, z = dt(x), dt(y), dt(z)
    t1 = np.arctan2(y, x)
    r = np.sqrt(x * x + y * y)
    rho = r - dt(A0) - dt(AE)
    zeta = z + dt(DE) - dt(H0)
    D = np.sqrt(rho * rho + zeta * zeta)
    phi = np.arctan2(zeta, rho)
    beta = np.arccos(D / (dt(2) * dt(L)))
    return t1, phi + beta, beta - phi


rng = np.random.default_rng(1)
n = 100_000
t1 = np.radians(rng.uniform(-100, 100, n))     # a talapzat tartománya
t2 = np.radians(rng.uniform(-20, 160, n))      # bővebb, mint a 120°-os tényleges tartomány
t3 = np.radians(rng.uniform(-60, 120, n))
ok = (np.degrees(np.pi - t2 - t3) > 20) & (np.degrees(np.pi - t2 - t3) < 170)   # könyökszög-korlát
ok &= A0 + L * np.cos(t2) + L * np.cos(t3) + AE > 5.0   # a TCP a forgástengely előtt van (r > 0)
t1, t2, t3 = t1[ok], t2[ok], t3[ok]
x, y, z = fk(t1, t2, t3)

s1, s2, s3 = ik(x, y, z)
x2, y2, z2 = fk(s1.astype(float), s2.astype(float), s3.astype(float))
dang = np.degrees(np.max(np.abs(np.stack([s1 - t1, s2 - t2, s3 - t3]))))
dpos = np.max(np.sqrt((x2 - x) ** 2 + (y2 - y) ** 2 + (z2 - z) ** 2))
print(f'pontok: {t1.size}, max. szöghiba: {dang:.2e} fok, max. pozícióhiba: {dpos:.2e} mm (REAL)')
s1, s2, s3 = ik(x, y, z, dt=np.float64)
x2, y2, z2 = fk(s1, s2, s3)
print(f'64 bites pontossággal max. pozícióhiba: {np.max(np.sqrt((x2-x)**2+(y2-y)**2+(z2-z)**2)):.2e} mm')

# számpélda: TCP célpont x = 170, y = 60, z = 20 mm
x0, y0, z0 = 170.0, 60.0, 20.0
s1, s2, s3 = ik(x0, y0, z0, dt=np.float64)
n_deg = N_FL * MU * I / 360
th = np.degrees([s1, s2, s3])
print('pelda: theta = ' + ', '.join(f'{t:.2f}' for t in th) + f' fok, gamma = {180 - th[1] - th[2]:.2f} fok')
print('  visszaszamolva: ' + ', '.join(f'{c:.3f}' for c in fk(s1, s2, s3)) + ' mm')
print('  mikrolepes a nullhelyzettol: ' + ', '.join(f'{t * n_deg:.0f}' for t in th))
# egy mikrolépés hatása a csuklóponton
d = np.radians(1 / n_deg)
for k, (a, b) in enumerate([(d, 0), (0, d)]):
    dr = L * (np.cos(s2 + a) - np.cos(s2)) + L * (np.cos(s3 + b) - np.cos(s3))
    dz = L * (np.sin(s2 + a) - np.sin(s2)) - L * (np.sin(s3 + b) - np.sin(s3))
    print(f'  1 mikrolepes a {k + 2}. csuklon -> {np.hypot(dr, dz) * 1000:.1f} um')
print(f'  legnagyobb vizszintes eleres az asztal sikjaban: {AE + np.sqrt((2 * L) ** 2 - (DE - H0) ** 2):.1f} mm')
