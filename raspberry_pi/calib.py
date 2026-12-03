#!/usr/bin/env python3
"""Külső kalibráció a 4 sarokmarkerből, és a pixel → mm átváltás (robotkoordináta).

A belső kalibráció (calib_belso.npz) megadja a kamera „belsejét” (fókusztáv,
torzítás). Ez a program a 4 markerből kiszámolja, HOL áll a kamera a robothoz
képest (solvePnP), és elmenti: calib.npz.

  python calib.py              – új kép a kamerával, kalibráció, eredmény kiírása
  python calib.py kep.png      – ugyanez egy meglévő képpel
  python calib.py ellenoriz    – a markerek most is a kalibrált helyükön vannak-e

Mentett ábra: debug/kulso_kalib.png (50 mm-es rács a munkaterületen, a robot
tengelyei, a markerek – a dolgozat ábrájához is jó).

A többi program a Kalibracio osztályt használja:
    kal = Kalibracio.betolt()
    xy = kal.pixel_sikra(pontok_px, z_mm)      # látósugár és a z magasságú sík metszése
A pixel → mm átváltás KIZÁRÓLAG itt van (a felismerő csak pixelben dolgozik).
"""
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from beallitasok import konfig

MAPPA = Path(__file__).parent
DEBUG = MAPPA / "debug"
BELSO = MAPPA / "calib_belso.npz"
KULSO = MAPPA / "calib.npz"


# ----------------------------------------------------------------------
#  Markerek
# ----------------------------------------------------------------------
def marker_detektor():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX   # sarkok tört pixel pontossággal
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)


def markerek_keresese(kep, detektor=None):
    """{id: sarkok (4×2, pixel)} a 0–3 ID-jű markerekre."""
    detektor = detektor or marker_detektor()
    szurke = cv2.cvtColor(kep, cv2.COLOR_BGR2GRAY) if kep.ndim == 3 else kep
    sarkok, idk, _ = detektor.detectMarkers(szurke)
    if idk is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(np.float64)
            for i, c in zip(idk.flatten(), sarkok) if 0 <= int(i) <= 3}


def kozeppont(c):
    """A marker középpontja = az átlók metszéspontja (perspektívában ez a pontos közép)."""
    p1, p2, p3, p4 = c
    d1, d2 = p3 - p1, p4 - p2
    A = np.array([d1, -d2]).T
    try:
        s = np.linalg.solve(A, p2 - p1)[0]
        return p1 + s * d1
    except np.linalg.LinAlgError:
        return c.mean(axis=0)


def _torzitas_mentesites(px, K, dist):
    """Pixel → normalizált (torzításmentes) képkoordináta, konvergenciáig iterálva."""
    px = np.asarray(px, np.float64).reshape(-1, 1, 2)
    krit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-8)
    if hasattr(cv2, "undistortPointsIter"):                     # OpenCV 4.x
        n = cv2.undistortPointsIter(px, K, dist, None, None, krit)
    else:                                                       # OpenCV 5.x
        try:
            n = cv2.undistortPoints(px, K, dist, R=None, P=None, criteria=krit)
        except (TypeError, cv2.error):
            n = cv2.undistortPoints(px, K, dist)
    return n.reshape(-1, 2)


def kor_illesztes(p):
    """Legkisebb négyzetes kör (Kåsa-módszer): (középpont, sugár)."""
    x, y = p[:, 0], p[:, 1]
    A = np.column_stack([2 * x, 2 * y, np.ones_like(x)])
    a, b, c = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
    return np.array([a, b]), float(np.sqrt(max(c + a * a + b * b, 0.0)))


def hatszog_illesztes(p, c0, lepes=0.5):
    """Szabályos hatszög illesztése pontokra: (középpont, fél laptávolság, szög fok).

    Minden φ elforgatásra (0…60°, 'lepes' fokonként) minden pontot a hozzá legközelebbi
    oldalhoz rendelünk; az oldal egyenlete n·p = n·c + a, ami a középpontban (c) és a
    fél laptávolságban (a) LINEÁRIS → legkisebb négyzetek. A legkisebb hibájú φ nyer."""
    legjobb = None
    for fi in np.radians(np.arange(-30.0, 30.0, lepes)):
        c = np.asarray(c0, np.float64)
        for _ in range(2):
            d = p - c
            alfa = np.arctan2(d[:, 1], d[:, 0])
            k = np.round((alfa - fi) / (np.pi / 3))
            n = np.column_stack([np.cos(fi + k * np.pi / 3), np.sin(fi + k * np.pi / 3)])
            A = np.column_stack([n, np.ones(len(p))])
            b = np.sum(p * n, axis=1)
            (cx, cy, a), *_ = np.linalg.lstsq(A, b, rcond=None)
            c = np.array([cx, cy])
        hiba = float(np.mean((A @ np.array([cx, cy, a]) - b) ** 2))
        if legjobb is None or hiba < legjobb[0]:
            legjobb = (hiba, c, float(a), float(np.degrees(fi)))
    _, c, a, fi = legjobb
    return c, a, fi


# ----------------------------------------------------------------------
#  Kalibráció (betöltés és átváltás)
# ----------------------------------------------------------------------
class Kalibracio:
    def __init__(self, K, dist, rvec, tvec, marker_px=None, marker_z=0.0):
        self.K = np.asarray(K, np.float64)
        self.dist = np.asarray(dist, np.float64).reshape(-1, 1)
        self.rvec = np.asarray(rvec, np.float64).reshape(3, 1)
        self.tvec = np.asarray(tvec, np.float64).reshape(3, 1)
        self.R, _ = cv2.Rodrigues(self.rvec)
        self.C = (-self.R.T @ self.tvec).ravel()        # a kamera helye robotkoordinátában
        self.marker_px = marker_px or {}                # {id: (u, v)} a kalibráláskor
        self.marker_z = float(marker_z)

    # --- betöltés --------------------------------------------------------
    @classmethod
    def betolt(cls, ut=KULSO):
        if not Path(ut).exists():
            raise SystemExit("Nincs külső kalibráció (calib.npz). Előbb: python calib.py")
        d = np.load(ut)
        mpx = {int(i): tuple(p) for i, p in zip(d["marker_idk"], d["marker_px"])}
        return cls(d["K"], d["dist"], d["rvec"], d["tvec"], mpx, float(d["marker_z"]))

    # --- geometria ---------------------------------------------------------
    @property
    def nadir(self):
        """A kamera talppontja (a kamera vetülete az asztalon), mm."""
        return self.C[:2].copy()

    @property
    def magassag(self):
        """A kamera magassága az asztal felett, mm."""
        return float(self.C[2])

    def pixel_sikra(self, px, z):
        """Pixelpontok (N×2) → a z magasságú vízszintes síkon lévő pontok (N×2, mm).
        A pixelhez tartozó látósugarat elmetsszük a z síkkal (ez a magasságkorrekció)."""
        n = _torzitas_mentesites(px, self.K, self.dist)
        d = np.column_stack([n, np.ones(len(n))]) @ self.R        # irány robotkoordinátában
        s = (z - self.C[2]) / d[:, 2]
        return (self.C + s[:, None] * d)[:, :2]

    def sik_pixelre(self, xyz):
        """Robotkoordinátás pontok (N×3, mm) → pixel (N×2)."""
        p, _ = cv2.projectPoints(np.asarray(xyz, np.float64).reshape(-1, 1, 3),
                                 self.rvec, self.tvec, self.K, self.dist)
        return p.reshape(-1, 2)

    def px_per_mm(self, z=0.0):
        """Átlagos képlépték a z magasságban (pixel / mm), a kép közepén."""
        p = self.sik_pixelre([[self.C[0], self.C[1], z], [self.C[0] + 10, self.C[1], z]])
        return float(np.linalg.norm(p[1] - p[0]) / 10)

    def felso_lap(self, kontur_px, z, alak="kor", meret_mm=40.0):
        """A darab tetejének középpontja: ((x, y) mm, mért méret mm, szög fok).

        A kamera a darab tetejét és a talppont felé eső oldalát látja. A kontúrt a
        z = darabmagasság síkra vetítjük: ott a tető pontosan a valódi alakja
        (kör vagy hatszög), az oldallap pedig a talppont felé „lóg ki”. Ezért csak
        a kontúr talpponttól TÁVOLABBI részére (±70°) illesztünk kört / hatszöget.
        Mért méret: körnél az átmérő, hatszögnél a laptávolság. Szög: a hatszög
        egyik oldalának normálisa az X tengelyhez képest (−30…30°), körnél 0."""
        P = self.pixel_sikra(np.asarray(kontur_px, np.float64).reshape(-1, 2), z)
        r0 = meret_mm / 2 if alak == "kor" else 0.54 * meret_mm
        c = P.mean(axis=0)
        u = c - self.nadir
        if np.linalg.norm(u) < 5.0:                     # közvetlenül a kamera alatt: nincs oldallap
            u = np.array([1.0, 0.0])
            tavoli_szog = 180.0                         # az egész kontúr használható
        else:
            tavoli_szog = 70.0
        u /= np.linalg.norm(u)
        v = np.array([-u[1], u[0]])
        pu, pv = P @ u, P @ v
        c = (pu.max() - r0) * u + 0.5 * (pv.max() + pv.min()) * v   # első becslés
        r = r0

        def tavoli(c):
            d = P - c
            return (d @ u) / (np.linalg.norm(d, axis=1) + 1e-9) >= np.cos(np.radians(tavoli_szog)) - 1e-9

        for _ in range(3):                              # kör a távoli ívre
            t = tavoli(c)
            if t.sum() < 8:
                break
            c, r = kor_illesztes(P[t])
        if alak == "kor":
            return c, 2 * r, 0.0
        for _ in range(2):                              # hatszög a távoli részre
            t = tavoli(c)
            if t.sum() < 12:
                break
            c, a, fi = hatszog_illesztes(P[t], c)
        return c, 2 * a, fi

    def roi_maszk(self, meret, x_tart, y_tart, z_max=35.0, marker_mm=40.0, marker_szel_mm=None,
                  robot_r_mm=None, robot_z_mm=160.0):
        """A munkaterület pixelmaszkja (255 = keresési terület).
        marker_szel_mm: ha szám, a markereket ennyi szegéllyel kivágja (színes tartóhoz);
        alapból nem vágja ki, mert a fekete-fehér marker úgysem színes, a kivágás
        viszont a marker mellett álló darab szélét is levágná."""
        w, h = meret
        sarkok = [(x, y) for x in x_tart for y in y_tart]
        pts = np.vstack([self.sik_pixelre([[x, y, z] for x, y in sarkok]) for z in (0.0, z_max)])
        maszk = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(maszk, cv2.convexHull(pts.astype(np.int32)), 255)
        if robot_r_mm:
            # a robot talapzata: robot_r_mm sugarú, robot_z_mm magas henger a J1 tengelye körül;
            # a képe (az alja és a teteje együtt, a parallaxissal) kimarad a keresésből
            sz = np.linspace(0, 2 * np.pi, 36, endpoint=False)
            kor = np.column_stack([robot_r_mm * np.cos(sz), robot_r_mm * np.sin(sz)])
            hp = np.vstack([self.sik_pixelre(np.column_stack([kor, np.full(len(kor), z)]))
                            for z in (0.0, robot_z_mm)])
            cv2.fillConvexPoly(maszk, cv2.convexHull(hp.astype(np.int32)), 0)
        if marker_szel_mm is None:
            return maszk
        f = marker_mm / 2 + marker_szel_mm
        for (u0, v0) in self.marker_px.values():
            xy = self.pixel_sikra([[u0, v0]], self.marker_z)[0]
            negyzet = [[xy[0] + dx, xy[1] + dy, self.marker_z] for dx, dy in ((-f, -f), (f, -f), (f, f), (-f, f))]
            cv2.fillConvexPoly(maszk, self.sik_pixelre(negyzet).astype(np.int32), 0)
        return maszk

    def poz_frissites(self, kep, nevl, hatar_px=3.0, max_elm_px=40.0, detektor=None):
        """Követő kalibráció: a kamera helyzetét MINDEN képen újraszámolja a markerekből.

        A kamera kis elmozdulását így automatikusan kompenzálja.
        Hiba (rendben = False), ha nem látszik mind a 4 marker, ha a markerek egymáshoz
        képest elmozdultak (visszavetítési hiba > hatar_px), vagy ha a kamera a kalibrálás
        óta nagyon (> max_elm_px) elmozdult – ilyenkor újra kell kalibrálni.
        Visszatérés: (rendben?, elmozdulás px a kalibrálás óta, visszavetítési hiba px, szöveg)."""
        talalt = {i: c for i, c in markerek_keresese(kep, detektor).items() if i in nevl}
        if len(talalt) < 4:                      # mind a 4 marker kell (11. 22. óta)
            return False, float("nan"), float("nan"), f"csak {len(talalt)} marker látszik (kevés)"
        idk = sorted(talalt)
        obj = np.array([[*nevl[i], self.marker_z] for i in idk], np.float64)
        img = np.array([kozeppont(talalt[i]) for i in idk], np.float64)
        elm = max(float(np.linalg.norm(img[n] - np.array(self.marker_px[i])))
                  for n, i in enumerate(idk) if i in self.marker_px)
        ok, rv, tv = cv2.solvePnP(obj, img, self.K, self.dist, self.rvec.copy(), self.tvec.copy(),
                                  useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return False, elm, float("nan"), "a kamerahelyzet nem számolható"
        p, _ = cv2.projectPoints(obj.reshape(-1, 1, 3), rv, tv, self.K, self.dist)
        vissza = float(np.max(np.linalg.norm(p.reshape(-1, 2) - img, axis=1)))
        if vissza > hatar_px:
            return False, elm, vissza, f"a markerek egymáshoz képest elmozdultak ({vissza:.1f} px)"
        if elm > max_elm_px:
            return False, elm, vissza, f"a kamera nagyon elmozdult ({elm:.0f} px) → python calib.py"
        self.rvec, self.tvec = rv, tv
        self.R, _ = cv2.Rodrigues(rv)
        self.C = (-self.R.T @ tv).ravel()
        return True, elm, vissza, f"{len(idk)} marker, elmozdulás {elm:.1f} px (kompenzálva), hiba {vissza:.1f} px"

    def marker_ellenorzes(self, kep, hatar_px=3.0, detektor=None):
        """(rendben?, legnagyobb eltérés px, látható markerek száma, szöveg)."""
        talalt = markerek_keresese(kep, detektor)
        elter = {i: float(np.linalg.norm(kozeppont(talalt[i]) - np.array(self.marker_px[i])))
                 for i in talalt if i in self.marker_px}
        if not elter:
            return False, float("nan"), 0, "egyik marker sem látszik (kamera letakarva? sötét?)"
        mx = max(elter.values())
        ok = mx <= hatar_px
        szoveg = ", ".join(f"ID{i}: {e:.1f} px" for i, e in sorted(elter.items()))
        return ok, mx, len(elter), szoveg


# ----------------------------------------------------------------------
#  Külső kalibráció számítása
# ----------------------------------------------------------------------
def belso_betolt():
    if not BELSO.exists():
        raise SystemExit("Nincs belső kalibráció (calib_belso.npz). Előbb: python calib_belso.py szamol")
    d = np.load(BELSO)
    return d["K"], d["dist"], tuple(int(x) for x in d["kepmeret"])


def kep_beolvas(argv):
    if argv:
        kep = cv2.imread(argv[0])
        if kep is None:
            raise SystemExit(f"Nem olvasható kép: {argv[0]}")
        return kep
    from camera import Kamera
    with Kamera(konfig()["kamera"]) as k:
        kep, _ = k.kep()
    (MAPPA / "kepek").mkdir(exist_ok=True)
    nev = MAPPA / "kepek" / f"kulso_kalib_{datetime.now():%Y%m%d_%H%M%S}.png"
    cv2.imwrite(str(nev), kep)
    print(f"Kép mentve: kepek/{nev.name}")
    return kep


def kalibral(kep, cfg):
    K, dist, meret = belso_betolt()
    if (kep.shape[1], kep.shape[0]) != meret:
        raise SystemExit(f"A kép mérete {kep.shape[1]}x{kep.shape[0]}, a belső kalibrációé {meret}. "
                         "Ugyanazzal a felbontással kell dolgozni!")
    c = cfg["cella"]
    zm = float(c.get("marker_z_mm", 0.0))
    nevl = {int(i): np.array(v, np.float64) for i, v in c["markerek"].items()}
    talalt = markerek_keresese(kep)
    hiany = [i for i in sorted(nevl) if i not in talalt]
    if hiany:
        raise SystemExit(f"HIBA: nem látszik a(z) {hiany} ID-jű marker. Mind a 4 kell a kalibrációhoz.")

    idk = sorted(nevl)
    obj = np.array([[*nevl[i], zm] for i in idk], np.float64)
    img = np.array([kozeppont(talalt[i]) for i in idk], np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise SystemExit("A solvePnP nem talált megoldást.")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    kal = Kalibracio(K, dist, rvec, tvec, {i: tuple(img[n]) for n, i in enumerate(idk)}, zm)

    if kal.C[2] <= 0:
        raise SystemExit("HIBA: a számolt kamera az asztal ALATT van → a markerek tükrözve vannak "
                         "felragasztva (két marker fel van cserélve). Ellenőrizd a helyüket!")
    vissza = kal.sik_pixelre(obj)
    hibak_px = np.linalg.norm(vissza - img, axis=1)
    # ugyanez a maradék mm-ben: a marker közepe a képről visszaszámolva vs. a névleges hely
    mert = kal.pixel_sikra(img, zm)
    hibak_mm = np.linalg.norm(mert - obj[:, :2], axis=1)
    # a marker oldalhossza mm-ben a képről (a teljes lánc ellenőrzése: 40 mm-t kell adnia)
    oldalak = []
    for i in idk:
        s = kal.pixel_sikra(talalt[i], zm)
        oldalak.append(np.mean([np.linalg.norm(s[k] - s[(k + 1) % 4]) for k in range(4)]))
    # az optikai tengely dőlése a függőlegeshez képest
    tengely = kal.R.T @ np.array([0, 0, 1.0])
    doles = float(np.degrees(np.arccos(np.clip(-tengely[2], -1, 1))))
    kozep_xy = kal.pixel_sikra([[K[0, 2], K[1, 2]]], 0.0)[0]
    return kal, dict(idk=idk, img=img, obj=obj, hibak_px=hibak_px, hibak_mm=hibak_mm,
                     oldalak=oldalak, doles=doles, kozep_xy=kozep_xy, talalt=talalt)


def abra(kep, kal, e, cfg):
    """debug/kulso_kalib.png: 50 mm-es rács, munkaterület, robottengelyek, markerek."""
    rajz = kep.copy()
    c = cfg["cella"]
    x0, x1 = c["munkaterulet_x"]
    y0, y1 = c["munkaterulet_y"]

    def vonal(p, q, szin, vast=1):
        pts = kal.sik_pixelre([[p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, 0] for t in np.linspace(0, 1, 30)])
        cv2.polylines(rajz, [pts.astype(np.int32)], False, szin, vast, cv2.LINE_AA)

    for x in np.arange(np.ceil(x0 / 50) * 50, x1 + 1, 50):
        vonal((x, y0), (x, y1), (200, 200, 200))
    for y in np.arange(np.ceil(y0 / 50) * 50, y1 + 1, 50):
        vonal((x0, y), (x1, y), (200, 200, 200))
    for p, q in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
        vonal(p, q, (0, 200, 255), 2)
    # robottengelyek az origóból (ha látszik): X piros, Y zöld
    o, ex, ey = kal.sik_pixelre([[0, 0, 0], [60, 0, 0], [0, 60, 0]])
    cv2.arrowedLine(rajz, tuple(np.int32(o)), tuple(np.int32(ex)), (0, 0, 255), 2, tipLength=0.2)
    cv2.arrowedLine(rajz, tuple(np.int32(o)), tuple(np.int32(ey)), (0, 180, 0), 2, tipLength=0.2)
    for n, i in enumerate(e["idk"]):
        cv2.polylines(rajz, [e["talalt"][i].astype(np.int32)], True, (0, 255, 0), 2)
        u, v = e["img"][n]
        cv2.drawMarker(rajz, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
        x, y = e["obj"][n][:2]
        cv2.putText(rajz, f"ID{i} ({x:.0f}; {y:.0f})", (int(u) - 60, int(v) + 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(rajz, f"Kamera: X {kal.C[0]:.0f}  Y {kal.C[1]:.0f}  H {kal.C[2]:.0f} mm, doles {e['doles']:.1f} fok",
                (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
    DEBUG.mkdir(exist_ok=True)
    cv2.imwrite(str(DEBUG / "kulso_kalib.png"), rajz)


def marker_alak(talalt, K, dist, marker_mm, nevl):
    """A markerek valódi egymáshoz képesti helye a képről, a névleges koordinátáktól függetlenül.

    Minden markerre külön solvePnP (IPPE_SQUARE, a 40 mm-es négyzet 4 sarkából) → a marker
    közepe a kamera koordináta-rendszerében (mm). Ezekből: páronkénti távolságok, és a névleges
    elrendezésre legjobban illesztett (merev mozgatás) javasolt koordináták."""
    h = marker_mm / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    idk = sorted(talalt)
    P = []
    for i in idk:
        ok, _, t = cv2.solvePnP(obj, talalt[i].astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        P.append(t.ravel())
    P = np.array(P)
    # síkra illesztés → 2D koordináták a markerek síkjában
    k = P.mean(axis=0)
    _, _, Vt = np.linalg.svd(P - k)
    q = (P - k) @ Vt[:2].T
    N = np.array([nevl[i] for i in idk])
    legjobb = None
    for tukor in (1, -1):                        # a síkbeli bázis iránya tetszőleges → mindkettő
        qq = q * [1, tukor]
        a, b = qq - qq.mean(0), N - N.mean(0)
        U, _, Wt = np.linalg.svd(a.T @ b)
        R = (U @ Wt).T
        if np.linalg.det(R) < 0:
            continue
        uj = qq @ R.T - (qq.mean(0) @ R.T) + N.mean(0)
        hiba = np.linalg.norm(uj - N, axis=1)
        if legjobb is None or hiba.max() < legjobb[1].max():
            legjobb = (uj, hiba)
    tav = {(a, b): float(np.linalg.norm(P[m] - P[n])) for m, a in enumerate(idk) for n, b in enumerate(idk) if a < b}
    return idk, tav, legjobb[0], legjobb[1]


def parancs_kalibral(argv):
    cfg = konfig()
    kep = kep_beolvas(argv)
    kal, e = kalibral(kep, cfg)
    nevl = {int(i): np.array(v, np.float64) for i, v in cfg["cella"]["markerek"].items()}
    idk, tav, javasolt, elt = marker_alak(e["talalt"], kal.K, kal.dist, cfg["cella"]["marker_mm"], nevl)
    print("\nMarker-távolságok a képről (a névleges koordinátáktól függetlenül mérve):")
    for (a, b), d in tav.items():
        dn = float(np.linalg.norm(nevl[a] - nevl[b]))
        print(f"  ID {a} – ID {b}: {d:6.1f} mm   (névleges {dn:6.1f}, eltérés {d - dn:+5.1f})")
    print("\nMarker   névleges (mm)      kép (px)          visszavetítési hiba")
    for n, i in enumerate(e["idk"]):
        x, y = e["obj"][n][:2]
        u, v = e["img"][n]
        print(f"ID {i}    ({x:6.1f}; {y:6.1f})   ({u:6.1f}; {v:6.1f})   {e['hibak_px'][n]:.2f} px = {e['hibak_mm'][n]:.2f} mm")
    print(f"\nKamera helye (robotkoordináta): X = {kal.C[0]:.1f}, Y = {kal.C[1]:.1f} mm, "
          f"magasság H = {kal.C[2]:.1f} mm")
    print(f"Optikai tengely dőlése a függőlegeshez: {e['doles']:.1f}°")
    print(f"A kép közepe az asztalon: X = {e['kozep_xy'][0]:.0f}, Y = {e['kozep_xy'][1]:.0f} mm")
    print(f"Lépték: {kal.px_per_mm(0):.2f} px/mm az asztalon ({1 / kal.px_per_mm(0):.3f} mm/px), "
          f"{kal.px_per_mm(30):.2f} px/mm 30 mm magasan")
    print(f"Marker-oldalhossz a képről: {', '.join(f'{s:.1f}' for s in e['oldalak'])} mm "
          f"(névleges {cfg['cella']['marker_mm']:.0f} mm)")

    figy = []
    if e["hibak_px"].max() > 2.0:
        figy.append("nagy visszavetítési hiba: valamelyik marker nem a névleges helyén van (mérd le!)")
    if abs(np.mean(e["oldalak"]) - cfg["cella"]["marker_mm"]) > 1.5:
        figy.append("a marker oldalhossza eltér: ellenőrizd a marker_mm és marker_z_mm értékét")
    if not 380 <= kal.C[2] <= 520:
        figy.append("a kamera magassága nem kb. 450 mm: ellenőrizd a markerek koordinátáit")
    if e["doles"] > 8:
        figy.append("a kamera erősen dől: állítsd vízszintbe, ha lehet (a kalibráció kezeli, de pontatlanabb)")
    print("\n" + ("\n".join("FIGYELEM: " + f for f in figy) if figy else "OK: a kalibráció ellenőrzése rendben."))
    if e["hibak_px"].max() > 2.0:
        print("\nA képről mért elrendezés a névlegesre illesztve (eltérés a névleges helytől):")
        for n, i in enumerate(idk):
            print(f"  ID {i}: ({javasolt[n][0]:6.1f}; {javasolt[n][1]:6.1f})   eltérés {elt[n]:.1f} mm")
        print("Ha a mérőszalagos mérés is ezt mutatja, ezeket írd a cella.yaml 'markerek:' részébe:")
        for n, i in enumerate(idk):
            print(f"    {i}: [{javasolt[n][0]:.1f}, {javasolt[n][1]:.1f}]")

    np.savez(KULSO, K=kal.K, dist=kal.dist, rvec=kal.rvec, tvec=kal.tvec,
             marker_idk=np.array(e["idk"]), marker_px=e["img"], marker_z=kal.marker_z,
             kepmeret=np.array([kep.shape[1], kep.shape[0]]), datum=str(datetime.now()),
             hiba_px=e["hibak_px"])
    abra(kep, kal, e, cfg)
    print("\nMentve: calib.npz, debug/kulso_kalib.png (a rácsnak a rajzolt munkaterületre kell esnie)")


def parancs_ellenoriz(argv):
    cfg = konfig()
    kal = Kalibracio.betolt()
    kep = kep_beolvas(argv)
    ok, mx, db, szoveg = kal.marker_ellenorzes(kep, cfg["cella"].get("marker_hiba_px", 3.0))
    print(f"Markerek elmozdulása a kalibrálás óta: {szoveg}")
    print("OK: a kamera nem mozdult el." if ok else
          "HIBA: a kamera (vagy egy marker) elmozdult → futtasd újra: python calib.py")


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "ellenoriz":
        parancs_ellenoriz(args[1:])
    else:
        parancs_kalibral(args)
