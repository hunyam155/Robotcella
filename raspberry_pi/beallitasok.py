"""Közös beállítás-betöltő: config.yaml (kamera) + cella.yaml (cella, darabok, Modbus)."""
from pathlib import Path

import yaml

MAPPA = Path(__file__).parent


def konfig():
    """A két YAML-fájl egyesítve egy szótárba."""
    k = {}
    for nev in ("config.yaml", "cella.yaml"):
        ut = MAPPA / nev
        if not ut.exists():
            raise SystemExit(f"Hiányzik a {nev} a {MAPPA} mappából.")
        with open(ut, encoding="utf-8") as f:
            try:
                resz = yaml.safe_load(f) or {}
            except yaml.YAMLError as e:
                raise SystemExit(f"Hibás YAML a {nev} fájlban (behúzás: 2 szóköz, tabulátor nem lehet):\n{e}")
        k.update(resz)
    return k
