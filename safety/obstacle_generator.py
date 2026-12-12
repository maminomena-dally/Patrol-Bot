"""
safety/obstacle_generator.py — Génération d'obstacles PETITS et ALÉATOIRES
(Role 5 - Tino), pour l'interface gui/safety_app.py et les tests.

Pas de dépendance à Tkinter / Matplotlib : testable sans écran.

Format des obstacles : celui du reste du projet,
    {"type": "rect", "x": ..., "y": ..., "w": ..., "h": ...}
(coin bas-gauche + largeur/hauteur, en mètres).

Taille par défaut : 0.25 à 0.5 m de côté — soit de l'ordre du robot
(rayon 0.18 m, diamètre 0.36 m) et non plus un mur de plusieurs mètres.
"""

import math
import random

import config

TAILLE_MIN = 0.25   # m — côté minimal d'un obstacle
TAILLE_MAX = 0.50   # m — côté maximal d'un obstacle


def _rect(x, y, w, h):
    return {"type": "rect", "x": round(x, 3), "y": round(y, 3),
            "w": round(w, 3), "h": round(h, 3)}


def _distance_point_rect(px, py, r):
    """Distance du point (px, py) au rectangle r (0 si le point est dedans)."""
    dx = max(r["x"] - px, 0.0, px - (r["x"] + r["w"]))
    dy = max(r["y"] - py, 0.0, py - (r["y"] + r["h"]))
    return math.hypot(dx, dy)


def _rects_trop_proches(a, b, ecart_min):
    """True si les deux rectangles se chevauchent ou sont à moins de `ecart_min`."""
    return not (
        a["x"] + a["w"] + ecart_min <= b["x"]
        or b["x"] + b["w"] + ecart_min <= a["x"]
        or a["y"] + a["h"] + ecart_min <= b["y"]
        or b["y"] + b["h"] + ecart_min <= a["y"]
    )


def generer_obstacles_aleatoires(
    n,
    rng=None,
    largeur_monde=config.WORLD_WIDTH,
    hauteur_monde=config.WORLD_HEIGHT,
    taille_min=TAILLE_MIN,
    taille_max=TAILLE_MAX,
    zones_interdites=(),
    marge_bord=0.5,
    ecart_min=0.8,
    obstacles_existants=(),
    max_essais_par_obstacle=200,
):
    """
    Tire jusqu'à `n` petits obstacles rectangulaires au hasard dans le monde.

    Args:
        rng: random.Random (pour des tirages reproductibles dans les tests).
        zones_interdites: liste de (x, y, rayon) — aucun obstacle ne sera à
            moins de `rayon` du point (x, y) (ex: autour du robot).
        marge_bord: distance minimale entre un obstacle et le bord du monde.
        ecart_min: espace libre minimal entre deux obstacles (laisse toujours
            un passage au robot, dont le diamètre est ~0.36 m).
        obstacles_existants: obstacles déjà présents (gardés, non modifiés,
            et respectés pour l'écart minimal ; non renvoyés).

    Returns:
        Liste des NOUVEAUX obstacles (peut contenir moins de `n` éléments si
        le monde est trop encombré pour en placer davantage).
    """
    rng = rng if rng is not None else random.Random()
    nouveaux = []
    for _ in range(max(0, int(n))):
        for _essai in range(max_essais_par_obstacle):
            w = rng.uniform(taille_min, taille_max)
            h = rng.uniform(taille_min, taille_max)
            x = rng.uniform(marge_bord, largeur_monde - marge_bord - w)
            y = rng.uniform(marge_bord, hauteur_monde - marge_bord - h)
            cand = _rect(x, y, w, h)
            if any(_distance_point_rect(zx, zy, cand) < zr
                   for (zx, zy, zr) in zones_interdites):
                continue
            if any(_rects_trop_proches(cand, o, ecart_min)
                   for o in list(obstacles_existants) + nouveaux):
                continue
            nouveaux.append(cand)
            break
    return nouveaux


def generer_obstacle_devant(
    pose,
    rng=None,
    distance_min=1.2,
    distance_max=3.0,
    decalage_lateral_max=0.1,
    taille_min=TAILLE_MIN,
    taille_max=TAILLE_MAX,
    largeur_monde=config.WORLD_WIDTH,
    hauteur_monde=config.WORLD_HEIGHT,
):
    """
    Fait apparaître UN petit obstacle devant le robot (obstacle « imprévu »),
    à une distance tirée au hasard entre `distance_min` et `distance_max`
    dans la direction de son cap, avec un léger décalage latéral aléatoire.

    Renvoie None si l'obstacle sortirait du monde (robot trop près d'un bord).
    """
    rng = rng if rng is not None else random.Random()
    x, y, theta = pose
    d = rng.uniform(distance_min, distance_max)
    lat = rng.uniform(-decalage_lateral_max, decalage_lateral_max)
    cx = x + d * math.cos(theta) - lat * math.sin(theta)
    cy = y + d * math.sin(theta) + lat * math.cos(theta)
    w = rng.uniform(taille_min, taille_max)
    h = rng.uniform(taille_min, taille_max)
    rect = _rect(cx - w / 2, cy - h / 2, w, h)
    if (rect["x"] < 0 or rect["y"] < 0
            or rect["x"] + rect["w"] > largeur_monde
            or rect["y"] + rect["h"] > hauteur_monde):
        return None
    return rect
