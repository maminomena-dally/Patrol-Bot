"""
Pilote de test de gui/safety_app.py (lance par tests/test_safety_app_gui.py dans un
sous-processus, avec un ecran virtuel). Echoue (assert) a la moindre anomalie ;
affiche 'GUI_OK' en cas de succes.
"""
import math
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from gui.safety_app import SafetyDemoGUI, POSE_INITIALE


def nouvelle_app():
    app = SafetyDemoGUI()
    app.after = lambda ms, fn=None, *a: None   # on pilote la boucle a la main
    app.running = True
    return app


def avancer(app, secondes, v=0.3):
    app.v_var.set(v)
    app._on_command_change()
    for _ in range(int(secondes / config.DT)):
        app._loop()


def obstacle(x, y, w=0.4, h=0.4):
    return {"type": "rect", "x": x, "y": y, "w": w, "h": h}


# 1) Obstacle PETIT devant, a ~6 m : le robot roule, passe en ALERTE, puis s'arrete NET devant
app = nouvelle_app()
app.obstacles.append(obstacle(8.0, 7.3))
app._appliquer_obstacles()
avancer(app, 3.0)  # ~0.9 m parcourus, obstacle encore a ~5 m
assert not app.robot.stopped, "ne doit pas s'arreter quand l'obstacle est loin"
x_loin = app.robot.get_true_pose()[0]
assert x_loin > POSE_INITIALE[0] + 0.5, "le robot doit avancer"
avancer(app, 25.0)
x, y, _ = app.robot.get_true_pose()
assert app.robot.stopped, "doit s'arreter devant l'obstacle"
ecart = 8.0 - x  # distance centre -> face de l'obstacle
assert config.OBSTACLE_STOP_DISTANCE - 0.05 <= ecart <= config.OBSTACLE_STOP_DISTANCE + 0.001, ecart
transitions = [e.transition for e in app.sm.journal]
assert "NOMINAL -> ALERTE" in transitions and "ALERTE -> ARRET_SUR" in transitions, transitions
assert app.sm.journal[-1].raison == "obstacle_trop_proche"
assert app.robot.v == 0.0

# 2) Reprise refusee tant que l'obstacle est la, acceptee une fois efface, et le robot repart
app.tenter_reprise()
assert app.robot.stopped, "reprise doit etre refusee : obstacle toujours devant"
app.effacer_obstacles()
app._loop()
assert app.sm.etat.name == "NOMINAL"
app.tenter_reprise()
assert not app.robot.stopped, "reprise acceptee apres effacement"
x_avant = app.robot.get_true_pose()[0]
avancer(app, 1.0)
assert app.robot.get_true_pose()[0] > x_avant + 0.2, "le robot doit repartir"

# 3) Obstacle sur le COTE (decalage lateral 1.5 m) : aucun arret
app = nouvelle_app()
app.obstacles.append(obstacle(6.0, 9.0))
app._appliquer_obstacles()
avancer(app, 20.0)
assert not app.robot.stopped, "un obstacle sur le cote ne doit pas arreter le robot"
assert app.robot.get_true_pose()[0] > 7.5

# 4) Obstacle DERRIERE le robot qui avance : ignore
app = nouvelle_app()
app.obstacles.append(obstacle(1.2, 7.3))
app._appliquer_obstacles()
avancer(app, 4.0)
assert not app.robot.stopped, "obstacle derriere ignore en marche avant"

# 5) Marche arriere vers un obstacle derriere : arret
avancer(app, 30.0, v=-0.3)
assert app.robot.stopped, "marche arriere vers un obstacle -> arret"

# 6) Semer des obstacles aleatoires : N petits obstacles, hors zone robot
app = nouvelle_app()
app.nb_obstacles_var.set(15)
app.generer_obstacles()
assert len(app.obstacles) == 15 and len(app.obstacle_patches) == 15
assert all(0.25 <= o["w"] <= 0.5 and 0.25 <= o["h"] <= 0.5 for o in app.obstacles), "obstacles petits"
x0, y0 = POSE_INITIALE[0], POSE_INITIALE[1]
for o in app.obstacles:
    dx = max(o["x"] - x0, 0, x0 - (o["x"] + o["w"]))
    dy = max(o["y"] - y0, 0, y0 - (o["y"] + o["h"]))
    assert math.hypot(dx, dy) >= 1.4, "aucun obstacle colle au depart du robot"
assert app.lidar.obstacles is app.obstacles

# 7) Obstacle imprevu : un seul, devant le robot
n = len(app.obstacles)
app.obstacle_imprevu()
assert len(app.obstacles) == n + 1
nouveau = app.obstacles[-1]
assert nouveau["x"] > x0, "apparait devant (a l'est du robot qui regarde vers l'est)"

# 8) Reset : ne plante pas (bug historique incertitude_var) et remet tout a zero
app.reset()
assert app.obstacles == [] and app.obstacle_patches == []
assert not app.robot.stopped and app.sm.etat.name == "NOMINAL" and app.sm.journal == []

# 9) Case 'Aucun chemin trouve' : decochee au depart, la cocher -> arret sur apres 3 echecs
assert app.path_found_var.get() is True
app.path_found_var.set(False)
app.running = True
for _ in range(5):
    app._loop()
assert app.robot.stopped and app.sm.journal[-1].raison == "aucun_chemin_valide"

app.destroy()
print("GUI_OK")
