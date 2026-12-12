"""
Tests de l'arret de proximite (Role 5 - Tino) :
  - LidarSensor.front_distance / distance_in_direction (cone devant le robot)
  - SafetyManager(obstacle_stop_distance, obstacle_alert_distance), optionnel
  - safety/obstacle_generator.py (petits obstacles aleatoires)
  - simulation bout en bout : le robot s'arrete net devant l'obstacle, pas de loin
  - gui/safety_app.py pilote en ecran virtuel (saute si Tk / ecran indisponibles)
"""

import math
import os
import random
import shutil
import subprocess
import sys

import pytest

import config
from robot.robot import Robot
from sensors.lidar import LidarSensor
from safety.safety_manager import SafetyManager, EtatSurete
from safety.obstacle_generator import (
    generer_obstacles_aleatoires, generer_obstacle_devant, TAILLE_MIN, TAILLE_MAX,
)

RACINE = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def rect(x, y, w=0.4, h=0.4):
    return {"type": "rect", "x": x, "y": y, "w": w, "h": h}


# ----------------------------------------------------------------------
# Lidar : cone devant le robot
# ----------------------------------------------------------------------
class TestLidarCone:
    def test_obstacle_devant_distance_exacte(self):
        robot = Robot(initial_pose=(0.0, 0.0, 0.0))
        lidar = LidarSensor(robot, obstacles=[rect(2.0, -0.2)])
        assert lidar.front_distance() == pytest.approx(2.0, abs=1e-3)

    def test_obstacle_derriere_ignore_en_marche_avant(self):
        robot = Robot(initial_pose=(5.0, 5.0, 0.0))
        lidar = LidarSensor(robot, obstacles=[rect(3.0, 4.8)])  # derriere (a l'ouest)
        assert lidar.front_distance() == config.LIDAR_MAX_RANGE
        assert lidar.front_distance(reverse=True) == pytest.approx(1.6, abs=1e-3)

    def test_obstacle_sur_le_cote_ignore(self):
        robot = Robot(initial_pose=(0.0, 0.0, 0.0))
        lidar = LidarSensor(robot, obstacles=[rect(1.0, 1.5)])  # 1.5 m a gauche
        assert lidar.front_distance() == config.LIDAR_MAX_RANGE
        # mais le min 360 deg, lui, le voit :
        assert lidar.min_distance() < config.LIDAR_MAX_RANGE

    def test_le_cone_suit_le_cap_du_robot(self):
        robot = Robot(initial_pose=(0.0, 0.0, math.pi / 2))  # regarde vers le nord
        lidar = LidarSensor(robot, obstacles=[rect(-0.2, 2.0)])
        assert lidar.front_distance() == pytest.approx(2.0, abs=1e-3)

    @pytest.mark.parametrize("distance", [1.0, 3.0, 4.8])
    def test_petit_obstacle_jamais_manque_entre_deux_rayons(self, distance):
        robot = Robot(initial_pose=(0.0, 0.0, 0.0))
        petit = rect(distance, -0.125, w=0.25, h=0.25)  # 25 cm, taille minimale
        lidar = LidarSensor(robot, obstacles=[petit])
        assert lidar.front_distance() == pytest.approx(distance, abs=1e-3)

    def test_aucun_obstacle_renvoie_portee_max(self):
        lidar = LidarSensor(Robot(initial_pose=(1, 1, 0.3)), obstacles=[])
        assert lidar.front_distance() == config.LIDAR_MAX_RANGE


# ----------------------------------------------------------------------
# SafetyManager : regle de proximite
# ----------------------------------------------------------------------
class TestSafetyProximite:
    def _sm(self):
        return SafetyManager(obstacle_stop_distance=0.45, obstacle_alert_distance=1.0)

    def test_loin_reste_nominal_et_le_robot_roule(self):
        robot, sm = Robot(), self._sm()
        assert sm.check(robot, localization_uncertainty=0.05, obstacle_distance=3.0) == EtatSurete.NOMINAL
        assert not robot.stopped

    def test_distance_intermediaire_alerte_sans_arret(self):
        robot, sm = Robot(), self._sm()
        assert sm.check(robot, localization_uncertainty=0.05, obstacle_distance=0.8) == EtatSurete.ALERTE
        assert not robot.stopped
        assert sm.journal[-1].raison == "obstacle_proche"

    def test_tres_proche_arret_sur_net(self):
        robot, sm = Robot(), self._sm()
        robot.set_velocity(0.3, 0.0)
        assert sm.check(robot, localization_uncertainty=0.05, obstacle_distance=0.40) == EtatSurete.ARRET_SUR
        assert robot.stopped and robot.v == 0.0
        assert sm.journal[-1].raison == "obstacle_trop_proche"

    def test_seuil_exact_pas_d_arret(self):
        robot, sm = Robot(), self._sm()
        assert sm.check(robot, localization_uncertainty=0.05, obstacle_distance=0.45) != EtatSurete.ARRET_SUR

    def test_reprise_possible_seulement_quand_obstacle_parti(self):
        robot, sm = Robot(), self._sm()
        sm.check(robot, localization_uncertainty=0.05, obstacle_distance=0.3)
        assert sm.resume_si_possible(robot) is False and robot.stopped
        sm.check(robot, localization_uncertainty=0.05, obstacle_distance=4.0)
        assert sm.resume_si_possible(robot) is True and not robot.stopped

    def test_retro_compatible_par_defaut_la_distance_ne_declenche_rien(self):
        """Comportement historique (campagnes, integration finale) strictement inchange."""
        robot, sm = Robot(), SafetyManager()
        assert sm.check(robot, localization_uncertainty=0.05, obstacle_distance=0.05) == EtatSurete.NOMINAL
        assert not robot.stopped


# ----------------------------------------------------------------------
# Generateur d'obstacles
# ----------------------------------------------------------------------
class TestGenerateur:
    def test_nombre_taille_et_limites(self):
        obs = generer_obstacles_aleatoires(20, rng=random.Random(1))
        assert len(obs) == 20
        for o in obs:
            assert TAILLE_MIN <= o["w"] <= TAILLE_MAX and TAILLE_MIN <= o["h"] <= TAILLE_MAX
            assert 0 <= o["x"] and o["x"] + o["w"] <= config.WORLD_WIDTH
            assert 0 <= o["y"] and o["y"] + o["h"] <= config.WORLD_HEIGHT

    def test_reproductible_avec_la_meme_graine(self):
        assert (generer_obstacles_aleatoires(10, rng=random.Random(42))
                == generer_obstacles_aleatoires(10, rng=random.Random(42)))

    def test_graines_differentes_donnent_des_positions_differentes(self):
        assert (generer_obstacles_aleatoires(10, rng=random.Random(1))
                != generer_obstacles_aleatoires(10, rng=random.Random(2)))

    def test_zone_interdite_respectee(self):
        for graine in range(10):
            obs = generer_obstacles_aleatoires(25, rng=random.Random(graine),
                                               zones_interdites=[(2.0, 7.5, 1.5)])
            for o in obs:
                dx = max(o["x"] - 2.0, 0, 2.0 - (o["x"] + o["w"]))
                dy = max(o["y"] - 7.5, 0, 7.5 - (o["y"] + o["h"]))
                assert math.hypot(dx, dy) >= 1.5

    def test_obstacles_espaces_pour_laisser_passer_le_robot(self):
        obs = generer_obstacles_aleatoires(30, rng=random.Random(3), ecart_min=0.8)
        for i, a in enumerate(obs):
            for b in obs[i + 1:]:
                sepa_x = a["x"] + a["w"] + 0.8 <= b["x"] or b["x"] + b["w"] + 0.8 <= a["x"]
                sepa_y = a["y"] + a["h"] + 0.8 <= b["y"] or b["y"] + b["h"] + 0.8 <= a["y"]
                assert sepa_x or sepa_y

    def test_monde_sature_renvoie_moins_que_demande_sans_boucler(self):
        obs = generer_obstacles_aleatoires(500, rng=random.Random(0))
        assert 0 < len(obs) < 500

    def test_obstacle_devant_est_dans_le_cap_du_robot(self):
        for graine in range(20):
            o = generer_obstacle_devant((5.0, 5.0, 0.0), rng=random.Random(graine))
            assert o is not None
            assert o["x"] > 5.0 + 1.0 - 0.3          # au moins ~1.2 m devant (centre)
            assert abs((o["y"] + o["h"] / 2) - 5.0) <= 0.1 + 1e-6

    def test_obstacle_devant_hors_monde_renvoie_none(self):
        assert generer_obstacle_devant((19.5, 5.0, 0.0), rng=random.Random(0)) is None


# ----------------------------------------------------------------------
# Bout en bout (sans Tk) : roule loin, s'arrete net pres
# ----------------------------------------------------------------------
def _rouler(robot, sm, lidar, secondes, v=0.3):
    robot.set_velocity(v, 0.0)
    for _ in range(int(secondes / config.DT)):
        robot.step(config.DT)
        d = lidar.front_distance(reverse=robot.v < 0)
        sm.check(robot, localization_uncertainty=0.05, obstacle_distance=d)
        if robot.stopped:
            break


class TestBoutEnBout:
    def _monde(self, obstacles):
        robot = Robot(initial_pose=(2.0, 7.5, 0.0))
        sm = SafetyManager(obstacle_stop_distance=config.OBSTACLE_STOP_DISTANCE,
                           obstacle_alert_distance=config.OBSTACLE_ALERT_DISTANCE)
        return robot, sm, LidarSensor(robot, obstacles=obstacles)

    def test_loin_de_l_obstacle_le_robot_continue(self):
        robot, sm, lidar = self._monde([rect(15.0, 7.3)])
        _rouler(robot, sm, lidar, 10.0)  # ~3 m parcourus, obstacle a ~10 m
        assert not robot.stopped
        assert robot.get_true_pose()[0] > 4.5

    def test_pres_de_l_obstacle_il_s_arrete_net(self):
        robot, sm, lidar = self._monde([rect(8.0, 7.3)])
        _rouler(robot, sm, lidar, 60.0)
        assert robot.stopped
        ecart = 8.0 - robot.get_true_pose()[0]
        assert config.OBSTACLE_STOP_DISTANCE - 0.03 <= ecart <= config.OBSTACLE_STOP_DISTANCE
        # arret net : le robot n'est pas rentre dans l'obstacle, il reste >= 0.25 m de marge de chassis
        assert ecart - robot.radius >= 0.25

    def test_vitesse_maximale_arret_encore_net(self):
        robot, sm, lidar = self._monde([rect(8.0, 7.3)])
        _rouler(robot, sm, lidar, 60.0, v=config.V_MAX)
        assert robot.stopped
        assert 8.0 - robot.get_true_pose()[0] > robot.radius  # pas de collision

    def test_obstacle_sur_le_cote_ne_l_arrete_pas(self):
        robot, sm, lidar = self._monde([rect(6.0, 9.0)])
        _rouler(robot, sm, lidar, 20.0)
        assert not robot.stopped and robot.get_true_pose()[0] > 7.5

    def test_passe_par_alerte_avant_l_arret(self):
        robot, sm, lidar = self._monde([rect(8.0, 7.3)])
        _rouler(robot, sm, lidar, 60.0)
        assert [e.transition for e in sm.journal] == ["NOMINAL -> ALERTE", "ALERTE -> ARRET_SUR"]


# ----------------------------------------------------------------------
# Interface graphique pilotee en ecran virtuel
# ----------------------------------------------------------------------
def _commande_gui():
    pytest.importorskip("tkinter")
    driver = os.path.join(RACINE, "tests", "_gui_safety_app_driver.py")
    if os.environ.get("DISPLAY"):
        return [sys.executable, driver]
    if shutil.which("xvfb-run"):
        return ["xvfb-run", "-a", sys.executable, driver]
    pytest.skip("Aucun ecran (DISPLAY) ni xvfb-run : test de l'interface saute")


def test_interface_safety_app_bout_en_bout():
    cmd = _commande_gui()
    res = subprocess.run(cmd, cwd=RACINE, capture_output=True, text=True, timeout=180)
    assert res.returncode == 0 and "GUI_OK" in res.stdout, res.stdout + res.stderr
