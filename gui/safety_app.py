"""
gui/safety_app.py — Interface graphique interactive du SafetyManager (Role 5 - Tino).

Permet de piloter le robot a la main (comme gui/app.py de Malala) tout en
observant EN DIRECT la reaction du SafetyManager :
  - de PETITS obstacles (0.25 a 0.5 m) tires au hasard : en un clic on en
    sème N sur le terrain, ou on en fait surgir un seul « imprévu » devant le
    robot (lidar reel, cf. sensors/lidar.py). Le robot ne s'arrete que
    lorsqu'un obstacle est DEVANT lui et PROCHE (config.OBSTACLE_STOP_DISTANCE) ;
    plus loin il continue (ALERTE a moins de config.OBSTACLE_ALERT_DISTANCE),
  - une case pour couper les balises et voir l'incertitude de localisation
    deriver en direct (localisation reelle : Odometry + LandmarkDetector +
    Localizer, cf. localization/localization.py),
  - une case "aucun chemin trouve" (simule un echec de replanification),
  - une case "capteur indisponible",
  - l'etat de surete affiche en direct (NOMINAL / ALERTE / ARRET_SUR),
  - le journal des transitions, visible dans la fenetre.

Reutilise gui/robot_view.py (deja colore selon robot.stopped) sans le
modifier, conformement a la convention du projet. Reutilise aussi les
balises definies dans experiments/campagne_localisation.py (memes
positions, coherence entre la demo GUI et les campagnes en script).

Lancer depuis la racine du projet :
    python -m gui.safety_app

Necessite matplotlib et tkinter (voir INSTALLATION.md).
"""

import math
import os
import random
import sys
import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.patches as patches

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import config
from robot.robot import Robot
from gui.robot_view import RobotView
from safety.safety_manager import SafetyManager, EtatSurete
from sensors.lidar import LidarSensor
from safety.obstacle_generator import generer_obstacles_aleatoires, generer_obstacle_devant
from sensors.odometry import Odometry
from sensors.landmarks import LandmarkDetector
from localization.localization import Localizer
from experiments.campagne_localisation import LANDMARKS


def clamp(value, vmin, vmax):
    return max(vmin, min(vmax, value))


POSE_INITIALE = (2.0, 7.5, 0.0)
NB_OBSTACLES_DEFAUT = 8
DEMI_CONE_DEG = 30.0   # le robot surveille un cone de +/- 30 deg devant lui (ou derriere en marche arriere)

COULEURS_ETAT = {
    "NOMINAL": "#2A7A2A",
    "ALERTE": "#E8A33D",
    "ARRET_SUR": "#C44E52",
}


class SafetyDemoGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("SafetyManager — Interface de test interactive (Rôle 5)")
        self.geometry("1150x700")
        self.minsize(980, 620)

        self.robot = Robot(initial_pose=POSE_INITIALE)
        self.sm = SafetyManager(
            tentatives_max_replanification=3,
            obstacle_stop_distance=config.OBSTACLE_STOP_DISTANCE,    # arret net si obstacle devant et proche
            obstacle_alert_distance=config.OBSTACLE_ALERT_DISTANCE,  # simple ALERTE un peu plus loin
        )
        self.obstacles = []          # petits obstacles courants (dicts rect)
        self.obstacle_patches = []
        self.rng = random.Random()
        self._reverse = False        # True si le dernier mouvement etait une marche arriere
        self.lidar = LidarSensor(self.robot, obstacles=self.obstacles)  # LIAISON : vrai capteur
        self.odometry = Odometry(self.robot)
        self.landmarks_detector = LandmarkDetector(self.robot, LANDMARKS)  # memes balises que campagne_localisation.py
        self.localizer = Localizer(initial_pose=POSE_INITIALE)  # LIAISON : vraie localisation
        self.running = False
        self.dt_ms = max(1, int(config.DT * 1000))

        self._build_layout()
        self._bind_keys()
        self._update_labels()

    # ------------------------------------------------------------------
    def _build_layout(self):
        main = ttk.Frame(self)
        main.pack(fill=tk.BOTH, expand=True)

        # --- Graphique (gauche) ---
        plot_frame = ttk.Frame(main)
        plot_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(8, 6.5), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.view = RobotView(self.ax, self.robot, world_size=10.0)
        self.ax.set_xlim(-0.5, config.WORLD_WIDTH + 0.5)
        self.ax.set_ylim(-0.5, config.WORLD_HEIGHT + 0.5)
        self.ax.set_title("Test interactif — SafetyManager")

        # Zones surveillees devant le robot : rouge = arret, orange = alerte.
        self.zone_alerte = patches.Wedge((0, 0), config.OBSTACLE_ALERT_DISTANCE, -DEMI_CONE_DEG, DEMI_CONE_DEG,
                                         facecolor="#E8A33D", alpha=0.15, edgecolor="none", zorder=1)
        self.zone_arret = patches.Wedge((0, 0), config.OBSTACLE_STOP_DISTANCE, -DEMI_CONE_DEG, DEMI_CONE_DEG,
                                        facecolor="#C44E52", alpha=0.35, edgecolor="none", zorder=1)
        self.ax.add_patch(self.zone_alerte)
        self.ax.add_patch(self.zone_arret)
        self._maj_zones()

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # --- Panneau de commande (droite) ---
        panel = ttk.Frame(main, padding=12)
        panel.pack(side=tk.RIGHT, fill=tk.Y)

        ttk.Label(panel, text="Piloter le robot",
                  font=("TkDefaultFont", 12, "bold")).pack(anchor="w", pady=(0, 6))
        ttk.Label(panel, text=f"v (m/s) — max {config.V_MAX}").pack(anchor="w")
        self.v_var = tk.DoubleVar(value=0.0)
        ttk.Scale(panel, from_=-config.V_MAX, to=config.V_MAX, orient=tk.HORIZONTAL,
                  variable=self.v_var, command=lambda e: self._on_command_change()
                  ).pack(fill=tk.X, pady=(0, 8))
        ttk.Label(panel, text=f"ω (rad/s) — max {config.OMEGA_MAX}").pack(anchor="w")
        self.omega_var = tk.DoubleVar(value=0.0)
        ttk.Scale(panel, from_=-config.OMEGA_MAX, to=config.OMEGA_MAX, orient=tk.HORIZONTAL,
                  variable=self.omega_var, command=lambda e: self._on_command_change()
                  ).pack(fill=tk.X, pady=(0, 6))
        ttk.Label(panel, text="Flèches ↑ ↓ ← → pour piloter", foreground="#666"
                  ).pack(anchor="w", pady=(0, 10))

        btns = ttk.Frame(panel)
        btns.pack(fill=tk.X, pady=(0, 10))
        self.start_btn = ttk.Button(btns, text="▶ Démarrer", command=self.start)
        self.start_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        ttk.Button(btns, text="⏸ Pause", command=self.pause).grid(row=0, column=1, sticky="ew")
        btns.columnconfigure((0, 1), weight=1)
        ttk.Button(panel, text="↺ Réinitialiser", command=self.reset).pack(fill=tk.X, pady=(0, 12))

        ttk.Separator(panel).pack(fill=tk.X, pady=6)

        ttk.Label(panel, text="Provoquer une situation critique",
                  font=("TkDefaultFont", 12, "bold")).pack(anchor="w", pady=(6, 6))

        nb_row = ttk.Frame(panel)
        nb_row.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(nb_row, text="Nombre d'obstacles :").pack(side=tk.LEFT)
        self.nb_obstacles_var = tk.IntVar(value=NB_OBSTACLES_DEFAUT)
        ttk.Spinbox(nb_row, from_=1, to=40, width=4,
                    textvariable=self.nb_obstacles_var).pack(side=tk.LEFT, padx=6)
        ttk.Button(panel, text="🎲 Semer des petits obstacles au hasard",
                   command=self.generer_obstacles).pack(fill=tk.X, pady=(0, 4))
        ttk.Button(panel, text="🚧 Obstacle imprévu devant le robot",
                   command=self.obstacle_imprevu).pack(fill=tk.X, pady=(0, 4))
        ttk.Button(panel, text="🧹 Effacer les obstacles",
                   command=self.effacer_obstacles).pack(fill=tk.X, pady=(0, 8))

        ttk.Label(panel, text="Distance à l'obstacle devant (m)").pack(anchor="w")
        self.distance_label = ttk.Label(panel, text="—", font=("TkDefaultFont", 11, "bold"))
        self.distance_label.pack(anchor="w", pady=(0, 8))

        self.path_found_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            panel, text="Aucun chemin trouvé (échec replanification)",
            variable=self.path_found_var,
            onvalue=False, offvalue=True,
            command=lambda: None).pack(anchor="w", pady=(0, 4))

        self.capteur_indispo_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            panel, text="Capteur critique indisponible",
            variable=self.capteur_indispo_var).pack(anchor="w", pady=(0, 8))

        ttk.Label(panel, text="Incertitude de localisation (m) — en direct"
                  f" — seuil = {config.LOCALIZATION_UNCERTAINTY_MAX}").pack(anchor="w")
        self.incertitude_label = ttk.Label(panel, text="0.000 m", font=("TkDefaultFont", 11, "bold"))
        self.incertitude_label.pack(anchor="w", pady=(0, 4))

        self.balise_coupee_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            panel, text="Couper les balises (simule une perte de balise)",
            variable=self.balise_coupee_var).pack(anchor="w", pady=(0, 10))

        ttk.Button(panel, text="Tenter une reprise (resume_si_possible)",
                   command=self.tenter_reprise).pack(fill=tk.X, pady=(0, 10))

        ttk.Separator(panel).pack(fill=tk.X, pady=6)

        ttk.Label(panel, text="État de sûreté (SafetyManager)",
                  font=("TkDefaultFont", 12, "bold")).pack(anchor="w", pady=(6, 4))
        self.etat_label = ttk.Label(panel, text="NOMINAL", font=("TkDefaultFont", 14, "bold"))
        self.etat_label.pack(anchor="w", pady=(0, 8))

        ttk.Label(panel, text="Journal des transitions :").pack(anchor="w")
        self.journal_box = tk.Listbox(panel, height=8, font=("TkDefaultFont", 8))
        self.journal_box.pack(fill=tk.BOTH, expand=True, pady=(2, 6))

        self.status_bar = ttk.Label(self, text="Prêt.", relief=tk.SUNKEN, anchor="w")
        self.status_bar.pack(side=tk.BOTTOM, fill=tk.X)

    def _bind_keys(self):
        self.bind("<Up>", lambda e: self._nudge(v=0.1))
        self.bind("<Down>", lambda e: self._nudge(v=-0.1))
        self.bind("<Left>", lambda e: self._nudge(omega=0.3))
        self.bind("<Right>", lambda e: self._nudge(omega=-0.3))

    # ------------------------------------------------------------------
    # Actions
    # ------------------------------------------------------------------
    def _nudge(self, v=0.0, omega=0.0):
        self.v_var.set(clamp(self.v_var.get() + v, -config.V_MAX, config.V_MAX))
        self.omega_var.set(clamp(self.omega_var.get() + omega, -config.OMEGA_MAX, config.OMEGA_MAX))
        self._on_command_change()

    def _on_command_change(self):
        if not self.robot.stopped:
            self.robot.set_velocity(self.v_var.get(), self.omega_var.get())

    # -- Obstacles (petits, aleatoires) ----------------------------------
    def _appliquer_obstacles(self):
        """Redessine les obstacles et met a jour ce que voit le lidar."""
        for patch in self.obstacle_patches:
            patch.remove()
        self.obstacle_patches = []
        for o in self.obstacles:
            patch = patches.Rectangle((o["x"], o["y"]), o["w"], o["h"],
                                      linewidth=1.5, edgecolor="#8B1E1E",
                                      facecolor="#E57373", zorder=2)
            self.ax.add_patch(patch)
            self.obstacle_patches.append(patch)
        self.lidar.update_obstacles(self.obstacles)  # LIAISON : le lidar voit le monde reel
        self.canvas.draw_idle()

    def generer_obstacles(self):
        """Seme N petits obstacles au hasard, hors de la zone du robot."""
        try:
            n = int(self.nb_obstacles_var.get())
        except (tk.TclError, ValueError):
            n = NB_OBSTACLES_DEFAUT
        n = max(1, min(40, n))
        x, y, _ = self.robot.get_true_pose()
        zones = [(POSE_INITIALE[0], POSE_INITIALE[1], 1.5), (x, y, 1.5)]
        self.obstacles[:] = generer_obstacles_aleatoires(n, rng=self.rng, zones_interdites=zones)
        self._appliquer_obstacles()
        self.status_bar.config(text=f"{len(self.obstacles)} petits obstacles aléatoires placés.")

    def obstacle_imprevu(self):
        """Fait surgir UN petit obstacle devant le robot (distance aleatoire)."""
        rect = generer_obstacle_devant(self.robot.get_true_pose(), rng=self.rng)
        if rect is None:
            self.status_bar.config(text="Impossible : le robot est trop près du bord pour placer un obstacle devant lui.")
            return
        self.obstacles.append(rect)
        self._appliquer_obstacles()
        self.status_bar.config(text="Obstacle imprévu apparu devant le robot.")

    def effacer_obstacles(self):
        self.obstacles.clear()
        self._appliquer_obstacles()
        self.status_bar.config(text="Obstacles effacés.")

    def _maj_zones(self):
        """Place les cones d'arret/alerte devant (ou derriere) le robot."""
        x, y, theta = self.robot.get_true_pose()
        cap = math.degrees(theta) + (180.0 if self._reverse else 0.0)
        for zone in (self.zone_alerte, self.zone_arret):
            zone.set_center((x, y))
            zone.set_theta1(cap - DEMI_CONE_DEG)
            zone.set_theta2(cap + DEMI_CONE_DEG)

    def tenter_reprise(self):
        ok = self.sm.resume_si_possible(self.robot)
        if ok:
            self._on_command_change()  # reapplique la commande des curseurs : le robot repart
            self.status_bar.config(text="Reprise effectuée.")
        elif self.sm.journal and self.sm.journal[-1].raison == "obstacle_trop_proche":
            self.status_bar.config(text="Reprise refusée : obstacle trop proche devant le robot. Effacez-le ou réinitialisez.")
        else:
            self.status_bar.config(text="Reprise refusée : la situation est encore critique.")

    def start(self):
        if not self.running:
            self.running = True
            self.status_bar.config(text="Simulation en cours...")
            self._loop()

    def pause(self):
        self.running = False
        self.status_bar.config(text="En pause.")

    def reset(self):
        self.pause()
        self.robot.reset(initial_pose=POSE_INITIALE)
        self.sm.reinitialiser()
        self.v_var.set(0.0)
        self.omega_var.set(0.0)
        self.path_found_var.set(True)
        self.capteur_indispo_var.set(False)
        self.balise_coupee_var.set(False)
        self._reverse = False
        self.obstacles.clear()
        self._appliquer_obstacles()
        self.localizer = Localizer(initial_pose=POSE_INITIALE)  # reinitialise la localisation aussi
        self.incertitude_label.config(text="0.000 m")
        self.distance_label.config(text="—", foreground="")
        self.view.reset_trail()
        self.journal_box.delete(0, tk.END)
        self._maj_zones()
        self.canvas.draw_idle()
        self._update_labels()
        self.status_bar.config(text="Réinitialisé.")

    # ------------------------------------------------------------------
    # Boucle
    # ------------------------------------------------------------------
    def _loop(self):
        if not self.running:
            return

        self.robot.step(dt=config.DT)

        # -- Localisation reelle : predict (odometrie) + correct (balises) --
        d_left, d_right = self.odometry.read(config.DT)
        self.localizer.predict(d_left, d_right)
        if not self.balise_coupee_var.get():
            detections = self.landmarks_detector.detect()
            self.localizer.correct(detections)
        self.incertitude_label.config(text=f"{self.localizer.uncertainty:.3f} m")

        if self.capteur_indispo_var.get():
            incertitude, distance = None, None
        else:
            incertitude = self.localizer.uncertainty  # LIAISON : vraie incertitude, plus un curseur manuel
            # LIAISON : vraie mesure lidar, limitee au cone DEVANT le robot (ou derriere en
            # marche arriere) : un obstacle sur le cote ou dans le dos ne declenche rien.
            if self.robot.v < -1e-9:
                self._reverse = True
            elif self.robot.v > 1e-9:
                self._reverse = False
            distance = self.lidar.front_distance(half_angle_deg=DEMI_CONE_DEG, reverse=self._reverse)

        n_avant = len(self.sm.journal)
        etat = self.sm.check(
            self.robot,
            localization_uncertainty=incertitude,
            obstacle_distance=distance,
            path_found=self.path_found_var.get(),
        )
        if len(self.sm.journal) > n_avant:
            ev = self.sm.journal[-1]
            self.journal_box.insert(tk.END, f"t={ev.t:.1f}s  {ev.transition}  ({ev.raison})")
            self.journal_box.see(tk.END)

        self._maj_distance_label(distance)
        self._maj_zones()
        self.view.redraw()
        self.canvas.draw_idle()
        self._update_labels(etat)
        self.after(self.dt_ms, self._loop)

    def _maj_distance_label(self, distance):
        if distance is None:
            self.distance_label.config(text="capteur indisponible", foreground="#C44E52")
        elif distance >= config.LIDAR_MAX_RANGE:
            self.distance_label.config(text=f"aucun (> {config.LIDAR_MAX_RANGE:.0f} m)", foreground="#2A7A2A")
        else:
            if distance < config.OBSTACLE_STOP_DISTANCE:
                couleur = "#C44E52"
            elif distance < config.OBSTACLE_ALERT_DISTANCE:
                couleur = "#E8A33D"
            else:
                couleur = "#2A7A2A"
            self.distance_label.config(text=f"{distance:.2f} m", foreground=couleur)

    def _update_labels(self, etat: EtatSurete = EtatSurete.NOMINAL):
        self.etat_label.config(text=etat.name, foreground=COULEURS_ETAT[etat.name])
        self.status_bar.config(
            text=f"t={self.robot.time:.1f}s — v={self.robot.v:.2f} ω={self.robot.omega:.2f} "
                 f"— stopped={self.robot.stopped}"
        )


def main():
    app = SafetyDemoGUI()
    app.mainloop()


if __name__ == "__main__":
    main()
