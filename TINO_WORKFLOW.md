🎯 Rôle 5 — Expérimentation, Sûreté et Qualité : suivi de travail
Tino — M2 SDIA
	
Dernière mise à jour	Arrêt de proximité + petits obstacles aléatoires dans l'interface (voir « Phase 6 »)
Statut global	✅ Rôle complet — code ET rapport (sections 5 et 6, PDF)
Branche	`feature/surete-experimentation`
Tests	148 passent (13 SafetyManager, 9 capteurs, 28 arrêt de proximité, + ceux des autres rôles)
Sources lues
✅ `Cadrage_Mini_Projet_Robotique_Mobile.pdf`
✅ Code source du dépôt (`safety/safety_manager.py` en stub, `simulation/simulator.py`, `robot/robot.py`, `localization/localization.py`)
✅ `ROLE3_WORKFLOW.md` (Koja) — section « Guide pour Role 5 (Tino) »
---
1. Exigences officielles du Rôle 5
D'après le cadrage (section 4 « Architecture logicielle » et section 5 « Métriques »), l'étage « Garantir » de la boucle de navigation revient à ce rôle :
Surveillance de la cohérence des capteurs et de l'incertitude de localisation
Arrêt sûr si nécessaire (aucun chemin trouvé, position estimée trop incertaine)
Journalisation complète à chaque pas de temps, pour permettre le rejeu d'un essai
Campagne d'essais : au moins 10 essais nominaux + 3 cas limites, répétés pour A* et RRT
Métriques : taux de succès, temps de mission, longueur du trajet, distance minimale aux obstacles, erreur de localisation, temps de replanification
2. Contexte du dépôt
Équipe : Malala (Rôle 1, cinématique), Koja (Rôle 3, planification/commande, et module `security/`), Dally (Rôle 4, simulation/intégration), Tino (Rôle 5).
Le dépôt contient un dossier `security/` (intrusion, alertes, sirène) qui n'existe pas dans les cinq rôles d'origine du cadrage. Il a été implémenté par Koja.
Les modules de localisation (`localization/localization.py`, `sensors/odometry.py`, `sensors/landmarks.py`) sont réellement implémentés et utilisés par ce rôle (voir Jour 4).
---
3. Checklist principale
Phase 1 — Setup et compréhension ✅ TERMINÉE
[x] Récupérer le dépôt, comprendre `Robot`, `Simulator`, les points d'extension (`sim.on_safety`, etc.)
[x] Lire le stub `safety/safety_manager.py` (déjà très documenté par l'équipe)
[x] Vérifier l'interface réelle de `Robot` (`emergency_stop()`, `resume()`, `robot.time`, `robot.security`)
[x] Vérifier l'interface de `Localizer.uncertainty` (float, en mètres)
[x] Créer la branche `feature/surete-experimentation`
Phase 2 — SafetyManager ✅ TERMINÉE
[x] Implémenter `safety/safety_manager.py` (classe `SafetyManager`)
[x] Machine à états `NOMINAL / ALERTE / ARRET_SUR`
[x] Détection « aucun chemin valide » (échecs de replanification consécutifs, seuil configurable)
[x] Détection « localisation trop incertaine » (seuil configurable, `config.LOCALIZATION_UNCERTAINTY_MAX`)
[x] Détection « capteur critique indisponible » (aucune mesure reçue → arrêt par prudence)
[x] Réception (et non relai) des informations d'intrusion depuis `security/alert_manager.py` : `intrusion_confirmed` / `intrusion_danger` sont reçus en paramètres de `check()`, jamais interrogés directement (corrigé le 25/08, voir Jour 6 : le design initial poussait vers un `alert_manager.notify()` inexistant)
[x] Journal des transitions d'état (base pour le rejeu et le rapport)
[x] `resume_si_possible()` : reprise toujours explicite, jamais automatique dans `check()`
[x] Tests unitaires (`tests/test_safety.py`) — 13 tests
Commit : `feat(safety): implémente SafetyManager (arrêt sûr, journal, reprise)`
Phase 3 — Tests et validation ✅ TERMINÉE
[x] 13 tests unitaires du SafetyManager (nominal, localisation, planification, capteur indisponible, journal, reprise, intrusion)
[x] Non-régression : 74/74 tests du dépôt passaient à ce stade (safety + tous les autres rôles)
Phase 4 — Campagne d'essais statistique ✅ TERMINÉE
[x] Étendre `scenario_replanification()` (Koja) avec 2 paramètres optionnels (`unexpected_obstacle`, `obstacle_time`) — défauts inchangés, vérifié sans régression
[x] Ajouter le champ `path_found_after_replan` aux métriques, pour distinguer « aucun chemin trouvé » d'un simple timeout
[x] Créer `experiments/campagne_essais.py` :
10 essais nominaux (position et instant de l'obstacle imprévu variables, déterministes)
Cas limite 1 : obstacle sur le chemin le plus court
Cas limite 2 : couloir totalement bloqué (aucun détour possible)
Branchement du `SafetyManager` sur le cas limite 2 : vérifie que `ARRET_SUR` se déclenche quand `planner.plan()` ne trouve rien
Agrégation (taux de succès, moyenne et écart-type du temps de replanification)
Export CSV détaillé + résumé texte dans `results/features_experimentation/`
[x] Exécuté pour A* et RRT (12 essais chacun) — 92 % de succès, arrêts sûrs attendus/confirmés = 1/1 pour les deux algorithmes
Commit : `feat(experiments): campagne d'essais statistique (10 nominaux + 2 cas limites)`
Phase 5 — Intégration finale et rapport ✅ TERMINÉE
[x] Démo visuelle (`experiments/demo_safety.py`) : rejoue le cas limite « couloir bloqué » avec `SafetyManager.check()` appelé réellement à chaque pas ; produit un graphique de la trajectoire colorée par état de sûreté + le point exact d'`ARRET_SUR` (`results/features_experimentation/images/safety_arret_sur_*.png`)
[x] Distance minimale aux obstacles sur les essais de replanification : `min_obstacle_dist` disponible sur chaque essai + agrégée (min global) dans `resume_campagne.txt`
[x] Interface Tkinter interactive (`gui/safety_app.py`) : pilotage manuel du robot + panneau de test du SafetyManager en direct (obstacle imprévu, incertitude, capteur indisponible, journal des transitions)
[x] Branchement de `sim.on_safety` dans la boucle d'intégration finale : fait par Dally (`experiments/integration_finale.py`), vérifié et corrigé (voir Jour 7 : ajout du paramètre `intrusion_danger` manquant)
[x] Cas limite 3 (perte de balise) : testé dans `experiments/campagne_localisation.py` (voir Jour 4)
[x] Erreur de localisation (métrique du cahier des charges) : calculée réellement dans `experiments/campagne_localisation.py` (Odometry + LandmarkDetector + Localizer branchés, pas simulés) — voir `results/features_experimentation/resume_localisation.txt`
[x] Capteurs `sensors/lidar.py` et `sensors/cameras.py` : implémentés, testés (9 tests) et branchés réellement (`obstacle_distance` vient désormais du lidar, plus d'une valeur simulée) dans `demo_safety.py`, `campagne_localisation.py` et `gui/safety_app.py`
[x] Rapport — sections 5 et 6 : `Rapport_Sections_5_6_Tino.pdf` (protocole des 5 campagnes, résultats chiffrés, 4 incidents diagnostiqués/corrigés, mécanisme de sûreté, limites connues, tableau des contributions)
Constat de calibration — RÉSOLU (Jour 7) : les balises de mon propre scénario de test étaient trop clairsemées (4, trou volontaire de 8 m) comparées à la réalité du projet (`WAREHOUSE_LANDMARKS`, 9 balises espacées de 7-8 m). Corrigé dans `experiments/campagne_localisation.py` uniquement (aucun changement partagé) : le système est désormais `NOMINAL` sur tous les cas, sauf perte de balise prolongée (≥ 10 s), qui déclenche bien `ARRET_SUR` comme attendu. `LOCALIZATION_PROCESS_NOISE` (partagé, `config.py`) n'a pas été touché : il est déjà bon pour le vrai scénario (`integration_finale.py` réussit, confirmé par Dally via `LANDMARK_DETECTION_RADIUS` passé de 2.0 à 6.0 avant même cette investigation).
Phase 6 — Arrêt de proximité et petits obstacles aléatoires ✅ TERMINÉE
Constat : `SafetyManager.check()` ne se servait pas de `obstacle_distance` pour décider d'un arrêt (valeur seulement journalisée). Dans `gui/safety_app.py`, l'arrêt venait de la case « aucun chemin » cochée automatiquement par un obstacle géant (couloir entier), donc sans lien avec la distance.
[x] `safety/safety_manager.py` : paramètres optionnels `obstacle_stop_distance` / `obstacle_alert_distance` (désactivés par défaut → comportement historique inchangé). Obstacle devant plus près que le seuil d'arrêt → `ARRET_SUR` (raison `obstacle_trop_proche`) ; plus près que le seuil d'alerte → `ALERTE` (le robot continue)
[x] `sensors/lidar.py` : `distance_in_direction()` et `front_distance()` — distance dans un cône de ±30° devant le robot (ou derrière en marche arrière), résolution 1° pour ne pas rater un obstacle de 25 cm. Un obstacle sur le côté ou dans le dos ne déclenche rien
[x] `config.py` : `OBSTACLE_STOP_DISTANCE = 0.45 m`, `OBSTACLE_ALERT_DISTANCE = 1.0 m`
[x] `safety/obstacle_generator.py` (nouveau) : obstacles de 0.25 à 0.5 m, tirés au hasard, espacés, hors de la zone du robot ; obstacle « imprévu » devant le robot
[x] `gui/safety_app.py` : boutons « Semer des petits obstacles au hasard » (N réglable), « Obstacle imprévu devant le robot », « Effacer les obstacles » ; distance à l'obstacle affichée en direct ; cônes alerte/arrêt dessinés
[x] Corrections de l'interface : bouton Réinitialiser (plantait : `incertitude_var` inexistant) ; case « Aucun chemin trouvé » (elle était cochée quand un chemin existait)
[x] Tests : `tests/test_obstacles_proches.py` (28 tests, dont l'interface pilotée en écran virtuel) ; suite complète : 148 tests ; résultats des campagnes inchangés (seuls les temps de calcul en ms varient)
Non intégré volontairement à ce stade : `integration_finale.py` et `auto_patrol.py` n'activent pas encore la règle de proximité (étape suivante).
---
4. Journal de bord
Jour 1 — Setup + SafetyManager
Fait : branche créée, lecture du code existant (stub déjà très documenté, interfaces de `Robot` et `Localizer` claires). Implémentation complète de `SafetyManager` avec machine à états, 13 tests unitaires, 74/74 tests du dépôt passent.
Bloquants : aucun — toutes les interfaces nécessaires (`robot.emergency_stop()`, `localizer.uncertainty`, `planner.plan()` retournant `[]`) étaient déjà définies par les autres rôles.
Décisions :
Reprise de l'arrêt sûr toujours explicite (`resume_si_possible()`), jamais automatique dans `check()`, pour éviter des oscillations arrêt/reprise non contrôlées.
Seuil de tentatives de replanification avant arrêt = 3 (tolérance aux échecs transitoires, cohérent avec la logique de replanification de Koja).
Intrusion confirmée gérée en `no-op` si `security/alert_manager.py` n'est pas branché, pour ne jamais faire planter le système à cause d'un module pas encore prêt (design initial, corrigé au Jour 6 : `security/` était un stub à l'époque, l'interface réelle de Koja est différente et le sens du flux a dû être inversé).
Jour 2 — Campagne d'essais statistique
Fait : extension non cassante de `scenario_replanification()` (Koja) pour paramétrer position et instant de l'obstacle imprévu. Création de `campagne_essais.py` : 10 essais nominaux + 2 cas limites testables, × 2 algorithmes, avec vérification croisée du `SafetyManager` sur le cas « couloir bloqué ». Résultats agrégés et exportés.
Points ouverts à ce moment :
Le cas limite « perte de balise » était considéré comme non testable (disponibilité du module de localisation non vérifiée) → levé au Jour 4.
L'erreur de localisation n'était pas encore calculable : les scénarios utilisaient la pose réelle du robot (`get_true_pose()`), pas une pose estimée comparable → levé au Jour 4.
Décisions :
Ajout du champ `path_found_after_replan` aux métriques plutôt que de deviner l'échec à partir d'autres champs (plus fiable, plus lisible).
Positions et instants d'obstacle déterministes (pas de tirage aléatoire) pour garder les essais reproductibles d'une exécution à l'autre.
Jour 3 — Distance minimale aux obstacles (replanification)
Fait : ajout de `min_obstacle_dist` à `scenario_replanification()` (elle n'était calculée que côté patrouille). Calcul sur tout l'historique du robot, en tenant compte du moment d'apparition de l'obstacle imprévu (obstacles actifs différents avant/après `obstacle_time`). Métrique agrégée (min global) ajoutée au résumé de la campagne.
Bloquants : aucun — réutilise `_min_dist_to_rects()` déjà écrite.
Décisions : calcul factorisé dans une fonction dédiée (`_min_obstacle_dist_sur_trajet`) appelée à chaque point de sortie de `scenario_replanification()` (4 `return` possibles), plutôt que dupliqué — évite les incohérences si un cas est oublié.
À faire ensuite :
Branchement réel de `sim.on_safety` dans la boucle finale → attend Dally (fait depuis, voir Jour 7).
`security/` (intrusion_detector, alert_manager, speaker) → fait par Koja depuis (voir Jour 6), lien corrigé avec `SafetyManager`.
Jour 4 — Erreur de localisation + cas limite perte de balise
Fait : vérification sur le dépôt à jour que `localization/localization.py`, `sensors/odometry.py` et `sensors/landmarks.py` sont réellement implémentés (pas des stubs) — le blocage supposé n'était pas réel. Création de `experiments/campagne_localisation.py` : branche Odometry + LandmarkDetector + Localizer réellement dans une boucle de simulation, calcule l'erreur de localisation (position réelle vs estimée) et teste le cas limite « perte de balise » (balises rendues indétectables 3 s pendant la replanification).
Bloquants : aucun côté code. Un problème de calibration (pas un bug) : les 4 balises « points de contrôle » sont à plus de 4,5 m du corridor de test de replanification (hors du rayon de détection de 2,0 m), donc inutilisables telles quelles pour ce scénario. Balises dédiées définies le long du corridor à la place (documenté dans le fichier).
Décisions : ne pas modifier `security/` (hors périmètre) — nouveau module entièrement indépendant, qui n'utilise que des modules déjà finis.
Jour 5 — Capteurs lidar et caméras
Fait : implémentation de `sensors/lidar.py` (`LidarSensor`, scan 360° par intersection rayon/rectangle, méthode des slabs) et `sensors/cameras.py` (caméra frontale + surveillance, champ de vision et portée). 9 tests avec géométrie vérifiée à la main. Lidar branché réellement dans `demo_safety.py`, `campagne_localisation.py` et `gui/safety_app.py` : `obstacle_distance` n'est plus simulé en dur, il vient du capteur.
Bloquants : aucun.
Décisions : `Camera.observe()` produit un contrat de données (`{"x","y","distance","angle_deg","camera"}`) documenté pour `security/intrusion_detector.py` — confirmé utilisé tel quel par Koja (`from sensors.cameras import Camera`, mêmes noms de paramètres), aucune adaptation nécessaire.
Jour 6 — Correction de la liaison SafetyManager ↔ `security/`, démo bout-en-bout
Fait : Koja a implémenté `security/` (intrusion_detector.py, alert_manager.py, speaker.py) et documenté l'interface attendue avec `SafetyManager`. Un audit complet du code (sur demande explicite) a révélé que mon design initial était faux : `SafetyManager._declencher_alerte()` appelait `alert_manager.notify(...)`, une méthode qui n'existe pas — code mort, jamais déclenché. L'interface réelle est inversée : l'appelant lit `am.get_intrusion_confirmed()` et `am.is_danger()`, puis les passe à `SafetyManager.check()`.
Corrigé : suppression de `_declencher_alerte`, ajout du paramètre `intrusion_danger` qui déclenche un arrêt d'urgence réel (auparavant, aucune intrusion ne pouvait arrêter le robot, contrairement à ce que documentait `security/` : « am.is_danger() → arrêt urgence »).
Créé `experiments/demo_intrusion.py` : premier scénario bout-en-bout reliant IntrusionDetector → AlertManager → Speaker + SafetyManager, avec vérification automatique de cohérence (alarme et arrêt uniquement au niveau DANGER, jamais avant).
Bloquants : aucun côté code.
Décisions : `intrusion_confirmed` seul (niveau INFO/WARNING) place le système en ALERTE (vigilance) sans arrêter le robot ; seul `intrusion_danger` (niveau DANGER) déclenche `ARRET_SUR`, conformément à la documentation de `security/`.
Constat de calibration — RÉSOLU (Jour 7) : `DETECTION_COOLDOWN` / `ALERT_RESOLUTION_DELAY` centralisés dans `config.py` (codés en dur dans `security/*.py`), avec `ALERT_RESOLUTION_DELAY = 3.0 s > DETECTION_COOLDOWN = 2.0 s`. Plus d'oscillation : progression propre nominal → info → warning → danger, vérifiée dans `resume_intrusion.txt`.
Jour 7 — Recalibration localisation/intrusion, correction de `integration_finale.py`
Fait :
`experiments/integration_finale.py` (fichier de Dally, intégration réelle des 6 modules) appelait `SafetyManager.check()` sans `intrusion_danger` → corrigé ; la patrouille complète (A* et RRT) réussit toujours après coup.
Diagnostic du « constat de calibration » localisation du Jour 6 : ce n'était pas un problème de `LOCALIZATION_PROCESS_NOISE` (déjà bon, confirmé par le succès de `integration_finale.py`) mais mes propres balises de test dans `campagne_localisation.py`, trop clairsemées par rapport à la réalité du projet → corrigé (densité alignée sur `WAREHOUSE_LANDMARKS`). Vérifié avec plusieurs durées de perte de balise (3/6/10/15 s) : tolérant aux pertes courtes, déclenche `ARRET_SUR` à partir de 10 s — comportement attendu confirmé.
`DETECTION_COOLDOWN` / `ALERT_RESOLUTION_DELAY` centralisés dans `config.py` : l'oscillation du niveau d'alerte est corrigée.
Bloquants : aucun.
Décisions :
Ne pas toucher `LOCALIZATION_PROCESS_NOISE` (config partagée, déjà bonne) : corriger la densité des balises dans mon propre fichier de test uniquement, zéro risque de régression sur le travail des autres.
Pour l'intrusion, centraliser dans `config.py` plutôt que changer les défauts codés en dur de `security/`, pour rester cohérent avec le reste du projet et permettre un ajustement futur en un seul endroit.
Ajout de `random.seed()` dans `campagne_localisation.py` (manquant : résultats non reproductibles d'une exécution à l'autre à cause du bruit d'odométrie non seedé).
Jour 8 — Rédaction du rapport final (sections 5 et 6)
Fait : rédaction complète des sections 5 (protocole expérimental, résultats et incidents) et 6 (sûreté, limites connues et contributions) du rapport final du groupe, en PDF (`Rapport_Sections_5_6_Tino.pdf`). Contenu : méthodologie des 5 campagnes, résultats chiffrés de chacune (tableaux), les 4 incidents réels diagnostiqués et corrigés au fil du projet (constat / diagnostic / correction), explication du mécanisme de sûreté, 4 limites connues assumées honnêtement, tableau récapitulatif des livrables du rôle.
Bloquants : aucun.
Décisions : présenter l'échec de la patrouille A* dans l'intégration finale (4/7 points, `ARRET_SUR`) comme un incident révélateur plutôt que de le cacher — il illustre que le mécanisme de sûreté fonctionne même quand la planification échoue réellement, conformément au critère de réussite du cahier des charges.
Mise à jour — Arrêt de proximité et interface
Fait : voir « Phase 6 » ci-dessus (règle de proximité optionnelle dans `SafetyManager`, cône lidar avant, petits obstacles aléatoires dans l'interface, 28 nouveaux tests).
Bloquants : aucun.
Décisions : règle de proximité optionnelle et désactivée par défaut, pour ne modifier aucun résultat existant (campagnes, démos, intégration finale) ; intégration dans la boucle finale laissée pour l'étape suivante.
---
5. Interface publique de mes modules
SafetyManager
```python
from safety.safety_manager import SafetyManager, EtatSurete

sm = SafetyManager(
    obstacle_safe_distance=config.OBSTACLE_SAFE_DISTANCE,
    localization_uncertainty_max=config.LOCALIZATION_UNCERTAINTY_MAX,
    tentatives_max_replanification=3,
    # Optionnels (désactivés par défaut) : arrêt de proximité
    obstacle_stop_distance=config.OBSTACLE_STOP_DISTANCE,      # obstacle devant plus près → ARRET_SUR
    obstacle_alert_distance=config.OBSTACLE_ALERT_DISTANCE,    # obstacle devant plus près → ALERTE
)

# À chaque pas de la boucle de simulation (via sim.on_safety) :
etat = sm.check(
    robot,
    localization_uncertainty=localizer.uncertainty,    # float, m
    obstacle_distance=lidar.front_distance(),          # float, m (ou None si capteur indisponible)
    path_found=bool(planner.plan(...)),                # False si aucun chemin
    intrusion_confirmed=am.get_intrusion_confirmed(),  # True → ALERTE (niveau INFO/WARNING)
    intrusion_danger=am.is_danger(),                   # True → ARRET_SUR (niveau DANGER)
)
# etat ∈ {EtatSurete.NOMINAL, EtatSurete.ALERTE, EtatSurete.ARRET_SUR}
# robot.emergency_stop() est appelé automatiquement si ARRET_SUR

# Journal des transitions (pour le rejeu / le rapport) :
sm.journal   # liste d'EvenementSurete(t, transition, raison, ...)

# Reprise explicite uniquement :
sm.resume_si_possible(robot)
```
LidarSensor
```python
from sensors.lidar import LidarSensor

lidar = LidarSensor(robot, obstacles=[...])   # obstacles : {"type": "rect", "x", "y", "w", "h"}
lidar.scan()                         # 36 distances sur 360°
lidar.min_distance()                 # plus proche obstacle, toutes directions
lidar.front_distance()               # plus proche obstacle dans le cône avant (±30°)
lidar.front_distance(reverse=True)   # idem derrière le robot (marche arrière)
```
Campagne d'essais
```python
from experiments.campagne_essais import lancer_campagne, agreger, sauvegarder

resultats = lancer_campagne(planner_name="astar", n_nominaux=10, verbose=True)
resume = agreger(resultats)
# resume : taux_succes, temps_replanification_moy_ms, ecart-type,
#          nb_arrets_surs_attendus / confirmes

sauvegarder({"astar": resultats}, {"astar": resume})
# → results/features_experimentation/campagne_essais.csv
# → results/features_experimentation/resume_campagne.txt
```
6. Points d'attention pour l'intégration (Dally)
`SafetyManager.check()` doit être appelé avant `command_fn` dans la boucle (comme `on_safety` dans `simulation/simulator.py`), pour que `robot.emergency_stop()` prenne effet sur le pas courant.
Ne jamais appeler `robot.resume()` directement depuis un autre module : toujours passer par `resume_si_possible()`, pour garder la décision de reprise centralisée.
`obstacle_distance` vient d'un vrai `LidarSensor` (voir `sensors/lidar.py`) ; `None` (capteur indisponible) déclenche toujours un arrêt par prudence.
Pour activer l'arrêt de proximité dans la boucle finale : construire le `SafetyManager` avec `obstacle_stop_distance` / `obstacle_alert_distance` et lui passer `lidar.front_distance()` (cône avant) plutôt qu'un minimum à 360°.
7. Interface avec les autres rôles
Rôle	Statut	Détail
Rôle 1 (Malala — Cinématique)	✅	Aucune dépendance bloquante : `robot.emergency_stop()` / `resume()` déjà disponibles et stables, utilisés tels quels
Rôle 2 (Perception / Localisation)	✅	Module complet et fonctionnel (`Localizer`, `Odometry`, `LandmarkDetector`) — vérifié et réellement utilisé dans `experiments/campagne_localisation.py`. Ne bloque rien pour ce rôle
Rôle 3 (Koja — Planification / Commande)	✅	Interface stable (`planner.plan()` retourne `[]` en cas d'échec, `scenario_replanification()` étendu sans casser le code existant). Guide dédié dans `ROLE3_WORKFLOW.md`
Rôle 4 (Dally — Simulation / Intégration)	✅	Branchement réel de `sim.on_safety` fait dans `experiments/integration_finale.py` ; vérifié et corrigé (ajout de `intrusion_danger`, Jour 7)
Sécurité (`security/`)	✅	Implémenté par Koja (intrusion_detector.py, alert_manager.py, speaker.py). Liaison corrigée au Jour 6 : `AlertManager.get_intrusion_confirmed()` et `.is_danger()` sont lus par l'appelant et passés à `SafetyManager.check(intrusion_confirmed=..., intrusion_danger=...)`. Corrigé, testé, démontré dans `experiments/demo_intrusion.py`
8. Convention Git
Branche : `feature/surete-experimentation`
Messages : `feat(safety): ...` / `feat(experiments): ...`
Modifications hors de mon périmètre : uniquement des ajouts non cassants à `experiments/run_experiments.py` (paramètres optionnels, défauts inchangés, vérifié sans régression)
9. Fichiers créés ou modifiés par le Rôle 5
Fichier	Statut	Description
`safety/safety_manager.py`	Modifié (stub → implémentation)	`SafetyManager` complet ; liaison corrigée (suppression du relai cassé vers `alert_manager.notify()`, ajout de `intrusion_danger`) ; règle de proximité optionnelle
`safety/obstacle_generator.py`	Nouveau	Petits obstacles aléatoires et obstacle imprévu devant le robot
`tests/test_safety.py`	Nouveau	13 tests unitaires
`tests/test_sensors.py`	Nouveau	9 tests (lidar + caméras)
`tests/test_obstacles_proches.py`	Nouveau	28 tests (cône lidar, arrêt de proximité, générateur, interface en écran virtuel)
`tests/_gui_safety_app_driver.py`	Nouveau	Pilote de test de l'interface (lancé par `test_obstacles_proches.py`)
`experiments/campagne_essais.py`	Nouveau	Campagne statistique (10 nominaux + 2 cas limites, × 2 algorithmes)
`experiments/run_experiments.py`	Modifié (ajouts)	2 paramètres optionnels + 1 champ de métrique sur `scenario_replanification()` (code existant préservé)
`experiments/campagne_localisation.py`	Nouveau	Erreur de localisation + cas limite perte de balise (localisation réelle)
`experiments/demo_safety.py`	Nouveau	Démo visuelle (graphique) du SafetyManager
`experiments/demo_intrusion.py`	Nouveau	Démo bout-en-bout IntrusionDetector → AlertManager → Speaker + SafetyManager
`experiments/integration_finale.py`	Modifié (correction, fichier de Dally)	Ajout de `intrusion_danger`, manquant depuis sa création
`gui/safety_app.py`	Nouveau	Interface Tkinter interactive de test du SafetyManager (petits obstacles aléatoires, arrêt de proximité)
`sensors/lidar.py`	Nouveau (stub → implémentation)	`LidarSensor` : scan 360° + distance dans un cône avant
`sensors/cameras.py`	Nouveau (stub → implémentation)	Caméra frontale + surveillance
`config.py`	Modifié (ajouts)	`DETECTION_COOLDOWN`, `ALERT_RESOLUTION_DELAY` (centralisés), `OBSTACLE_STOP_DISTANCE`, `OBSTACLE_ALERT_DISTANCE`
`security/intrusion_detector.py`, `security/alert_manager.py`	Modifiés (recalibration)	Défauts branchés sur `config.py` au lieu de valeurs en dur
`results/features_experimentation/`	Nouveau	Résultats agrégés (CSV + résumés texte, campagnes essais + localisation + intrusion)
`Rapport_Sections_5_6_Tino.pdf`	Nouveau	Sections 5 et 6 du rapport final
`TINO_WORKFLOW.md`	Nouveau (ex `ROLE5_WORKFLOW.md`)	Ce fichier
10. Historique des commits
Date	Commit	Fichiers	Tests
J+X	`feat(safety): implémente SafetyManager (arrêt sûr, journal, reprise)`	`safety/safety_manager.py`, `tests/test_safety.py`	74 pass (13 safety + 61 existants)
J+X	`feat(experiments): campagne d'essais statistique (10 nominaux + 2 cas limites)`	`experiments/campagne_essais.py` (nouveau), `experiments/run_experiments.py` (ajouts), `results/features_experimentation/`	74 pass (aucune régression)
J+X	`feat(experiments): erreur de localisation + cas limite perte de balise`	`experiments/campagne_localisation.py` (nouveau), `campagne_localisation.csv`, `resume_localisation.txt`	74 pass (aucune régression)
