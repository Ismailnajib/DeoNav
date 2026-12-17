# Projet Robot Mobile Autonome (Gazebo Harmonic & ROS 2 Jazzy)

Ce projet configure une simulation robotique complète intégrant un robot mobile à entraînement différentiel équipé de multiples capteurs, un environnement intérieur complexe multi-pièces avec positions de départ et d'arrivée, la cartographie SLAM en temps réel, ainsi que la visualisation complète dans RViz 2.

---

## 🛠️ Améliorations Apportées au Projet

### 1. Pourquoi la carte SLAM n'apparaissait pas dans RViz (Diagnostic & Corrections)
- **Plugin de capteurs absent** : `gz-sim-sensors-system` n'était pas déclaré dans `indoor_world.sdf`. Gazebo n'exécutait donc aucun capteur physique (ni LiDAR, ni caméra).
- **Nom de frame LiDAR incorrect** : Le topic `/scan` utilisait la frame interne de Gazebo `my_autonomous_robot::base_footprint::lidar` au lieu de `lidar_link`. RViz et SLAM ne trouvaient pas la transformation géométrique (TF).
- **SLAM non lancé** : Aucun nœud SLAM (`slam_toolbox`) n'était démarré dans les fichiers de lancement.
- **Absence de configuration RViz** : RViz s'ouvrait avec une vue vide sans les afficheurs *Map*, *LaserScan*, *TF* et *RobotModel*.
- **Plugin DiffDrive dupliqué** : Une balise `<plugin>` orpheline était présente hors de `<gazebo>` dans l'URDF, empêchant la bonne publication de l'odométrie et des TF.

**Toutes ces anomalies ont été résolues.** Désormais, le LiDAR, la Caméra RGB-D, l'IMU et l'Odométrie publient avec les bons repères ROS 2, et la carte SLAM s'affiche directement dans RViz.

---

### 2. Capteurs Ajoutés et Améliorés sur le Robot (`robot.urdf.xacro`)
1. **LiDAR 2D à 360°** (`/scan` - `sensor_msgs/msg/LaserScan`) :
   - Portée : 0.10 m à 12.0 m
   - Résolution angulaire fine : 720 échantillons (0.5°)
   - Fréquence : 15 Hz avec bruit gaussien réaliste
   - Repère : `lidar_link`
2. **Caméra RGB-D Couleur & Profondeur** :
   - Flux couleur standard : `/camera/image_raw` (`sensor_msgs/msg/Image`)
   - Informations d'étalonnage : `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`)
   - Image de profondeur : `/camera/depth_image` (`sensor_msgs/msg/Image`)
   - Nuage de points 3D : `/camera/points` (`sensor_msgs/msg/PointCloud2`)
   - Repère optique standardisé ROS : `camera_optical_frame`
3. **Centrale Inertielle (IMU)** (`/imu` - `sensor_msgs/msg/Imu`) :
   - Mesures d'accélération linéaire et vitesse angulaire à 50 Hz
   - Repère : `imu_link`
4. **Télémètre Ultrasons / Détection de proximité avant** :
   - Topic : `/ultrasonic/front`
   - Repère : `ultrasonic_link`
5. **Double Roue Folle (Avant + Arrière)** :
   - Évite les oscillations d'assiette (tangage) lors des accélérations/freinages, assurant une cartographie laser parfaitement horizontale.

---

### 3. Environnement Intérieur Complexe (`indoor_world.sdf`)
Le monde simule un bâtiment intérieur complet (12 m x 10 m) comprenant :
- **Salle Ouest** : Zone de départ et salle de repos avec bureaux, canapé et buffets.
- **Couloir Central** : Équipé de piliers cylindriques massifs et de plots pour tester l'évitement d'obstacles.
- **Salle Sud-Est (Logistique)** : Étagères de rangement, piles de caisses de fret et palettes.
- **Salle Nord-Est (Laboratoire)** : Salle d'objectif avec paillasse, barrière déflectrice et équipement technique.

---

### 4. Positions de Départ et d'Arrivée dans les Coins
- **Position de Départ (Coin Sud-Ouest - Cercle Vert)** :
  - Coordonnées par défaut : `(x = -4.5, y = -3.8, yaw = 0.0)`.
  - Matérialisée dans Gazebo par un **disque vert circulaire au sol** (Green Circle) avec anneau extérieur.
  - Le robot apparaît directement sur ce cercle vert au lancement.
- **Position d'Arrivée (Coin Opposé Nord-Est - Cercle Rouge)** :
  - Coordonnées : `(x = 4.5, y = 3.5, yaw = 0.0)`.
  - Matérialisée par un **disque rouge au sol** (Red Circle) et une **balise cylindrique verticale rouge**.
- **Algorithme A\* (A-Star) pour la Planification de Trajectoire** :
  - Nœud dédié `astar_navigator.py` : lit la carte SLAM `/map`, applique une dilatation de sécurité sur les obstacles, exécute l'algorithme de recherche A* avec heuristique euclidienne, lisse la trajectoire et pilote le robot de façon autonome via `/cmd_vel` jusqu'au coin rouge !
  - Affichage en temps réel du chemin A* dans RViz (`/plan`).

---

## 🚀 Guide d'Utilisation

### 1. Compiler le Workspace
Dans le terminal :
```bash
cd ~/Music/Gazebo-learning
colcon build --symlink-install
source install/setup.bash
```

### 2. Lancer la Simulation Complète (Gazebo + Robot + SLAM + RViz)
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch my_robot_project spawn_robot.launch.py
```
*Le robot apparaît dans le coin Sud-Ouest sur le **cercle vert**. La balise d'objectif se trouve dans le coin opposé Nord-Est sur le **cercle rouge**.*

---

### 3. Exécuter l'Algorithme A\* et Piloter le Robot vers l'Objectif Rouge
Dans un nouveau terminal :
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/my_robot_project/scripts/astar_navigator.py
```
*Le nœud calcule la trajectoire optimale avec l'algorithme **A\*** jusqu'au cercle rouge `(4.5, 3.5)`, trace le chemin dans RViz, et conduit le robot de manière autonome jusqu'à destination en évitant les obstacles !*

---

### 4. (Alternative) Conduite Manuelle au Clavier
Dans un terminal :
```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

### 5. Envoyer l'Objectif via Nav2 ou l'outil RViz
- Via le script d'objectif :
  ```bash
  python3 src/my_robot_project/scripts/send_goal.py --x 4.5 --y 3.5
  ```
- Ou en cliquant sur le bouton **2D Goal Pose** directement dans la barre d'outils de RViz.

---

### 5. Sauvegarder la Carte SLAM Générée
Lorsque vous avez exploré le monde :
```bash
ros2 run nav2_map_server map_saver_cli -f ~/Music/Gazebo-learning/my_indoor_map
```
Deux fichiers seront générés : `my_indoor_map.yaml` et `my_indoor_map.pgm`.

---

### 6. Lancement Modulaire des Composants
- **Lancer uniquement le SLAM** :
  ```bash
  ros2 launch my_robot_project slam.launch.py
  ```
- **Lancer la Navigation Nav2** (planification de trajectoire autonome) :
  ```bash
  ros2 launch my_robot_project navigation.launch.py
  ```
