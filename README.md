# Bras robotique 4 axes — URDF/Xacro & MoveIt 2

Modélisation d'un bras robotique industriel (4 axes + pince) sous **ROS 2 Jazzy**, décrit en **Xacro**, visualisé dans **RViz 2** et intégré dans un pipeline de planification de trajectoires **MoveIt 2**.

> TP Robotique Industrielle — Master 1 IA & Robotique
> Auteur : Frederic Begue

---

## 1. Présentation du robot et du travail réalisé

Le robot est un bras manipulateur léger composé d'une base rotative, de deux segments de bras (épaule et avant-bras) et d'une pince parallèle à deux doigts.

**Chaîne cinématique :**

| Link | Mesh | Joint (parent → enfant) | Type | Mouvement |
|------|------|--------------------------|------|-----------|
| `base_link` | `basement.STL` | `world → base_link` (`virtual_joint`) | fixed | ancrage au monde |
| `base_plate` | `base_plate.STL` | `base_link → base_plate` (`joint1`) | revolute (axe Z) | rotation de la base |
| `forward_drive_arm` | `forward_drive_arm.STL` | `base_plate → forward_drive_arm` (`joint2`) | revolute | épaule |
| `horizontal_arm` | `horizontal_arm.STL` | `forward_drive_arm → horizontal_arm` (`joint3`) | revolute | coude |
| `claw_support` | `claw_support.STL` | `horizontal_arm → claw_support` | fixed | poignet (maintenu horizontal par le parallélogramme) |
| `gripper_right` | `right_finger.STL` | `claw_support → gripper_right` (`joint4`) | revolute | doigt droit (pince) |
| `gripper_left` | `left_finger.STL` | `claw_support → gripper_left` (`joint5`) | revolute + `mimic` | doigt gauche (suit `joint4` en sens inverse) |

Le travail réalisé couvre :

- la **description complète** du robot en Xacro (links, visuels, collisions, inerties) ;
- la définition des **joints** (types, origines, axes, limites) et d'un joint **mimic** pour la pince ;
- la **visualisation** dans RViz 2 avec `robot_state_publisher` + `joint_state_publisher_gui` ;
- la génération d'un **package MoveIt 2** via le Setup Assistant (groupe `arm`, matrice SRDF, contrôleurs) ;
- le **test de planification et d'exécution** de trajectoires en simulation.

Deux packages :
- `my_robot_description` — description du robot (urdf/, meshes/, launch/, rviz/, config/) ;
- `my_robot_moveit_config` — configuration MoveIt 2 générée.

---

## 2. Choix de la représentation : URDF vs Xacro

**Choix retenu : Xacro.**

**Critère décisif :** les données de positionnement fournies utilisent des expressions mathématiques comme `${PI/2}` et `${PI}`. Or l'URDF pur (XML brut) **n'évalue pas** ces expressions — seul Xacro le fait. Le choix était donc en partie imposé par les ressources.

**Avantages de Xacro dans ce projet :**
- évaluation d'expressions (`${PI/2}`, etc.) ;
- définition de **constantes** réutilisables (propriété `PI`) ;
- **macro** pour les propriétés inertielles (évite de répéter le même bloc sur 7 links) ;
- meilleure lisibilité et maintenabilité.

**Inconvénients :**
- étape de traitement supplémentaire (`xacro` → URDF) avant utilisation ;
- légère abstraction en plus à comprendre pour un débutant.

**Quand aurais-je choisi l'URDF pur ?** Pour un robot trivial (un ou deux links, sans répétition, sans expression mathématique, sans joint mimic), l'URDF direct aurait été plus simple et suffisant.

---

## 3. Hypothèses (masses, inerties, limites articulaires)

Les meshes fournis ne contiennent pas d'information physique ; les valeurs suivantes sont des **estimations assumées**, suffisantes pour la visualisation et la planification MoveIt (qui n'utilise pas la dynamique).

**Masses estimées (bras léger, type impression 3D / servomoteurs) :**

| Link | Masse (kg) |
|------|-----------|
| base_link | 0.5 |
| base_plate | 0.2 |
| forward_drive_arm | 0.2 |
| horizontal_arm | 0.2 |
| claw_support | 0.1 |
| gripper_right / gripper_left | 0.05 chacun |

**Inerties :** tenseur **diagonal simplifié** (`ixx = iyy = izz = 1e-3`, produits d'inertie nuls). C'est une approximation grossière, justifiée par le fait que MoveIt planifie de la cinématique, pas de la dynamique.

**Limites articulaires :**
- vitesse max : `1.0 rad/s` ; accélération max : `1.0 rad/s²` (limites activées) ;
- position : `joint1` ∈ [−π, π] (rotation de base), `joint2`/`joint3` ∈ [−π/2, π/2] ;
- pince (`joint4`/`joint5`) ∈ [0, π/4] ;
- facteurs d'échelle vitesse/accélération MoveIt laissés à `0.1` (mouvements lents, sécurité).

**Mise à l'échelle des meshes :** les meshes sont appliqués avec un `scale` de `0.01`, conformément aux ressources. Le modèle est donc ~10× plus grand que le robot réel, ce qui n'a pas d'impact sur la validité cinématique.

**Collisions :** la géométrie de collision réutilise les meshes visuels. Une simplification en formes primitives (boîtes/cylindres) serait préférable pour alléger le calcul ; c'est une amélioration possible.

---

## 4. Installation

### Prérequis
- Ubuntu 24.04
- ROS 2 **Jazzy**
- MoveIt 2, ros2_control

### Installation des dépendances
```bash
sudo apt update
sudo apt install ros-jazzy-moveit \
                 ros-jazzy-joint-state-publisher-gui \
                 ros-jazzy-xacro \
                 ros-jazzy-ros2-control \
                 ros-jazzy-ros2-controllers
```

### Compilation
```bash
# Cloner le dépôt dans un workspace ROS 2
mkdir -p ~/ri_ws/src
cd ~/ri_ws/src
git clone https://github.com/lfbegue-udm/m1_bras-robotique.git .

# Compiler
cd ~/ri_ws
colcon build
source install/setup.bash
```

---

## 5. Lancement

### Visualiser le robot dans RViz 2
```bash
cd ~/ri_ws
source install/setup.bash
ros2 launch my_robot_description display.launch.py
```
Bouge les articulations avec la fenêtre **joint_state_publisher_gui**.

### Planifier des trajectoires avec MoveIt 2
```bash
cd ~/ri_ws
source install/setup.bash
ros2 launch my_robot_moveit_config demo.launch.py
```
Dans RViz : **Planning Group** = `arm` → définir un **Goal State** (déplacer le marqueur ou `<random valid>` + Update) → **Plan** → **Execute**.

---

## 6. Captures d'écran

> Dans le dossier `docs/`


---

## 7. Difficultés rencontrées et solutions

| Difficulté | Cause | Solution |
|------------|-------|----------|
| Version d'Ubuntu trop récente (26.04 + ROS « Lyrical ») | `wsl --install` installe la dernière Ubuntu ; pas de binaires MoveIt stables | Installation d'**Ubuntu 24.04 + ROS 2 Jazzy** (cible du sujet, binaires MoveIt disponibles) |
| Pièces empilées / mal placées dans RViz | Origines de joints sous-estimées (~10× trop petites vs taille des meshes mis à l'échelle 0.01) | Calage **pièce par pièce** dans RViz : origines visuelles du sujet + ajustement des origines/axes des joints |
| `move_group` plante au démarrage | `max_velocity` écrit en **entier** (`1`) dans `joint_limits.yaml` alors que MoveIt attend un **double** (`1.0`) | Conversion de toutes les valeurs en doubles |
| Échec de génération de trajectoire (`AddTimeOptimalParameterization`) | Limites d'accélération désactivées (`has_acceleration_limits: false`, `max_acceleration: 0`) | Activation des limites : `has_acceleration_limits: true`, `max_acceleration: 1.0` |
| Package MoveIt créé dans un dossier `~` littéral | Le Setup Assistant n'expanse pas le `~` du chemin de sauvegarde | Déplacement du package dans le vrai `src/` + recompilation propre |
| `controller_manager` introuvable | `ros2_control` non installé par défaut avec MoveIt | `sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers` |

---

## Structure du dépôt
```
ri_ws/src/
├── my_robot_description/
│   ├── urdf/            # my_robot.urdf.xacro
│   ├── meshes/          # fichiers .STL
│   ├── launch/          # display.launch.py
│   ├── rviz/            # display.rviz
│   ├── config/
│   ├── CMakeLists.txt
│   └── package.xml
└── my_robot_moveit_config/   # généré par le MoveIt Setup Assistant
```
