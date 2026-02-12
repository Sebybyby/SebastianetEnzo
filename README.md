# Projet Drone ROS2

Mission autonome d'un drone en simulation Gazebo:
- spawn de 4 boites numerotees;
- spawn de 3 pylones (obstacles);
- vol autonome avec evitement simple;
- atterrissage successif sur chaque boite.

## Prerequis

- Ubuntu + ROS2 (environnement `colcon`)
- Gazebo
- Python 3

## Structure utile

- `src/drone_square/launch/square_with_pylons.launch.py`: lance la simulation + spawn boites/pylones.
- `src/drone_square/drone_square/square_flight.py`: controle du drone (takeoff, trajectoire, landing).
- `src/drone_square/drone_square/box_spawner.py`: spawn des boites.
- `src/drone_square/drone_square/pylon_spawner.py`: spawn des pylones.

## Build

Depuis la racine du workspace:

```bash
colcon build
source install/setup.bash
```

## Lancement rapide

1. Lancer la simulation avec boites + pylones:

```bash
source install/setup.bash
ros2 launch drone_square square_with_pylons.launch.py
```

2. Dans un second terminal, lancer la mission:

```bash
source install/setup.bash
ros2 run drone_square square_flight
```

3. Dans le terminal de `square_flight`, appuyer sur `D` pour demarrer (takeoff).

## Commandes ROS2 utiles

Takeoff manuel:

```bash
ros2 topic pub -1 /drone/takeoff std_msgs/msg/Empty "{}"
```

Land manuel:

```bash
ros2 topic pub -1 /drone/land std_msgs/msg/Empty "{}"
```

Arret/reset:

```bash
ros2 topic pub -1 /drone/reset std_msgs/msg/Empty "{}"
```

## Personnalisation

- Positions des boites: modifier `fixed_positions` dans `src/drone_square/launch/square_with_pylons.launch.py`.
- Positions des pylones: modifier `fixed_positions` du noeud `pylon_spawner` dans ce meme fichier.
- Parametres de vol (vitesse, tolerances, evitement): modifier `src/drone_square/drone_square/square_flight.py`.

## Notes

- Le controleur lit la pose sur `/drone/gt_pose`.
- Les commandes de vitesse sont publiees sur `/drone/cmd_vel`.
- Les topics d'action sont `/drone/takeoff`, `/drone/land`, `/drone/reset`.
