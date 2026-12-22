# Vier Roboter im Restaurant

Drei Serviceroboter bedienen je fünf Tische. Ein vierter Roboter übernimmt in der Küche die Teller. Neun Fußgänger bewegen sich mit wechselnden Zielen und Geschwindigkeiten durch die Gänge.

![Der violette Küchenroboter am Übergabeplatz des grünen Serviceroboters](docs/kueche.webp)

**Übergabe auf Abruf.** Sobald Nav2 die erste Rückkehr bestätigt, fährt der violette Küchenroboter zum passenden Platz. Weitere Ankünfte warten in einer Warteschlange. Nach vier Sekunden simulierter Übergabe darf der jeweilige Serviceroboter wieder losfahren.

## Inbetriebnahme und Fehlersuche

Zwei Roboter standen vor der Küche, ohne ihr Ziel zu bestätigen. Der DWB-Regler konnte schon bei 25 cm Abstand zur Enddrehung wechseln, während die Zielprüfung 13 cm verlangte. Mit 20 cm für die Drehung und 25 cm für die Zielprüfung funktionierte die Abholung im Live-Test.

![Vier Roboter im Restaurant mit drei Servicebereichen und violetter Küchenspur](docs/service.webp)

## Technik

- **ROS 2 Jazzy und Python** koordinieren vier getrennte Namespaces und die Auftragsfolge.
- **Gazebo Harmonic und C++** simulieren das Restaurant und die Fußgänger.
- **Nav2 und RViz2** ermöglichen Navigation mit LiDAR, Kollisionsüberwachung und Positionsanzeige.

## Start

Vorausgesetzt werden ROS 2 Jazzy Desktop mit Nav2, nav2_minimal_tb3_sim, ros_gz und xacro sowie Gazebo Sim 8 mit Entwicklungsdateien, CMake, C++17, Zsh, NumPy, SciPy, Pillow und PyYAML.

```sh
./restaurant.zsh --check
./restaurant.zsh
```

Der Trockenlauf prüft 15 Tischziele, Rückfahrten und Übergaben mit simulierten Nav2-Antworten. Im Live-Betrieb protokolliert die [Auftragssteuerung](restaurant/service.py) die Fahrten in `fahrten.csv` im angezeigten Protokollordner. Strg+C beendet die Simulation.
