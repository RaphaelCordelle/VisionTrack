# VisionTrack

Suivi d'un marqueur ArUco en temps réel avec une webcam. Le programme estime sa position et son orientation en 3D, affiche sa distance à la caméra et enregistre les mesures dans un fichier CSV.

Projet développé en C++ avec OpenCV.

## Démonstration

[https://github.com/user-attachments/assets/862aa108-a42f-4514-9b7b-6a301e5fe039](https://github.com/user-attachments/assets/862aa108-a42f-4514-9b7b-6a301e5fe039)

[Vidéo de démonstration (54 s)](docs/assets/demo-visiontrack.mp4)

\<details> \<summary>Captures d'écran\</summary>

**Suivi 3D du marqueur**



**Orientation du marqueur**



**Export des mesures**



**Comparaison avec les mesures à la règle**



\</details>

## Résultats

15 mesures réalisées entre 30 cm et 2 m :

| Indicateur              | Résultat |
| ----------------------- | -------: |
| Erreur absolue moyenne  |  5,13 cm |
| Erreur relative moyenne |   4,28 % |
| Erreur à 2 m            |    20 cm |

La précision diminue à grande distance.

- [Résultats des mesures](data/mesures-distances.csv)
- [Extrait de 80 images consécutives](data/extrait-webcam.csv)

Le CSV contient une ligne par image, même lorsque le marqueur n'est pas détecté.

## Structure du projet

C++17 · OpenCV 5 · CMake · Ninja · GitHub Actions

| Composant       | Fonction                                                          |
| --------------- | ----------------------------------------------------------------- |
| `MarkerTracker` | Détection ArUco et estimation de pose (`solvePnP`, `IPPE_SQUARE`) |
| `CsvLogger`     | Enregistrement des mesures                                        |
| `RunningStats`  | Calcul des statistiques                                           |

Le dossier `apps/` regroupe les applications de capture, de détection, de calibration et de suivi.

11 tests automatisés vérifient les calculs, l'export CSV, la calibration et la gestion de la perte du marqueur. Ils peuvent être exécutés sans webcam.

## Installation

Sous Windows, avec MSYS2 UCRT64 :

```bash
git clone https://github.com/RaphaelCordelle/VisionTrack.git
cd VisionTrack
pacman -S --needed mingw-w64-ucrt-x86_64-{gcc,cmake,ninja,opencv}
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

## Calibration

Imprimer les deux documents à taille réelle (100 %) et vérifier leurs dimensions :

- [Marqueur ArUco ID 7](docs/assets/marqueur-aruco-id7-80mm.pdf) : `DICT_4X4_50`, carré de 80 mm.
- [Damier de calibration](docs/assets/damier-calibration-8x6-22mm.pdf) : 8 × 6 cases de 22 mm (7 × 5 coins intérieurs).

Lancer la calibration :

```bash
./build/vt_calibrate.exe 0
```

Appuyer sur `c` pour capturer une vue du damier. Prendre entre 12 et 20 vues sous différents angles, puis appuyer sur `q` pour sauvegarder `calibration.yaml`.

`Échap` permet d'annuler la calibration. L'ancien fichier est conservé dans `calibration.yaml.bak`.

## Lancement du suivi

```bash
./build/visiontrack.exe --camera 0 --size-mm 80 --calib calibration.yaml --csv measures.csv
```

Présenter le marqueur devant la webcam. Appuyer sur `q` pour arrêter le suivi et terminer l'enregistrement.

Conserver la même résolution et les mêmes réglages caméra que lors de la calibration.
