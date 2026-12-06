# VisionTrack

VisionTrack suit un marqueur ArUco avec une webcam et estime sa position en 3D. Le programme affiche ses axes, sa profondeur et sa distance à la caméra, puis enregistre les mesures dans un CSV pour analyser les essais.

## Démonstration

https://github.com/user-attachments/assets/862aa108-a42f-4514-9b7b-6a301e5fe039

Vidéo de 54 s · [Télécharger le MP4](docs/assets/demo-visiontrack.mp4)

<details>
<summary>Captures et résultats des essais</summary>

**Suivi 3D et distance à la caméra**

![Suivi 3D du marqueur](docs/assets/suivi-3d-marqueur.png)

**Orientation du marqueur**

![Axes 3D et orientation du marqueur](docs/assets/orientation-marqueur.png)

**Export des mesures dans Excel**

![Coordonnées, distance et temps de traitement dans le CSV](docs/assets/export-mesures-csv.png)

**Comparaison avec les distances relevées à la règle**

![Tableau des 15 relevés de distance](docs/assets/comparaison-distances.png)

</details>

Sur **15 relevés manuels entre 30 cm et 2 m**, l'erreur absolue moyenne est de **5,13 cm** et l'erreur relative moyenne de **4,28 %**. L'écart atteint **20 cm à 2 m**. Ces résultats décrivent cet essai ponctuel ; la répétabilité reste à étudier.

Les [relevés et erreurs calculées](data/mesures-distances.csv) et un [extrait brut de 80 images consécutives](data/extrait-webcam.csv) sont disponibles. Chaque image conserve une ligne dans le CSV ; les coordonnées restent vides si aucune position valide n'est calculée.

## Stack et architecture

**C++17 · OpenCV 5 · CMake · Ninja · GitHub Actions**

| Composant | Rôle |
|---|---|
| `MarkerTracker` | Détection ArUco et estimation de pose avec `solvePnP` / `IPPE_SQUARE` |
| `CsvLogger` | Enregistrement des temps, coordonnées et distances |
| `RunningStats` | Statistiques de traitement et de position |

`apps/` contient les applications caméra, détection, calibration et suivi. Les **11 tests automatisés** couvrent notamment les calculs, le CSV, la calibration, sa sauvegarde et la perte/réapparition du marqueur, sans webcam.

## Installation et lancement

Sous Windows, dans un terminal **MSYS2 UCRT64** :

```bash
git clone https://github.com/RaphaelCordelle/VisionTrack.git
cd VisionTrack
pacman -S --needed mingw-w64-ucrt-x86_64-{gcc,cmake,ninja,opencv}
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Imprimer à **100 %, taille réelle**, puis vérifier les dimensions à la règle :

- [Marqueur ArUco ID 7](docs/assets/marqueur-aruco-id7-80mm.pdf) : `DICT_4X4_50`, carré noir extérieur de **80 mm**.
- [Damier de calibration](docs/assets/damier-calibration-8x6-22mm.pdf) : **8 × 6 cases de 22 mm**, soit **7 × 5 coins intérieurs**, sur un support plat.

Calibrer la webcam avec le damier :

```bash
./build/vt_calibrate.exe 0
```

Appuyer sur **c** lorsque les coins sont reconnus et la feuille immobile. Garder **12 à 20 vues variées**, puis **q** pour enregistrer `calibration.yaml`. **Échap** annule. Le fichier précédent est conservé dans `calibration.yaml.bak`.

Présenter ensuite le marqueur ArUco et lancer le suivi :

```bash
./build/visiontrack.exe --camera 0 --size-mm 80 --calib calibration.yaml --csv measures.csv
```

**q** termine l'enregistrement. Choisir un autre nom de CSV pour conserver les essais précédents. Garder la même caméra, la même résolution et les mêmes réglages optiques après la calibration. Un RMS bas ne garantit pas des distances justes : vérifier plusieurs positions à la règle.
