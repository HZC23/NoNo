# Architecture du firmware

## Exécution

`setup()` dans [`NoNo.ino`](../../NoNo.ino) initialise la carte, les périphériques, la configuration SD, puis crée deux tâches FreeRTOS :

| Tâche | Cœur | Priorité | Période demandée | Rôle |
|---|---:|---:|---:|---|
| `controlTask` | 1 | 5 | 10 ms | Entrées Bluepad32, bumper, alimentation moteurs, capteurs, perception, tourelle, navigation et moteurs. |
| `uiTelemetryTask` | 0 | 1 | 100 ms | Commandes série, batterie, sauvegarde des paramètres appris, LCD, LEDs et télémétrie. |

Ces périodes sont des objectifs FreeRTOS, pas des mesures garanties. `loop()` ne pilote pas le robot; il attend une seconde. L'initialisation reste synchrone et peut attendre les périphériques.

## Chaîne de navigation

1. [`sensor_task.cpp`](../../sensor_task.cpp) prend les mesures ultrasoniques et VL53L1X. Le sonar signale les fronts d'écho par ISR; le code envoie une courte impulsion de déclenchement.
2. [`perception.cpp`](../../perception.cpp) conserve des mesures récentes par secteurs et calcule les distances avant, gauche et droite.
3. [`fonctions_motrices.cpp`](../../fonctions_motrices.cpp) applique les priorités de sécurité, le contrôle manuel, le mode sentinelle ou le pilotage autonome.
4. En mode cerveau, [`navigation.cpp`](../../navigation.cpp) relie le robot à [`brain.cpp`](../../brain.cpp). Le cerveau maintient une carte locale, estime le déplacement à partir des commandes moteurs et de la boussole optionnelle, planifie des passages et produit les commandes de vitesse, direction et regard.
5. [`turret_control.cpp`](../../turret_control.cpp) applique le contrôle manuel de tourelle ou le regard demandé par la navigation.

Le cerveau possède une carte d'occupation de 96 × 96 cellules de 5 cm, centrée sur le robot, et une mémoire des zones visitées. Il apprend des facteurs de vitesse, de rotation et de compensation moteur. Ces facteurs sont sauvegardés en NVS; la carte et le point maison restent en RAM et sont perdus au redémarrage. `go:reset` efface la carte et le point maison, mais conserve les facteurs appris.

Les missions disponibles sont l'exploration, le retour au point maison et le suivi. Au démarrage, la maison est l'origine de l'odométrie; `go:here` la replace à la position estimée actuelle. En navigation cerveau, le retour peut être déclenché par `go:home`, une batterie faible ou une perte de manette en mode autonome. Position, maison et carte sont en RAM.

## Modules

| Fichier | Responsabilité |
|---|---|
| [`config.h`](../../config.h) | Broches, constantes et affectation des commandes manette. |
| [`robot.h`](../../robot.h), [`robot.cpp`](../../robot.cpp) | État partagé du robot et valeurs initiales. |
| [`config_store.cpp`](../../config_store.cpp) | Lecture, validation, édition et sauvegarde de `/config.txt`. |
| [`navigation.cpp`](../../navigation.cpp), [`brain.cpp`](../../brain.cpp) | Missions, carte, planification et odométrie estimée. |
| [`perception.cpp`](../../perception.cpp), [`sensor_task.cpp`](../../sensor_task.cpp) | Fusion simple des mesures récentes et mise à jour des capteurs. |
| [`fonctions_motrices.cpp`](../../fonctions_motrices.cpp) | États de déplacement, évitement réactif, sentinelle et sécurités de navigation. |
| [`hardware.cpp`](../../hardware.cpp), [`turret_control.cpp`](../../turret_control.cpp) | Moteurs, interruption bumper, servos et commande de tourelle. |
| [`compass.cpp`](../../compass.cpp), [`accel_odo.cpp`](../../accel_odo.cpp) | LSM303, calibration, cap et estimation de déplacement par accéléromètre. |
| [`battery_utils.cpp`](../../battery_utils.cpp) | Tension et pourcentage de batterie. |
| [`sd_utils.cpp`](../../sd_utils.cpp) | Carte SD et lecture de `/jokes.txt`. |
| [`comms.cpp`](../../comms.cpp), [`lcd_text.cpp`](../../lcd_text.cpp) | Série, Bluepad32, télémétrie JSON et rendu LCD. |
| [`led_fx.cpp`](../../led_fx.cpp) | Effets automatiques et commandes de test NeoPixel. |

## Synchronisation et arrêts

`robotMutex` protège principalement l'état partagé; `i2cMutex` sérialise les transactions I2C. La tâche de contrôle arrête les moteurs si l'alimentation moteur est coupée ou si la batterie est critique. En conduite série, `SERIE_ARRET_MS` arrête la consigne si aucune nouvelle commande `M:` n'arrive avant le délai.

Le bumper est traité selon le contexte : en exploration cerveau, il marque un obstacle pour la navigation; dans les autres états mobiles, il déclenche une manœuvre d'évasion. En autonome, le contrôle du sol utilise la tourelle et le VL53L1X orienté vers le bas; il n'y a pas de capteur de falaise dédié dans le brochage.

Pour les interfaces utilisateur, voir la [référence série](../control/commands.md) et le [guide manette](../control/controller_guide.md). Le [pinout](hardware.md) recense les connexions configurées.
