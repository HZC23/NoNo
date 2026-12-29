# Architecture du firmware NoNo

## Organisation d'exécution

[`NoNo.ino`](../../NoNo.ino) initialise les périphériques dans `setup()`, puis démarre deux tâches FreeRTOS. `controlTask` s'exécute sur le cœur 1 avec une période demandée de 10 ms; elle traite les entrées de la manette, les événements de sécurité, les capteurs, la tourelle et le dispatch des modes. `uiTelemetryTask` s'exécute sur le cœur 0 toutes les 100 ms environ; elle lit les commandes série, actualise la batterie, le LCD et les LEDs, puis envoie la télémétrie. `loop()` dort et ne contient pas la logique de contrôle.

Les périodes sont des objectifs du scheduler. Des accès aux périphériques, mutex et opérations de journalisation peuvent allonger un cycle.

## Modules principaux

| Module | Responsabilité |
|---|---|
| [`config.h`](../../config.h) | Broches, paramètres par défaut, états et affectation des boutons Xbox. |
| [`robot.h`](../../robot.h), [`robot.cpp`](../../robot.cpp) | Structure d'état partagée et valeurs initiales. |
| [`fonctions_motrices.cpp`](../../fonctions_motrices.cpp) | Dispatch entre modes manuel/autonome/sentinelle, navigation et évitement. |
| [`hardware.cpp`](../../hardware.cpp) | Moteurs MX1508, servos, interruptions bumper/ultrason et utilitaires matériels. |
| [`sensor_task.cpp`](../../sensor_task.cpp) | Déclenchement et lecture ultrasonique non bloquante à l'aide d'une interruption d'écho. |
| [`compass.cpp`](../../compass.cpp) | LSM303, cap, calibration et détection d'impact. |
| [`battery_utils.cpp`](../../battery_utils.cpp) | Lecture ADC et conversion de tension en pourcentage. |
| [`sd_utils.cpp`](../../sd_utils.cpp) | Initialisation SD, lecture de `/config.txt` et des fichiers de blagues. |
| [`comms.cpp`](../../comms.cpp) | Analyse série, Bluepad32, LCD et télémétrie JSON. |
| [`led_fx.cpp`](../../led_fx.cpp) | Effets des quatre NeoPixels. |

## Partage et sécurité

`robotMutex` protège les accès partagés à l'état du robot; `i2cMutex` sérialise les transactions I2C. La tâche de contrôle vérifie l'interrupteur moteur et la batterie critique avant de commander les moteurs. L'ISR du bumper pose un indicateur, que la tâche de contrôle traite ensuite. Les détails d'ordonnancement sont dans le [guide FreeRTOS](FREERTOS_OPTIMIZATION_GUIDE.md).

## Modes

- **Manuel** : commandes de la manette ou de la série `M:` transmises à la logique de déplacement.
- **Autonome** : orchestration d'évitement intelligent, appuyée par les mesures ultrasoniques et ToF.
- **Sentinelle** : balayage de la tourelle et détection PIR; l'activité du joystick peut ramener au manuel.
- **Calibration** : arrêt des moteurs pendant la collecte des min/max du magnétomètre.

Le [guide développeur](../getting_started/DEVELOPER_GUIDE.md), la [référence série](../control/commands.md), le [guide manette](../control/controller_guide.md) et le [tableau de brochage](hardware.md) donnent les détails pratiques.
