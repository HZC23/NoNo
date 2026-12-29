# Guide de développement NoNo

Ce guide décrit le firmware présent dans le dépôt. Les tâches FreeRTOS ont remplacé l'ancienne boucle monolithique décrite dans certaines notes historiques.

## Démarrage et tâches

`setup()` dans [`NoNo.ino`](../../NoNo.ino) initialise les périphériques, charge la configuration de la carte SD, puis crée deux tâches :

| Tâche | Cœur | Période visée | Responsabilités principales |
|---|---:|---:|---|
| `controlTask` | 1 | 10 ms (100 Hz) | Entrées manette, bumper, sécurité, capteurs, tourelle, machine à états et commande moteurs |
| `uiTelemetryTask` | 0 | 100 ms (10 Hz) | Entrée série, état batterie, LCD, LEDs et émission de télémétrie |

La période visée n'est pas une garantie de temps réel : les appels aux périphériques, les mutex et les opérations de communication peuvent ajouter du retard. `loop()` ne pilote pas le robot; il dort avec `vTaskDelay()` pendant que les tâches tournent.

## Où modifier le comportement

| Besoin | Fichier |
|---|---|
| Broches, seuils et valeurs par défaut | [`config.h`](../../config.h) |
| États et structures du robot | [`robot.h`](../../robot.h) |
| Navigation, modes et évitement | [`fonctions_motrices.cpp`](../../fonctions_motrices.cpp) |
| Moteurs, servos, capteurs et interruption bumper | [`hardware.cpp`](../../hardware.cpp) |
| Commandes série, manette, LCD et télémétrie | [`comms.cpp`](../../comms.cpp) |
| Lecture ultrasonique | [`sensor_task.cpp`](../../sensor_task.cpp) |
| Boussole | [`compass.cpp`](../../compass.cpp) |
| Batterie | [`battery_utils.cpp`](../../battery_utils.cpp) |
| Carte SD et configuration | [`sd_utils.cpp`](../../sd_utils.cpp) |
| Animations NeoPixel | [`led_fx.cpp`](../../led_fx.cpp) |

## Synchronisation

Les deux tâches partagent l'état `robot`, protégé principalement par `robotMutex`. Les accès au bus I2C sont coordonnés par `i2cMutex`. Gardez les sections protégées courtes et respectez les conventions déjà utilisées par chaque fonction; plusieurs fonctions de communication prennent elles-mêmes `robotMutex`.

L'interruption du bumper signale l'événement au moyen de `bumperPressed`; le traitement et la manœuvre d'évitement sont effectués dans `controlTask`, pas dans l'ISR.

## Références

- [Architecture détaillée](../technical/ARCHITECTURE.md)
- [Brochage matériel](../technical/hardware.md)
- [Commandes série](../control/commands.md)
- [Guide manette](../control/controller_guide.md)
- [Compilation PlatformIO](../../../README.md#build-and-upload)
