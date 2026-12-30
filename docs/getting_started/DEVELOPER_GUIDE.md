# Guide de développement

## Où intervenir

| Objectif | Fichiers principaux |
|---|---|
| Ajouter une valeur compilée ou une affectation manette | [`config.h`](../../config.h), puis les consommateurs concernés. |
| Ajouter un paramètre éditable par `cfg:` | [`robot.h`](../../robot.h) pour le champ, [`robot.cpp`](../../robot.cpp) pour sa valeur initiale, puis la table `PARAMS` dans [`config_store.cpp`](../../config_store.cpp) avec type, plage et éventuelle note de redémarrage. |
| Modifier les commandes série ou contrôleur | [`comms.cpp`](../../comms.cpp); l'édition de `/config.txt` est dans `config_store.cpp`. |
| Modifier perception ou capteurs | [`sensor_task.cpp`](../../sensor_task.cpp), [`perception.cpp`](../../perception.cpp), [`hardware.cpp`](../../hardware.cpp). |
| Modifier missions, carte ou odométrie estimée | [`navigation.cpp`](../../navigation.cpp), [`brain.cpp`](../../brain.cpp), [`brain.h`](../../brain.h), [`accel_odo.cpp`](../../accel_odo.cpp). |
| Modifier les mouvements de l'ancienne logique réactive / sentinelle | [`fonctions_motrices.cpp`](../../fonctions_motrices.cpp). |
| Modifier LCD ou LEDs | [`lcd_text.cpp`](../../lcd_text.cpp), [`comms.cpp`](../../comms.cpp), [`led_fx.cpp`](../../led_fx.cpp). |

Le [document d'architecture](../technical/ARCHITECTURE.md) décrit les flux entre ces modules; le [pinout](../technical/hardware.md) est la référence pour les broches.

## Ordre d'exécution et synchronisation

`controlTask` s'exécute sur le cœur 1 toutes les 10 ms en période demandée; `uiTelemetryTask` tourne sur le cœur 0 avec une période de 100 ms. L'état global `robot` est partagé. Respecter les mutex existants : `robotMutex` pour l'état, `i2cMutex` pour le bus I2C. `processCommand()` prend déjà `robotMutex`; ne pas l'appeler depuis un contexte qui le détient déjà.

Les gestionnaires d'interruption doivent rester courts. L'ISR du bumper pose un indicateur; la logique de navigation et de moteurs est exécutée par `controlTask`. Le sonar déclenche son écho par ISR et consomme la mesure dans la tâche de contrôle.

## Navigation et capteurs

`perception.cpp` expose des distances récentes par secteur; `navigation.cpp` envoie au cerveau les mesures et les états de mission. `brain.cpp` est du C++ sans dépendance Arduino, ce qui facilite des tests unitaires hors carte si un environnement de test est ajouté. La position reste estimée à partir des PWM et de la boussole/accéléromètre : il n'y a pas d'encodeur de roue dans le brochage.

Le mode avancé est activé par `CERVEAU=1`. Garder `CERVEAU=0` permet de sélectionner le chemin réactif historique. Après un changement de navigation, valider au minimum l'arrêt, l'évitement, le retour maison et les cas de perte de capteur sur robot immobilisé.

## Configuration et vérification

Le paramètre doit figurer dans `PARAMS` pour que `cfg:list`, `cfg:KEY` et les écritures série le reconnaissent. Cette table applique les bornes, les champs concernés et les paramètres nécessitant un redémarrage. Une entrée présente uniquement dans `config.txt` sera signalée inconnue et ignorée.

Compiler avec `pio run -e freenove_esp32_s3_lite`. Pour les vérifications fonctionnelles, suivre la [checklist matérielle](../../../tests_checklist.md) et noter les résultats réels; ne pas présenter une compilation comme une validation sur le robot.
