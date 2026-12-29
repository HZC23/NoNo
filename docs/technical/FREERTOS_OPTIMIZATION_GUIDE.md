# Architecture FreeRTOS actuelle

Le firmware utilise déjà deux tâches FreeRTOS créées dans [`NoNo.ino`](../../NoNo.ino). Ce document décrit l'implémentation présente; l'ancien exemple de migration depuis une boucle unique n'est plus applicable.

## Tâches

| Tâche | Cœur | Priorité | Période visée | Travail |
|---|---:|---:|---:|---|
| `controlTask` | 1 | 5 | 10 ms | Commande manette, traitement bumper, arrêt de sécurité, capteurs, tourelle, dispatch des modes et moteurs |
| `uiTelemetryTask` | 0 | 1 | 100 ms | Lecture série, mise à jour batterie et interface LCD/LED, préparation et émission de télémétrie |

`loop()` attend une seconde entre ses réveils et n'exécute pas la logique du robot. Les fréquences ci-dessus sont des périodes demandées par FreeRTOS, pas des mesures garanties.

## Synchronisation et sécurité

- `robotMutex` protège les données partagées de `robot`; `uiTelemetryTask` utilise un délai maximal de 20 ms pour le prendre.
- `i2cMutex` sérialise les accès au bus I2C lors des lectures laser et de l'interface.
- Le bumper est signalé par l'ISR puis traité dans `controlTask`.
- La tâche de contrôle arrête les moteurs lorsque la batterie est critique ou que l'interrupteur moteur est désactivé.

Avant de modifier une tâche, vérifier les fonctions appelées et leurs propres prises de mutex pour éviter les blocages. Ne pas ajouter d'accès aux moteurs dans la tâche d'interface.

## Mesures et changements

Les valeurs de période et priorités sont définies dans [`NoNo.ino`](../../NoNo.ino). La configuration de taille de pile et des paramètres Bluetooth se trouve dans [`config.h`](../../config.h). Mesurer les temps de cycle et les marges de pile sur la carte cible avant d'augmenter la fréquence ou de déplacer des opérations entre les tâches. Éviter les estimations de mémoire et de latence non mesurées comme spécifications.
