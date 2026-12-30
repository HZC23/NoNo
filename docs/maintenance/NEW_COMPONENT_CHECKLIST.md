# Ajouter un composant

Checklist courte pour intégrer un capteur ou un actionneur au firmware actuel.

## Avant le code

- [ ] Relever le modèle exact, l'interface, la tension d'alimentation et les limites électriques depuis sa fiche technique.
- [ ] Confirmer que la carte ESP32-S3 peut utiliser les broches retenues et vérifier les conflits avec le [pinout actuel](../technical/hardware.md).
- [ ] Définir les états d'erreur, les délais de lecture et le comportement de repli si le périphérique est absent.

## Intégration

- [ ] Ajouter les broches/constantes à [`config.h`](../../config.h).
- [ ] Si le réglage doit être configurable par `cfg:`, ajouter son stockage au modèle [`Robot`](../../robot.h) et sa validation/plage dans la table `PARAMS` de [`config_store.cpp`](../../config_store.cpp).
- [ ] Déclarer l'interface partagée dans [`hardware.h`](../../hardware.h), puis l'initialiser dans `setup()` de [`NoNo.ino`](../../NoNo.ino).
- [ ] Placer le code pilote dans un module adapté; faire les lectures périodiques depuis `controlTask` ou la tâche concernée sans bloquer inutilement.
- [ ] Protéger les transactions I2C avec `i2cMutex`; garder les ISR courtes et reporter le traitement aux tâches.
- [ ] Si le composant nourrit la navigation, ajouter sa donnée à [`perception.cpp`](../../perception.cpp) / [`navigation.cpp`](../../navigation.cpp) avec une durée de validité explicite.
- [ ] Ajouter les nouvelles commandes au guide série et mettre à jour le tableau matériel.

## Vérification

- [ ] Compiler avec PlatformIO pour `freenove_esp32_s3_lite`.
- [ ] Tester le composant seul, absent, en erreur et en fonctionnement avec moteurs/capteurs actifs.
- [ ] Vérifier qu'une panne du composant ne bloque pas la tâche de contrôle et ne contourne pas les arrêts moteur.
- [ ] Mettre à jour [`tests_checklist.md`](../../../tests_checklist.md) avec un essai reproductible et consigner le résultat matériel réel.
