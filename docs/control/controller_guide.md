# Guide de la manette Xbox

Le firmware utilise Bluepad32 sur l'ESP32-S3. Pour activer cette interface, envoyez `SM:XBOX` sur le port série puis redémarrez le robot. `SM:SERIAL` sélectionne le mode série au prochain redémarrage. Ces commandes enregistrent le choix en NVS; voir la [référence série](commands.md).

À l'allumage, le firmware démarre Bluepad32 seulement si le mode actif est Xbox. Mettez alors la manette en mode appairage et suivez les messages de connexion dans le moniteur série. Le code ne demande pas de PIN et n'exige pas un modèle Xbox précis; la compatibilité dépend de Bluepad32.

## Commandes de la manette

| Commande | Fonction implémentée |
|---|---|
| Stick gauche vertical | Vitesse avant/arrière en mode manuel. |
| Stick gauche horizontal | Angle du servo de direction en mode manuel. |
| Gâchette LT / RT | Rotation sur place, avec une commande différentielle basée sur leur différence. |
| A | Bascule le phare. |
| B | Bascule entre contrôle manuel et autonome. |
| X | Active/désactive le mode sentinelle. |
| Y | Active le mode manuel; un nouvel appui alors que la commande manuelle est active ramène à `IDLE`. |
| RB / LB | Augmente/diminue `targetSpeed` de 10, dans la plage 0–255. |
| View / Back | Arrête les moteurs et passe à `IDLE`. Il ne s'agit pas d'un état d'arrêt d'urgence verrouillé. |
| Home | Bascule l'affichage LCD entre les vues simple et capteurs. |
| D-pad haut | Lance la calibration du compas. |
| D-pad bas | Pose `requestMscToggle`, mais le firmware actuel ne consomme pas cet indicateur : aucune bascule MSC n'est effectuée. |
| D-pad droite | Affiche une blague aléatoire depuis la carte SD. |
| D-pad gauche | Aucune action assignée. |

Les axes de manette ne sont traités qu'en état manuel. En sentinelle, un mouvement important du stick gauche fait revenir au contrôle manuel. Les constantes de boutons et la zone morte sont dans [`config.h`](../../config.h); le traitement est dans [`comms.cpp`](../../comms.cpp).
