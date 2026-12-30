# Manette Xbox / Bluepad32

Le firmware initialise Bluepad32 si son mode de communication actif est Xbox. Pour le changer depuis le moniteur série, envoyer `SM:XBOX` ou `SM:SERIAL`, puis redémarrer. Les commandes série sont détaillées dans la [référence](commands.md).

Mettez la manette en mode appairage après le démarrage du robot et observez le moniteur série. Le firmware ne demande pas de code PIN. La compatibilité dépend de Bluepad32 et du modèle de manette.

## Conduite

| Entrée | Action |
|---|---|
| RT | Avancer, proportionnellement à `targetSpeed`. |
| LT | Reculer, proportionnellement à `targetSpeed`; RT et LT se compensent. |
| Stick gauche horizontal | Diriger le servo avant en mode manuel. |
| LB | Pivoter à gauche sur place lorsqu'il est maintenu. |
| RB | Pivoter à droite sur place lorsqu'il est maintenu. |
| Stick droit | Déplacer la tourelle en mode manuel ou au repos. |
| Clic stick droit (R3) | Recentrer la tourelle. |
| Y | Entrer en conduite manuelle; un nouvel appui en conduite manuelle arrête et passe à `IDLE`. |
| A | Basculer entre le mode manuel et l'exploration autonome. |
| X | Démarrer le suivi de cible. |
| Bouton Menu (Start/Options) | Activer ou quitter le mode sentinelle. Le bouton Xbox lumineux n'est pas affecté dans le firmware. |
| Clic stick gauche (L3) | Basculer le phare. |
| D-pad haut / bas | Augmenter / diminuer `targetSpeed` de 10, borné à 0–255. |
| D-pad gauche | Lancer le retour au point maison. Au démarrage, le point maison est l'origine de l'odométrie. |
| D-pad droite | Enregistrer la position estimée comme point maison. |

En sentinelle, une entrée de conduite (gâchette ou mouvement marqué du stick gauche) revient en mode manuel. Les moteurs sont arrêtés en sentinelle.

## Raccourcis avec View maintenu

Le bouton **View/Back** est un modificateur lorsqu'il est maintenu. Le bouton **B** arrête toujours le robot, y compris si View est maintenu.

| View + | Action |
|---|---|
| D-pad haut | Basculer l'affichage LCD simple / capteurs. |
| D-pad bas | Afficher une blague si le robot est à l'arrêt. |
| A | Calibrer le compas. |
| X | Réinitialiser la carte et l'origine locale; le point maison revient à cette origine. |
| Y | Imprimer la carte sur le port série. |

## Arrêt et limites

**B** commande un arrêt immédiat des moteurs et passe à `IDLE`; ce n'est pas un arrêt verrouillé qui demande une procédure de réarmement. Le bumper déclenche la réponse de sécurité prévue par le mode actif. Les limites de vitesse, zone morte, sens de la tourelle et brochage sont configurés dans [`config.h`](../../config.h) et `/config.txt`.
