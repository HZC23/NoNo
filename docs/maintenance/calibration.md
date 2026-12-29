# Calibration du compas

La calibration collecte les valeurs min/max du magnétomètre LSM303 pendant 15 secondes. Elle doit être faite dans l'environnement où le robot sera utilisé, loin des aimants et objets métalliques mobiles. Faites tourner lentement le robot à plat pour présenter différentes directions au capteur pendant toute la collecte.

## Démarrer

En mode manette Xbox, appuyez sur **D-pad haut**. Il n'existe pas de commande série de calibration dans le parseur actuel. La calibration s'effectue dans `controlTask`; les moteurs sont arrêtés pendant cette opération.

## Résultat

Le firmware valide la collecte si l'étendue mesurée sur les axes X et Y du magnétomètre atteint au moins 500 unités. Il affiche alors `Calib. OK`; sinon il affiche `Calib. TROP COURT`. Dans les deux cas, les données min/max et le résultat sont enregistrés en NVS. Le code contient aussi une constante de timeout de 30 secondes, mais la calibration normale se termine dès l'expiration des 15 secondes.

Une calibration insuffisante est sauvegardée avec son indicateur invalide et ne sera pas utilisée pour corriger le cap au prochain démarrage. Recommencez-la en tournant davantage le robot. Les valeurs sont stockées via `Preferences` (NVS), pas dans une EEPROM ni sur la carte SD. Voir [`compass.cpp`](../../compass.cpp) et les paramètres de durée/seuil dans [`config.h`](../../config.h).
