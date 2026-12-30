# Calibration du compas

La calibration collecte les valeurs min/max du magnétomètre LSM303 pendant 15 secondes. Faites-la à l'emplacement d'utilisation, éloigné des aimants et de sources de perturbation. Faites tourner lentement le robot à plat afin de présenter plusieurs directions au capteur.

## Démarrer

Avec une manette connectée, maintenir **View/Back** puis appuyer sur **A**. Cette combinaison n'est pas une commande série; la référence des boutons est dans le [guide manette](../control/controller_guide.md). Le robot arrête les moteurs pendant la calibration.

## Résultat et stockage

La collecte est considérée suffisante lorsque l'étendue mesurée sur les axes X et Y atteint au moins 500 unités. Le LCD affiche `Calib. OK` ou `Calib. TROP COURT`; la manette reçoit aussi un retour haptique. Les min/max et le résultat sont enregistrés en NVS via `Preferences`, et non dans la configuration SD.

Une calibration trop courte est sauvegardée avec son indicateur invalide et ne sert pas à corriger le cap. Recommencer en couvrant davantage de directions. Le cycle normal se termine après 15 secondes; un timeout de 30 secondes est également défini dans [`config.h`](../../config.h). L'implémentation est dans [`compass.cpp`](../../compass.cpp).
