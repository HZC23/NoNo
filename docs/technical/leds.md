# Effets des LEDs NeoPixel

Le firmware initialise quatre NeoPixels WS2812 sur `NEOPIXEL_PIN` (GPIO 48) et actualise l'affichage toutes les 40 ms environ. Les effets sont implémentés dans [`led_fx.cpp`](../../led_fx.cpp); le nombre et la broche sont configurés dans [`config.h`](../../config.h).

## Effets prioritaires

Ces états remplacent les effets individuels des LEDs :

| État | Effet |
|---|---|
| Évasion d'urgence ou robot confirmé bloqué | Toutes les LEDs clignotent blanc/rouge. |
| `CLIFF_DETECTED` | Toutes les LEDs clignotent orange/éteint. |
| `CALIBRATING_COMPASS` | Arc-en-ciel tournant sur les quatre LEDs. |
| `OBSTACLE_AVOIDANCE` ou `SMART_AVOIDANCE` | Scanner rouge sur les quatre LEDs. |

## Affichage standard

| LED | Indication |
|---:|---|
| 0 | Battement vert; clignotement rouge si batterie critique ou robot bloqué; orange clignotant en état `CLIFF_DETECTED`. |
| 1 | Bleu en mode manuel; violet en mode autonome; cyan en sentinelle. |
| 2 | Vert si batterie normale; orange si faible; rouge clignotant si critique. |
| 3 | Activité : vert pour mouvement avant/suivi de cap, rouge pour recul, jaune pour virage, bleu pour scan ou attente tourelle, éteint au repos. Clignote blanc si un obstacle est très proche. |

`SMART_AVOIDANCE` et `OBSTACLE_AVOIDANCE` utilisent l'effet scanner rouge prioritaire. L'ordre effectif est celui des conditions de priorité de `led_fx_update()`. Les couleurs ne signalent pas une connexion Bluetooth, un accès SD ou une erreur I2C dédiée.
