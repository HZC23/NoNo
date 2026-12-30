# NeoPixels

Le firmware contrôle quatre NeoPixels sur GPIO 48. Les effets automatiques sont rafraîchis au plus toutes les 40 ms dans [`led_fx.cpp`](../../led_fx.cpp).

## Priorités automatiques

| Condition | Effet |
|---|---|
| `EMERGENCY_EVASION` ou robot bloqué confirmé | Les quatre LEDs clignotent blanc/rouge. |
| `CLIFF_DETECTED` | Les quatre clignotent orange/éteint. |
| `CALIBRATING_COMPASS` | Arc-en-ciel tournant. |
| `OBSTACLE_AVOIDANCE` ou `SMART_AVOIDANCE` | Scanner rouge sur les quatre LEDs. |

## Affichage standard

| LED | Indication |
|---:|---|
| 0 | Battement vert; rouge clignotant si batterie critique ou blocage; orange clignotant à l'état falaise. |
| 1 | Bleu en contrôle manuel, violet en contrôle autonome. Le mode sentinelle sélectionne le contrôle manuel, donc cette LED reste bleue. |
| 2 | Vert batterie normale, orange batterie faible, rouge clignotant batterie critique. |
| 3 | Vert déplacement avant/suivi de cap; rouge recul; jaune virage; bleu scan/attente tourelle; éteint au repos ou pour les autres états. Blanc clignotant si obstacle très proche. |

## Test et commande manuelle

Depuis le port série : `led:test` affiche successivement rouge, vert et bleu, LED par LED; `led:255,0,0` force une couleur sur toute la bande; `led:auto` revient aux effets du robot. Une commande manuelle reste prioritaire jusqu'à `led:auto`.
