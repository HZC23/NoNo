# Les 4 LED du robot

Rafraîchies 50 fois par seconde par une tâche dédiée (`led_fx.cpp`, couleurs calculées dans `led_logic.cpp`).

## Alertes (les 4 LED), par priorité

| Signal | Sens |
|---|---|
| Rouge clignotant lent | Batterie vide |
| Blanc / rouge rapide | Choc ou robot bloqué |
| Orange clignotant | Vide devant |
| Rouge / bleu alternés | Alarme de sentinelle |
| Arc-en-ciel | Calibration de la boussole |
| Jauge cyan (1,5 s) | Vitesse réglée à la croix |
| Point rouge qui balaie | Évitement d'obstacle |
| Point cyan lent / orange rapide | Sentinelle en veille / en suivi |

## En temps normal

| LED | Rôle | Couleurs |
|---|---|---|
| 1 | Système | vert qui respire : tout va bien ; bleu qui respire : manette absente ; jaune clignotant : moteurs coupés ; magenta clignotant : laser en panne |
| 2 | Mode | bleu : manuel ; violet : autonome |
| 3 | Batterie | vert → jaune → orange ; orange clignotant : faible |
| 4 | Activité | vert : avance ; rouge : recule ; jaune : pivote ; blanc clignotant : obstacle ; cyan : regarde le sol ; blanc faible : phare allumé |

Commandes série : `led:test`, `led:R,G,B`, `led:auto`.
