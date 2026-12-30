# Série, missions et configuration

Le port USB série est configuré à **115200 bauds**. Chaque commande se termine par `\n` ou `\r`; les noms de commande ne distinguent pas majuscules et minuscules. Les commandes ordinaires ne renvoient pas d'accusé de réception, sauf les réponses explicites de `cfg:`.

## Conduite et modes

| Commande | Effet |
|---|---|
| `M:vitesse,virage` | Passe en conduite manuelle série. Exemple : `M:120,0` avance; `M:-80,0` recule; `M:0,100` pivote; `M:0,0` arrête et revient à `IDLE`. Une commande `M:` non nulle doit être renouvelée avant le délai `SERIE_ARRET_MS` (2 s par défaut), sinon le robot s'arrête. |
| `E:IDLE` | Arrête les déplacements et sélectionne le mode manuel. |
| `E:AVOID` | Lance l'exploration autonome. `CERVEAU=1` utilise la navigation cartographiée; `CERVEAU=0` utilise l'évitement réactif historique. |
| `E:SENTRY` | Démarre la sentinelle PIR; les moteurs restent arrêtés. |
| `SM:XBOX` / `SM:SERIAL` | Enregistre le mode de communication en NVS. Redémarrer pour l'appliquer. |

## Missions et carte

| Commande | Effet |
|---|---|
| `go:explore` | Démarre ou reprend l'exploration autonome. |
| `go:here` | Définit la position estimée actuelle comme point maison. Au démarrage, la maison vaut l'origine de l'odométrie. |
| `go:home` | Planifie le retour au point maison. |
| `go:follow` | Lance le mode de suivi de cible détectée par les capteurs. |
| `go:reset` | Réinitialise la carte et l'origine locale, ce qui replace aussi la maison à l'origine; les facteurs appris restent conservés. |
| `map:print` | Imprime la carte sur le port série. Le texte après `map:` est ignoré. `R` indique le robot, `M` la maison, `#` une zone occupée, `!` un danger, `o` une zone visitée et `.` une zone libre observée. |
| `brain:0` / `brain:1` | Désactive/active le cerveau de navigation. Équivalent au paramètre `CERVEAU`. |

La carte, la position estimée et le point maison ne sont pas persistés après redémarrage. Les facteurs d'apprentissage de vitesse, rotation et équilibrage moteur sont sauvegardés en NVS.

## LCD et LEDs

| Commande | Effet |
|---|---|
| `lcd_log:0` / `lcd_log:1` | Désactive/active l'écran d'information périodique du LCD. Les messages ponctuels restent possibles. |
| `led:test` | Teste les LEDs rouge, verte puis bleue, une par une. |
| `led:R,G,B` | Force une couleur RGB sur toutes les LEDs; chaque composante est bornée entre 0 et 255. |
| `led:auto` | Rend la main aux effets automatiques. |

## Édition de `/config.txt`

La configuration est lue depuis la carte SD au démarrage. `cfg:list` affiche les clés reconnues, leur valeur active, leur plage et les remarques. `cfg:KEY` lit une valeur.

Pour modifier une ou plusieurs clés :

```text
cfg:VITESSE_MOYENNE=180
cfg:VITESSE_LENTE=120;SERIE_ARRET_MS=3000
```

Pour un lot de modifications, envoyer `cfg:begin`, puis une ou plusieurs lignes `CLE=VALEUR`, puis `cfg:end`. Un seul paramètre invalide annule tout le lot. `cfg:abort` annule le lot; un lot inactif est annulé après 60 secondes. `cfg:reload` relit le fichier SD.

Les clés prises en charge comprennent `CERVEAU`, `CERVEAU_DEMI_LARGEUR`, `CERVEAU_VOIE`, `CERVEAU_BRAQUAGE`, `CERVEAU_BOUSSOLE`, `TOURELLE_INVERSEE`, `SERIE_ARRET_MS`, les vitesses, les angles de servo, les seuils et paramètres laser listés par `cfg:list`. Les valeurs sont validées selon leur plage. Certains anciens paramètres sont marqués **non utilisé** par le code; ne pas les régler pour changer le comportement.

Les écritures mettent à jour `/config.txt` sur la SD et appliquent les valeurs actives lorsque possible. Les paramètres du VL53L1X sont marqués comme nécessitant un redémarrage. En cas de coupure pendant l'écriture, le chargeur peut récupérer `/config.bak` si `/config.txt` manque.

## Télémétrie

Environ toutes les deux secondes, le firmware émet une ligne JSON avec `state`, `heading`, `distance`, `distanceLaser`, `battery` et `speedTarget`. L'émission est suspendue pendant un bloc `cfg:begin` / `cfg:end`.
