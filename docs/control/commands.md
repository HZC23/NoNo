# Référence des commandes série

Les commandes sont envoyées par USB série à **115200 bauds**. Chaque commande se termine par un retour chariot ou une nouvelle ligne. Les noms de commande et valeurs textuelles sont comparés sans tenir compte des majuscules.

## Commandes prises en charge

| Format | Effet |
|---|---|
| `M:vitesse,virage` | Active le contrôle manuel et demande une vitesse avant/arrière et une rotation. Exemple : `M:150,50`. Les valeurs sont utilisées comme consignes; les limites effectives dépendent du code de contrôle moteur. `M:0,0` arrête le robot. |
| `E:IDLE` | Arrête les actions et repasse en contrôle manuel. |
| `E:AVOID` | Active la navigation autonome et l'évitement intelligent. |
| `E:SENTRY` | Active le mode sentinelle. |
| `SM:XBOX` | Enregistre le mode de communication Xbox dans la mémoire persistante. Un redémarrage est nécessaire pour appliquer le mode. |
| `SM:SERIAL` | Enregistre le mode série. Un redémarrage est nécessaire pour appliquer le mode. |
| `lcd_log:0` / `lcd_log:1` | Désactive/active l'affichage des journaux sur l'écran LCD. |

Exemple : envoyer `E:AVOID` suivi de `\n`.

## Réponses et télémétrie

Les commandes ne renvoient pas de réponse structurée d'accusé de réception. La télémétrie périodique est une ligne JSON contenant `state`, `heading`, `distance`, `distanceLaser`, `battery` et `speedTarget`.

Les commandes `G`, `S`, `CO`, `L` et `CALIBRATE` mentionnées dans des notes antérieures ne sont pas traitées par l'analyseur série actuel. Pour les actions de la manette, voir le [guide du contrôleur](controller_guide.md).
