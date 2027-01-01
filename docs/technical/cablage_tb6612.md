# Migration MX1508 -> TB6612FNG (Pololu #713)

Couper la batterie et débrancher l'USB avant de toucher aux fils.

## Branchements

| TB6612FNG | Vers | Ancien MX1508 |
|---|---|---|
| VMOT | + alimentation moteurs (après l'interrupteur, comme avant) | + / VCC |
| VCC | 3V3 de l'ESP32 | (n'existait pas) |
| GND | masse batterie ET masse ESP32 | - / GND |
| AIN1 | GPIO 17 | IN1 |
| AIN2 | GPIO 18 | IN2 |
| PWMA | GPIO 11 | nouveau fil |
| BIN1 | GPIO 16 | IN3 |
| BIN2 | GPIO 8 | IN4 |
| PWMB | GPIO 12 | nouveau fil |
| STBY | GPIO 13 | nouveau fil |
| AO1 / AO2 | moteur A | sorties du canal A, même ordre |
| BO1 / BO2 | moteur B | sorties du canal B, même ordre |

La colonne « Ancien MX1508 » suppose la sérigraphie IN1 à IN4 : se fier aux GPIO.
L'interrupteur moteurs sur GPIO 15 ne change pas.

Ne pas mettre la tension moteur sur VCC.

## Vérifier avant de brancher

- Alimentation moteurs entre 4,5 et 13,5 V (6 éléments NiMH : convient).
- Courant par canal : 1 A en continu, 3 A en pointe. Si un canal alimente deux moteurs,
  additionner leurs courants. Courant de blocage approximatif = tension / résistance du moteur.

## Essais, roues en l'air

1. Flasher avant de poser les roues. L'autotest donne une brève impulsion avant puis arrière.
2. En mode manuel, les deux côtés doivent avancer en avant et reculer en arrière.
3. Un côté inversé : permuter ses deux fils moteur. Les deux inversés : permuter les fils des deux.
4. Un côté immobile : mesurer STBY (3,3 V), puis PWMx et xIN1/xIN2 pendant la commande.

## Réglages à reprendre

Entre les impulsions PWM, le moteur est maintenant freiné (avant : roue libre). La vitesse
à PWM égal et le seuil de démarrage changent. Revoir `MIN_SPEED_TO_MOVE`, `VITESSE_MOYENNE`,
`VITESSE_LENTE`, `VITESSE_ROTATION` et `CALIBRATION_MOTEUR_B` dans `config.txt` (carte SD).
