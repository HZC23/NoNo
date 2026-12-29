# Matériel du robot NoNo

Cette page décrit les périphériques attendus par le firmware et les broches définies dans [`config.h`](../../config.h). Confirmer le câblage réel du robot avant toute modification : le fichier de configuration décrit les broches utilisées par le code, pas nécessairement les révisions matérielles présentes.

## Périphériques utilisés

| Périphérique | Interface | Usage firmware |
|---|---|---|
| Carte Freenove ESP32-S3 Lite / ESP32-S3 | — | Exécute le firmware PlatformIO. |
| Driver double MX1508 et deux moteurs DC | 4 sorties moteur | Propulsion différentielle. |
| LSM303 | I2C | Magnétomètre pour le cap et accéléromètre pour inclinaison/impacts. |
| HC-SR04 | TRIGGER/ECHO | Mesure ultrasonique; l'écho est mesuré par interruption. |
| VL53L1X | I2C | Mesure laser ToF en continu. |
| Capteur PIR | Entrée numérique | Détection de mouvement du mode sentinelle. |
| Diviseur de tension batterie | Entrée analogique | Mesure VBAT et calcul du pourcentage. |
| Interrupteur moteur et contact bumper | Entrée numérique | Coupure des moteurs et détection de collision. |
| Servos de direction et tourelle Pan/Tilt | PWM | Direction et orientation de la tourelle. |
| Quatre NeoPixels | Signal numérique | État, activité et alertes. |
| Phare et buzzer | Sorties numériques | Éclairage et signal sonore. |
| LCD RGB 16×2 | I2C | État et informations du robot. |
| Lecteur microSD | SPI | `/config.txt` et fichiers de blagues. |

## Brochage configuré

| GPIO ESP32-S3 | Signal | Constante |
|---:|---|---|
| 1 | Servo direction | `PINDIRECTION` |
| 2 | Servo tilt de tourelle | `PINTOURELLE_V` |
| 4 | Servo pan de tourelle | `PINTOURELLE_H` |
| 5 | Mesure analogique batterie | `VBAT` |
| 6 | HC-SR04 trigger | `TRIGGER` |
| 7 | HC-SR04 echo | `ECHO` |
| 8 | Moteur B, entrée 2 | `BIN2` |
| 9 | I2C SCL | `SCL_PIN` |
| 10 | I2C SDA | `SDA_PIN` |
| 14 | Signal PIR | `PIR` |
| 15 | Interrupteur d'alimentation moteur | `PIN_MOTOR_SWITCH` |
| 16 | Moteur B, entrée 1 | `BIN1` |
| 17 | Moteur A, entrée 1 | `AIN1` |
| 18 | Moteur A, entrée 2 | `AIN2` |
| 21 | Bumper (entrée avec pull-up) | `INTERUPTPIN` |
| 38 | microSD MOSI | `SD_MOSI` |
| 39 | microSD SCK | `SD_SCK` |
| 40 | microSD MISO | `SD_MISO` |
| 41 | microSD CS | `SD_CS_PIN` |
| 42 | Buzzer | `BUZZER_PIN` |
| 45 | Phare | `PIN_PHARE` |
| 48 | NeoPixels (4) | `NEOPIXEL_PIN` |

## Bus et limites documentées

- I2C utilise SDA GPIO 10 et SCL GPIO 9, configuré à 400 kHz dans `setup()`. L'adresse LCD configurée est `0x60`; le code initialise également le LSM303 et le VL53L1X sur ce bus.
- La carte SD utilise le bus SPI avec les broches ci-dessus.
- Les broches sont définies par le firmware; vérifier tension, alimentation servo/moteur, masse commune et capacités de la carte avant raccordement. Cette page ne spécifie pas les tensions nominales des modules non identifiés.
