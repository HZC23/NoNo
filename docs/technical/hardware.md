# Matériel du robot NoNo

Cette page décrit les périphériques attendus par le firmware et les broches définies dans [`config.h`](../../config.h). L'environnement PlatformIO porte le nom `freenove_esp32_s3_lite` mais utilise l'identifiant de carte `esp32-s3-devkitc-1`; confirmer le câblage réel avant toute modification.

## Périphériques utilisés

| Périphérique | Interface | Usage firmware |
|---|---|---|
| Carte Freenove ESP32-S3 Lite / ESP32-S3 | — | Exécute le firmware PlatformIO. |
| Driver TB6612FNG (Pololu #713) et deux moteurs DC | 6 signaux + STBY | Propulsion différentielle. |
| LSM303 | I2C | Magnétomètre pour le cap et accéléromètre pour inclinaison/impacts. |
| HC-SR04 | TRIGGER/ECHO | Mesure ultrasonique; l'écho est mesuré par interruption. |
| VL53L1X | I2C | Mesure laser ToF en continu, mode de portée `Medium`. Il sert aussi au contrôle du sol en orientant la tourelle vers le bas. |
| Capteur PIR | Entrée numérique | Détection de mouvement du mode sentinelle. |
| Diviseur de tension batterie | Entrée analogique | Mesure VBAT et calcul du pourcentage. |
| Interrupteur moteur et contact bumper | Entrée numérique | Coupure des moteurs et détection de collision. |
| Servos de direction et tourelle Pan/Tilt | PWM | Direction et orientation de la tourelle. |
| Quatre NeoPixels | Signal numérique | État, activité et alertes. |
| Phare et buzzer | Sorties numériques | Éclairage et signal sonore. |
| LCD RGB 16×2 | I2C | État et informations du robot. |
| Lecteur microSD | SPI | Requis au démarrage; `/config.txt` et `/jokes.txt`. Si l'initialisation SD échoue, le firmware reste arrêté dans `setup()`. |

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
| 11 | Moteur A, vitesse | `PWMA` |
| 12 | Moteur B, vitesse | `PWMB` |
| 13 | Veille du driver moteur | `MOTOR_STBY` |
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

Câblage détaillé du driver : [`cablage_tb6612.md`](cablage_tb6612.md).

## Bus et limites documentées

- I2C utilise SDA GPIO 10 et SCL GPIO 9, configuré à 400 kHz dans `setup()`. L'adresse LCD configurée est `0x60`; le code initialise également le LSM303 et le VL53L1X sur ce bus.
- La carte SD utilise le bus SPI avec les broches ci-dessus.
- Le dépôt contient un exemple [`config.txt`](../../../config.txt); le firmware lit le fichier placé à la racine de la carte SD. La sélection de batterie compilée est NiMH (`SELECTED_BATTERY_TYPE=1`).
- Il n'y a pas de capteur de falaise distinct : le contrôle du sol dépend du VL53L1X et du mouvement de la tourelle.
- Les broches sont définies par le firmware; vérifier tension, alimentation servo/moteur, masse commune et capacités de la carte avant raccordement. Cette page ne spécifie pas les tensions nominales des modules non identifiés.
