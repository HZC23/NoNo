# Documentation du Robot NoNo

Bienvenue dans la documentation technique du firmware NoNo (ESP32-S3). Ce dossier contient toutes les informations nécessaires pour comprendre, configurer, contrôler et étendre les capacités du robot.

## 🚀 Guides de démarrage
- **[DEVELOPER_GUIDE.md](./getting_started/DEVELOPER_GUIDE.md) :** Comprendre le flux du code et la machine à états en 5 minutes.
- **[App Guide](./getting_started/app_guide.md) :** Guide de connexion série et protocole de communication (Anglais).

## 🏗️ Architecture et Technique
- **[Architecture](./technical/ARCHITECTURE.md) :** Vue d'ensemble de l'architecture logicielle, mapping composants/code et flux de données.
- **[Hardware](./technical/hardware.md) :** Liste des composants électroniques, branchements et pinout de l'ESP32-S3.
- **[Système de LEDs](./technical/leds.md) :** Détails des effets visuels NeoPixel selon l'état du robot.
- **[FreeRTOS Optimization](./technical/FREERTOS_OPTIMIZATION_GUIDE.md) :** Guide sur l'architecture multi-tâches et l'utilisation des mutex.

## 🎮 Contrôle et Communication
- **[Commandes Série](./control/commands.md) :** Référence complète des commandes `KEY:VALUE` (Français).
- **[Controller Guide](./control/controller_guide.md) :** Guide de configuration et d'utilisation d'une manette Xbox sans fil.

## 🛠️ Maintenance et Évolution
- **[Calibration](./maintenance/calibration.md) :** Procédure détaillée pour calibrer le magnétomètre (boussole).
- **[New Component Checklist](./maintenance/NEW_COMPONENT_CHECKLIST.md) :** Guide étape par étape pour ajouter un nouveau capteur ou actionneur.
- **[Changelog](./maintenance/CHANGELOG.md) :** Historique des modifications notables du firmware.

---

## Fonctionnalités Principales

- **Architecture réactive :** Machine à états exécutée dans deux tâches FreeRTOS; quelques opérations d'initialisation et impulsions capteurs sont bloquantes.
- **Modes :** Contrôle manuel, évitement autonome et sentinelle; certains états internes gèrent le suivi de cap pendant les manœuvres.
- **Capteurs :** Magnétomètre (LSM303), Ultrasons (HC-SR04), Laser ToF (VL53L1X), Batterie, Bumper.
- **Actionneurs :** Moteurs DC (propulsion différentielle), servo de direction, tourelle Pan/Tilt (2 servos), phare, buzzer et NeoPixels.
- **Interfaces :** Écran LCD I2C, Télémétrie JSON via USB, Bluetooth Bluepad32.
