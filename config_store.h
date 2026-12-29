#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

struct Robot;

// Lecture de /config.txt (au demarrage et via cfg:reload)
bool loadConfig(Robot& robot);

// Commandes "cfg:" du port serie. Retourne true si la ligne a ete consommee.
bool configHandleSerialLine(const char* line, bool truncated);
bool configBlockOpen();   // un bloc cfg:begin est en cours
void configSerialTick();  // annule un bloc reste ouvert trop longtemps

#endif // CONFIG_STORE_H
