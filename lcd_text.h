#ifndef LCD_TEXT_H
#define LCD_TEXT_H

#include <Arduino.h>
#include <DFRobot_RGBLCD1602.h>

// Convertit de l'UTF-8 (ou de l'ANSI Windows) en 1 octet par colonne LCD
void lcdNormalize(const char* in, char* out, size_t outSize);

// Affiche deux lignes normalisees. L'appelant doit deja detenir i2cMutex.
void lcdRender(DFRobot_RGBLCD1602& lcd, const char* line1, const char* line2);

#endif // LCD_TEXT_H
