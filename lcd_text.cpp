// Accents sur le LCD : la table de caracteres du controleur ne les contient pas
// (ou pas aux memes codes). On les dessine donc dans les 8 caracteres
// personnalisables, recharges a chaque ecran selon le texte a afficher.
#include "lcd_text.h"
#include "config.h"
#include <cstring>
#include <Wire.h>

namespace {

struct Glyph { uint8_t code; uint8_t rows[8]; };   // code = Latin-1

const Glyph GLYPHS[] = {
    {0xE9, {0x02, 0x04, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00}},  // é
    {0xE8, {0x08, 0x04, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00}},  // è
    {0xEA, {0x04, 0x0A, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00}},  // ê
    {0xEB, {0x0A, 0x00, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00}},  // ë
    {0xE0, {0x08, 0x04, 0x0E, 0x01, 0x0F, 0x11, 0x0F, 0x00}},  // à
    {0xE2, {0x04, 0x0A, 0x0E, 0x01, 0x0F, 0x11, 0x0F, 0x00}},  // â
    {0xE7, {0x00, 0x0E, 0x10, 0x10, 0x11, 0x0E, 0x04, 0x0C}},  // ç
    {0xF9, {0x08, 0x04, 0x11, 0x11, 0x11, 0x13, 0x0D, 0x00}},  // ù
    {0xFB, {0x04, 0x0A, 0x00, 0x11, 0x11, 0x13, 0x0D, 0x00}},  // û
    {0xEE, {0x04, 0x0A, 0x00, 0x0C, 0x04, 0x04, 0x0E, 0x00}},  // î
    {0xEF, {0x0A, 0x00, 0x0C, 0x04, 0x04, 0x04, 0x0E, 0x00}},  // ï
    {0xF4, {0x04, 0x0A, 0x00, 0x0E, 0x11, 0x11, 0x0E, 0x00}},  // ô
    {0xC9, {0x02, 0x04, 0x1F, 0x10, 0x1E, 0x10, 0x1F, 0x00}},  // É
    {0xB0, {0x06, 0x09, 0x09, 0x06, 0x00, 0x00, 0x00, 0x00}},  // °
};

// Lettre sans accent, pour les codes 0xC0 a 0xFF
const char PLAIN[] = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTs"
                     "aaaaaaaceeeeiiiidnooooo/ouuuuyty";

const Glyph* findGlyph(uint8_t code) {
    for (const Glyph& g : GLYPHS) {
        if (g.code == code) return &g;
    }
    return nullptr;
}

// Remplace lcd.customSymbol(), qui envoie les 8 lignes d'un coup : a 400 kHz le
// controleur n'a probablement pas le temps de toutes les enregistrer.
void loadGlyph(DFRobot_RGBLCD1602& lcd, uint8_t slot, const uint8_t* rows) {
    Wire.beginTransmission((uint8_t)0x3E);   // adresse texte du LCD
    Wire.write((uint8_t)0x80);               // ce qui suit est une commande
    Wire.write((uint8_t)(0x40 | (slot << 3)));   // memoire des caracteres perso
    Wire.endTransmission();
    delayMicroseconds(50);
    for (int i = 0; i < 8; i++) {
        lcd.write(rows[i]);                  // un octet par transmission
        delayMicroseconds(50);
    }
}

bool isContinuationByte(uint8_t b) { return (b & 0xC0) == 0x80; }

// Lit un caractere et avance le pointeur
uint32_t nextCodepoint(const uint8_t*& p) {
    uint8_t b = p[0];
    if (b < 0x80) { p += 1; return b; }
    if ((b & 0xE0) == 0xC0 && isContinuationByte(p[1])) {
        uint32_t cp = ((b & 0x1F) << 6) | (p[1] & 0x3F);
        p += 2;
        return cp;
    }
    if ((b & 0xF0) == 0xE0 && isContinuationByte(p[1]) && isContinuationByte(p[2])) {
        uint32_t cp = ((uint32_t)(b & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F);
        p += 3;
        return cp;
    }
    if ((b & 0xF8) == 0xF0 && isContinuationByte(p[1]) && isContinuationByte(p[2]) && isContinuationByte(p[3])) {
        p += 4;
        return 0xFFFD;
    }
    // Pas de l'UTF-8 : fichier enregistre en ANSI (Windows-1252)
    p += 1;
    switch (b) {
        case 0x85: return 0x2026;
        case 0x8C: return 0x152;
        case 0x91: case 0x92: return '\'';
        case 0x93: case 0x94: return '"';
        case 0x96: case 0x97: return '-';
        case 0x9C: return 0x153;
        default:   return b;
    }
}

} // namespace

void lcdNormalize(const char* in, char* out, size_t outSize) {
    if (outSize == 0) return;
    const uint8_t* p = reinterpret_cast<const uint8_t*>(in);
    size_t n = 0;
    while (*p) {
        uint32_t cp = nextCodepoint(p);
        char single[2] = {0, 0};
        const char* add = single;

        if (cp == 0xFEFF || (cp >= 0x300 && cp <= 0x36F)) continue;  // BOM, accents combinants
        else if (cp < 0x80) single[0] = (char)cp;
        else if (cp == 0x2018 || cp == 0x2019) add = "'";
        else if (cp == 0x201C || cp == 0x201D || cp == 0xAB || cp == 0xBB) add = "\"";
        else if (cp == 0x2026) add = "...";
        else if (cp == 0x2013 || cp == 0x2014) add = "-";
        else if (cp == 0x152) add = "OE";
        else if (cp == 0x153) add = "oe";
        else if (cp == 0xA0 || cp == 0x202F) add = " ";
        else if (cp == 0xB0 || (cp >= 0xC0 && cp <= 0xFF)) single[0] = (char)cp;
        else add = "?";

        size_t len = strlen(add);
        if (n + len >= outSize) break;
        memcpy(out + n, add, len);
        n += len;
    }
    out[n] = '\0';
}

void lcdRender(DFRobot_RGBLCD1602& lcd, const char* line1, const char* line2) {
    const char* lines[2] = {line1, line2};
    uint8_t slots[8];
    int used = 0;

    // 1. Quels accents faut-il pour cet ecran ?
    for (int row = 0; row < 2; row++) {
        for (int col = 0; col < LCD_LINE_LENGTH && lines[row][col]; col++) {
            uint8_t c = (uint8_t)lines[row][col];
            if (used < 8 && findGlyph(c) && !memchr(slots, c, used)) slots[used++] = c;
        }
    }

    // 2. Chargement des caracteres personnalises
    lcd.clear();
    for (int s = 0; s < used; s++) {
        loadGlyph(lcd, s, findGlyph(slots[s])->rows);
    }

    // 3. Ecriture octet par octet (le code 0 est un caractere valide)
    for (int row = 0; row < 2; row++) {
        if (!lines[row][0]) continue;
        lcd.setCursor(0, row);
        for (int col = 0; col < LCD_LINE_LENGTH && lines[row][col]; col++) {
            uint8_t c = (uint8_t)lines[row][col];
            const uint8_t* slot = (const uint8_t*)memchr(slots, c, used);
            if (slot) lcd.write((uint8_t)(slot - slots));
            else if (c >= 0xC0) lcd.write((uint8_t)PLAIN[c - 0xC0]);
            else if (c >= 0x80) lcd.write((uint8_t)' ');
            else lcd.write(c);
        }
    }
}
