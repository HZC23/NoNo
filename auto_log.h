// Journal du mode automatique sur la carte SD (/debug_NNN.txt).
#ifndef AUTO_LOG_H
#define AUTO_LOG_H
#include <stddef.h>

struct Robot;

void autoLogInit();                         // au debut de setup()
void autoLogTick(Robot& robot);             // tache moteurs, a chaque cycle, avec robotMutex
const char* autoLogFlush();                 // tache UI, hors robotMutex ; nom du fichier quand il est termine
void autoLogMessage(const char* level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

// La carte SD est lue par la tache moteurs (blagues) et ecrite par la tache UI
bool sdLock(int waitMs);
void sdUnlock();

#endif
