// Liaison entre le cerveau (brain) et le robot.
#ifndef NAVIGATION_H
#define NAVIGATION_H
struct Robot;

void nav_init();                              // recharge la vitesse apprise (NVS)
void nav_reset();                             // oublie la carte
void nav_run(Robot& robot, int& targetA, int& targetB);
void nav_odometry(Robot& robot);              // à chaque cycle de contrôle
void nav_sense_laser(const Robot& robot, int cm);
void nav_sense_sonar(int cm);
void nav_bump(Robot& robot);
void nav_hazard(int cm);                      // vide détecté devant
int  nav_gaze_pan();                          // angle tourelle voulu
bool nav_is_driving();
void nav_print_map(Robot& robot);             // hors mutex
void nav_save_if_changed(const Robot& robot);
#endif
