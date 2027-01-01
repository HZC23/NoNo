// Liaison entre le cerveau (brain) et le robot.
#ifndef NAVIGATION_H
#define NAVIGATION_H
struct Robot;

void nav_init();                              // recharge ce que le robot a appris (NVS)
void nav_reset();                             // oublie la carte et la maison
void nav_run(Robot& robot, int& targetA, int& targetB);
void nav_odometry(Robot& robot);              // à chaque cycle de contrôle
void nav_sense_laser(const Robot& robot, int cm);
void nav_sense_sonar(int cm);
void nav_bump(Robot& robot);
void nav_hazard(int cm, int offsetDeg);       // vide : distance et cote (+ = droite)
int  nav_gaze_pan();                          // angle tourelle voulu
int  nav_gaze_tilt(int tilt);                 // petit « oui » de la tête à l'arrivée
bool nav_is_driving();
void nav_accel_sample(float ax, float ay, float az);   // a chaque cycle de 10 ms
bool nav_ground_check_due();                  // assez roule ou tourne depuis le dernier controle
void nav_ground_checked();
void nav_explore();                           // explorer sans effacer carte ni maison
void nav_return_home(Robot& robot);           // retour force (manette perdue, batterie)
void nav_command(Robot& robot, const char* name);  // explore, home, follow, here, reset
void nav_print_map(Robot& robot);             // hors mutex
void nav_debug(char* buf, unsigned size);     // etat du cerveau, pour le journal
void nav_map_lines(void (*fn)(const char* line));
void nav_save_if_changed(const Robot& robot);
#endif
