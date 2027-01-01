#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>

// Un canal du TB6612FNG (carte Pololu #713).
// Meme interface que l'ancienne bibliotheque MX1508 : motorGo() / motorStop().
class Tb6612Motor {
public:
    Tb6612Motor(uint8_t in1, uint8_t in2, uint8_t pwm) : in1_(in1), in2_(in2), pwm_(pwm) {}
    void begin();
    void motorGo(int speed);   // -255..255 ; le signe donne le sens
    void motorStop();          // roue libre, comme avant
private:
    uint8_t in1_, in2_, pwm_;
};

// Configure les deux canaux puis sort le driver de veille (STBY).
void motorsInit();

#endif // MOTOR_DRIVER_H
