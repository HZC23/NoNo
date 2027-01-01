#include "motor_driver.h"
#include "config.h"
#include "hardware.h"

void Tb6612Motor::begin() {
    pinMode(in1_, OUTPUT);
    pinMode(in2_, OUTPUT);
    pinMode(pwm_, OUTPUT);
    motorStop();
}

void Tb6612Motor::motorGo(int speed) {
    speed = constrain(speed, -PWM_MAX, PWM_MAX);
    if (speed == 0) {
        motorStop();
        return;
    }
    // Meme convention que le MX1508 : positif = entree 1 active
    digitalWrite(in1_, speed > 0 ? HIGH : LOW);
    digitalWrite(in2_, speed > 0 ? LOW : HIGH);
    analogWrite(pwm_, abs(speed));
}

void Tb6612Motor::motorStop() {
    // IN1 = IN2 = LOW avec PWM = HIGH : sorties ouvertes (roue libre).
    // Attention : PWM = LOW freinerait le moteur.
    digitalWrite(in1_, LOW);
    digitalWrite(in2_, LOW);
    analogWrite(pwm_, PWM_MAX);
}

void motorsInit() {
    pinMode(MOTOR_STBY, OUTPUT);
    digitalWrite(MOTOR_STBY, LOW);   // sorties coupees pendant la configuration
    motorA.begin();
    motorB.begin();
    digitalWrite(MOTOR_STBY, HIGH);
}
