#include "Arduino.h"
#include "Car.h"
#include <cmath>

// --- WHEEL IMPLEMENTATION ---

Wheel::Wheel(unsigned int sp, unsigned int fp, unsigned int bp) : SPEED_PIN(sp), FORWARD_PIN(fp), BACKWARD_PIN(bp) {}

void Wheel::begin()
{
    pinMode(FORWARD_PIN, OUTPUT);
    pinMode(BACKWARD_PIN, OUTPUT);
    pinMode(SPEED_PIN, OUTPUT);
    stop();
}

void Wheel::moveForward(unsigned int speed)
{
    digitalWrite(FORWARD_PIN, HIGH);
    digitalWrite(BACKWARD_PIN, LOW);
    analogWrite(SPEED_PIN, speed);
}

void Wheel::moveBackward(unsigned int speed)
{
    digitalWrite(FORWARD_PIN, LOW);
    digitalWrite(BACKWARD_PIN, HIGH);
    analogWrite(SPEED_PIN, speed);
}

void Wheel::setSignedSpeed(int16_t speed)
{
    if (speed > 0) {
        moveForward(constrain(speed, 0, 255));
    } else if (speed < 0) {
        moveBackward(constrain(-1 * speed, 0, 255));
    } else {
        stop();
    }
}

void Wheel::stop()
{
    analogWrite(SPEED_PIN, 0);
}

void Wheel::printStatus(String name)
{
    Serial.print(name);
    Serial.print(" ");
    Serial.print(FORWARD_PIN);
    Serial.print(" ");
    Serial.print(BACKWARD_PIN);
    Serial.print(" ");
    Serial.println(SPEED_PIN);
}

// --- ENCODER IMPLEMENTATION ---

Encoder::Encoder(unsigned int s1, unsigned int s2) : S1_PIN(s1), S2_PIN(s2) {}

void Encoder::begin()
{
    pinMode(S1_PIN, INPUT);
    pinMode(S2_PIN, INPUT);
    _counter = 0;
    _s1LastState = digitalRead(S1_PIN);
}

void Encoder::read(int readings[2])
{
    readings[0] = digitalRead(S1_PIN);
    readings[1] = digitalRead(S2_PIN);
}

double Encoder::getCount()
{
    return _counter;
}

void Encoder::reset_count()
{
    _counter = 0;
}

int Encoder::update()
{
    _s1State = digitalRead(S1_PIN);
    if (_s1State != _s1LastState)
    {
        if (digitalRead(S2_PIN) != _s1State)
        {
            _counter++;
        }
        else
        {
            _counter--;
        }
    }
    _s1LastState = _s1State;
    return _counter;
}

float Encoder::getVelocidad(){
    unsigned long tiempoActual = millis();

    if (tiempoActual - tiempoAnterior >= intervaloMuestreo) {
        long pulsosActuales = getCount(); // Asegúrate de obtener el long
        long deltaPulsos = pulsosActuales - pulsosAnteriores;
        
        // --- CORRECCIÓN MATEMÁTICA ---
        // Dividir entre 1000.0 para pasar de ms a segundos
        double deltaTiempoSegundos = (tiempoActual - tiempoAnterior) / 1000.0;

        // Calcular Rad/s
        double velocidadRadS = (deltaPulsos / PPR) * 2.0 * M_PI / deltaTiempoSegundos;

        pulsosAnteriores = pulsosActuales;
        tiempoAnterior = tiempoActual;
        
        // Guardar en la variable de clase para devolverla siempre
        _ultimaVelocidad = (float)velocidadRadS;
    }
    
    // --- CORRECCIÓN LÓGICA ---
    // Siempre devolver el último valor conocido, no solo cuando entra al if
    return _ultimaVelocidad;
}


// --- CAR IMPLEMENTATION ---

Car::Car(const Wheel wheels[NUM_WHEELS], const Encoder encoders[NUM_WHEELS])
  : _wheels{wheels[0], wheels[1], wheels[2], wheels[3]},
    _encoders{encoders[0], encoders[1], encoders[2], encoders[3]},
    _hasEncoders(true)
{
}

Car::Car(const Wheel wheels[NUM_WHEELS])
  : _wheels{wheels[0], wheels[1], wheels[2], wheels[3]},
    _hasEncoders(false)
{
}

void Car::begin()
{
    for(int i = 0; i < NUM_WHEELS; i++){
        _wheels[i].begin();
        if (_hasEncoders) {
            _encoders[i].begin();
        }
    }
}

// Implementación de updateEncoders que faltaba en el .h
void Car::updateEncoders()
{
    if (_hasEncoders) {
        for(int i = 0; i < NUM_WHEELS; i++){
            _encoders[i].update();
        }
    }
}

void Car::testWheels()
{
    int delayTime = 500;
    int speed = 200;
    for(int i = 0; i < NUM_WHEELS; i++)
    {
        _wheels[i].moveForward(speed);
        delay(delayTime);
        _wheels[i].stop();
        delay(delayTime);
        _wheels[i].moveBackward(speed);
        delay(delayTime);
        _wheels[i].stop();
        delay(delayTime);
    }
}

void Car::moveForward(WheelId id, int speed)
{
    _wheels[id].moveForward(speed);
}

void Car::stop()
{
    for(int i = 0; i < NUM_WHEELS; i++){
        _wheels[i].stop();
    }
}

void Car::stop(WheelId id)
{
    _wheels[id].stop();
}

void Car::moveForward(unsigned int speed)
{
    _wheels[FL].moveForward(speed);
    _wheels[FR].moveForward(speed);
    _wheels[BL].moveForward(speed);
    _wheels[BR].moveForward(speed);
}

void Car::moveBackward(unsigned int speed)
{
    _wheels[FL].moveBackward(speed);
    _wheels[FR].moveBackward(speed);
    _wheels[BL].moveBackward(speed);
    _wheels[BR].moveBackward(speed);
}

void Car::moveLeft(unsigned int speed)
{
    _wheels[FL].moveBackward(speed);
    _wheels[BL].moveForward(speed);
    _wheels[FR].moveForward(speed);
    _wheels[BR].moveBackward(speed);
}

void Car::moveRight(unsigned int speed)
{
    _wheels[FL].moveForward(speed);
    _wheels[BL].moveBackward(speed);
    _wheels[FR].moveBackward(speed);
    _wheels[BR].moveForward(speed);
}

void Car::moveNW(unsigned int speed)
{
    _wheels[FL].stop();
    _wheels[BR].stop();
    _wheels[FR].moveForward(speed);
    _wheels[BL].moveForward(speed);
}

void Car::moveNE(unsigned int speed)
{
    _wheels[FR].stop();
    _wheels[BL].stop();
    _wheels[FL].moveForward(speed);
    _wheels[BR].moveForward(speed);
}

void Car::moveSW(unsigned int speed)
{
    _wheels[FR].stop();
    _wheels[BL].stop();
    _wheels[FL].moveBackward(speed);
    _wheels[BR].moveBackward(speed);
}

void Car::moveSE(unsigned int speed)
{
    _wheels[FL].stop();
    _wheels[BR].stop();
    _wheels[FR].moveBackward(speed);
    _wheels[BL].moveBackward(speed);
}

void Car::rotateClockwise(unsigned int speed)
{
    _wheels[FL].moveForward(speed);
    _wheels[BL].moveForward(speed);
    _wheels[FR].moveBackward(speed);
    _wheels[BR].moveBackward(speed);
}

void Car::rotateCounterClockwise(unsigned int speed)
{
    _wheels[FR].moveForward(speed);
    _wheels[BR].moveForward(speed);
    _wheels[FL].moveBackward(speed);
    _wheels[BL].moveBackward(speed);
}

void Car::setSignedSpeeds(int16_t signedSpeeds[NUM_WHEELS])
{
    for(int i = 0; i < NUM_WHEELS; i++)
    {
        _wheels[i].setSignedSpeed(signedSpeeds[i]);
    }
}

void Car::getSpeeds(float speeds[NUM_WHEELS])
{
    if (_hasEncoders) {
        for(int i = 0; i < NUM_WHEELS; i++) {
            speeds[i] = _encoders[i].getVelocidad();
        }
    } else {
        for(int i = 0; i < NUM_WHEELS; i++) speeds[i] = 0;
    }
}