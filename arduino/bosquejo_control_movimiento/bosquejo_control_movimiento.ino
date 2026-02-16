/* * P A Q U I T O - VERSIÓN OPTIMIZADA (Non-Blocking)
 * ___________________________________________________________________
 *
 * Correcciones:
 * - Eliminación de delays en loop principal.
 * - Lectura de Encoders constante.
 * - Procesamiento I2C fuera de la interrupción.
 */
#include <Wire.h>
#include "Car.h"
#include "Speak.h"

const int I2C_SLAVE_ADDRESS = 0x8; 

// Voz
const int SPEAKER_PIN = 8;
const int LED_PIN = 13;

// Base Cámara
const int CAMERA_SERVO = 2;

// Llantas
const int speedPinR = 9;            
const int RightMotorDirPin1 = 26;   
const int RightMotorDirPin2 = 27;   
const int RightMotorS1PinRA = 30;   
const int RightMotorS2PinRA = 32;   

const int LeftMotorDirPin1 = 28;   
const int LeftMotorDirPin2 = 29;   
const int LeftMotorS1PinLA = 31;   
const int LeftMotorS2PinLA = 33;   

const int speedPinL = 10;           
const int RightMotorDirPin1B = 22;  
const int RightMotorDirPin2B = 23;  
const int RightMotorS1PinRB = 34;   
const int RightMotorS2PinRB = 36;   

const int LeftMotorDirPin1B = 24;   
const int LeftMotorDirPin2B = 25;   
const int LeftMotorS1PinLB = 35;   
const int LeftMotorS2PinLB = 37;   

const int speedPinLB = 11;          

Wheel w1(speedPinR, RightMotorDirPin1, RightMotorDirPin2);
Wheel w2(speedPinL, LeftMotorDirPin1, LeftMotorDirPin2);
Wheel w3(speedPinLB, LeftMotorDirPin1B, LeftMotorDirPin2B);
Wheel w4(46, RightMotorDirPin1B, RightMotorDirPin2B);

const Wheel wheels[4] = {w1, w2, w3, w4};

Encoder e1(RightMotorS1PinRA, RightMotorS2PinRA);
Encoder e2(LeftMotorS1PinLA, LeftMotorS2PinLA);
Encoder e3(LeftMotorS1PinLB, LeftMotorS2PinLB);
Encoder e4(RightMotorS1PinRB, RightMotorS2PinRB);

const Encoder encoders[4] = {e1, e2, e3, e4};

Car paquito(wheels, encoders);
Voice voz(SPEAKER_PIN, LED_PIN);

// Estructura para recibir velocidades
union RxData {
  byte bytes[8];
  int16_t speeds[4];
};
RxData rxData;

// --- VARIABLES PARA GESTIÓN DE I2C NO BLOQUEANTE ---
// Buffer temporal para guardar lo que llega de la Raspberry
volatile byte i2cBuffer[32]; 
volatile int i2cBytesReceived = 0;
volatile bool i2cNewData = false;

// Variables de control de tiempo (para no usar delay)
unsigned long lastPrintTime = 0;

void setup() {
  Wire.begin(I2C_SLAVE_ADDRESS);
  Wire.onReceive(receiveEvent);
  Serial.begin(9600); 

  paquito.begin();
  voz.begin();

  Serial.println("Paquito listo y escuchando...");
  voz.phrase(true);
}

void loop() {
  // 1. PRIORIDAD MÁXIMA: Leer Encoders
  // Esto debe ejecutarse lo más rápido posible, en cada vuelta del loop
  paquito.updateEncoders();

  // 2. Procesar comandos I2C si llegaron
  if (i2cNewData) {
    // Copiamos los datos de forma atómica para liberar la bandera rápido
    byte localBuffer[32];
    int count = 0;
    
    noInterrupts();
    count = i2cBytesReceived;
    for(int i=0; i<count; i++){
        localBuffer[i] = i2cBuffer[i];
    }
    i2cNewData = false;
    interrupts();

    // Ejecutamos la lógica con los datos copiados
    executeI2CCommand(localBuffer, count);
  }

  // 3. Imprimir estado ocasionalmente (sin delay)
  if (millis() - lastPrintTime > 500) {
      // Ejemplo: Imprimir velocidades actuales
      float currentSpeeds[4];
      paquito.getSpeeds(currentSpeeds);
      /* Serial.print("Velocidades (Rad/s): ");
      for(int i=0; i<4; i++) { Serial.print(currentSpeeds[i]); Serial.print(" "); }
      Serial.println();
      */
      lastPrintTime = millis();
  }
}

// --- INTERRUPCIÓN I2C (LO MÁS CORTA POSIBLE) ---
void receiveEvent(int howMany) {
  // Solo leemos los datos al buffer y levantamos la bandera
  // No hacemos Serial.print ni lógica compleja aquí
  if (howMany > 32) howMany = 32; // Protección de desborde
  
  for (int i = 0; i < howMany; i++) {
    if (Wire.available()) {
        i2cBuffer[i] = Wire.read();
    }
  }
  i2cBytesReceived = howMany;
  i2cNewData = true;
}

// --- LÓGICA DE COMANDOS (SE EJECUTA EN EL LOOP) ---
void executeI2CCommand(byte* data, int howMany) {
  
  // Revisamos el primer byte para ver qué comando es
  unsigned char commandByte = data[0];

  // CASO 1: Comando de Velocidad (Código 0)
  if (commandByte == 0) {
    // Esperamos 1 byte de comando + 8 bytes de datos = 9 bytes total
    // O a veces mandas solo los 8 bytes de datos?
    // Asumiendo protocolo: [0] [Vel1L] [Vel1H] ...
    
    if (howMany >= 9) {
        // Copiamos los bytes 1 al 8 en la estructura
        for(int i = 0; i < 8; i++) {
          rxData.bytes[i] = data[i+1];
        }
        // Aplicamos velocidades
        paquito.setSignedSpeeds(rxData.speeds);
        
        // Descomentar para depurar si es necesario
        // Serial.println("Velocidades actualizadas");
    }
    return;
  }

  // CASO 2: Comandos de Texto / Otros
  // Reconstruimos el string
  char commandName[15];
  // Nota: toCharArray no es estándar de C, usamos sprintf o cast simple si commandByte es char
  // Asumiré que commandByte es un código numérico que mapeas a acciones, 
  // o si envías letras ASCII:
  
  // Ejemplo simple de acciones basadas en el código recibido:
  switch (commandByte) {
      case 1: // Ejemplo: Adelante
          paquito.moveForward(150);
          break;
      case 2: // Atrás
          paquito.moveBackward(150);
          break;
      case 3: // Parar
          paquito.stop();
          break;
      case 'h': // Hola (Sonido)
          // ADVERTENCIA: Esto bloqueará los encoders momentáneamente
          voz.phrase(true); 
          break;
      default:
          // Si envías strings largos, aquí los procesarías
          /*
          Serial.print("Comando recibido: ");
          Serial.println(commandByte);
          */
          break;
  }
}