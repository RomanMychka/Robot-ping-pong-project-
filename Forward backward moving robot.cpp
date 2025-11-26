#include <Arduino.h>


// --- Піни керування регістром ---
const int MOTORLATCH = 12;
const int MOTORDATA = 8;
const int MOTORCLK = 4;
const int MOTORENABLE = 7;

// --- Піни ШІМ (Швидкість) ---
const int M1_PWM = 11;
const int M2_PWM = 3;
const int M3_PWM = 6;
const int M4_PWM = 5;

// --- Піни для зчитування виходу датчиків перешкод та забороненого стану ---
const int directionLogicPin = A1;
const int forbiddenLogicPin = A0;

// --- Байти станів для задання напрямку обертання моторів M1, M2, M3, M4 ---
enum MotorDirectionState {
    M1_FORWARD  = B00001000, 
    M1_BACKWARD = B00000100,
    M2_FORWARD  = B00000010,  
    M2_BACKWARD = B00000001, 
    M3_FORWARD  = B10000000, 
    M3_BACKWARD = B00100000,  
    M4_FORWARD  = B01000000,  
    M4_BACKWARD = B00010000, 
    RELEASE  = B00000000   
};

// Глобальна змінна для стану ВСІХ моторів
byte motorsDirectionMask = B00000000;
byte lastDirectionMask   = B00000000;

MotorDirectionState M1motorState = RELEASE;
MotorDirectionState M2motorState = RELEASE;
MotorDirectionState M3motorState = RELEASE;
MotorDirectionState M4motorState = RELEASE;

// змінна для зчитування необхідного напрямку обертання моторів

int forbiddenStartTime = 0;
const int forbiddenDelayMS = 3000;



void setup() {
    Serial.begin(9600);

    pinMode(forbiddenLogicPin, INPUT);
    pinMode(directionLogicPin, INPUT);

    // Встановлюємо всі піни керування як виходи
    pinMode(MOTORLATCH, OUTPUT);
    pinMode(MOTORDATA, OUTPUT);
    pinMode(MOTORCLK, OUTPUT);
    pinMode(MOTORENABLE, OUTPUT);
    
    // Встановлюємо піни ШІМ як виходи
    pinMode(M1_PWM, OUTPUT);
    pinMode(M2_PWM, OUTPUT);
    pinMode(M3_PWM, OUTPUT);
    pinMode(M4_PWM, OUTPUT);

    // Вмикаємо зсувний регістр (завжди LOW)
    digitalWrite(MOTORENABLE, LOW);
    
    // Оновлюємо стан (початково всі вимкнені)
    //updateMotorState(motorState);
}


void loop() {

    int direction = digitalRead(directionLogicPin);
    int isForbidden = digitalRead(forbiddenLogicPin);

    if (isForbidden == HIGH ) {

        int avoidDirection = random(0, 2);

        if (avoidDirection == 0) {
            Serial.println("Avoiding right");
            motorsDirectionMask = M1_FORWARD | M2_BACKWARD | M3_FORWARD | M4_BACKWARD;
        } else if (avoidDirection == 1) {
            Serial.println("Avoiding left");
            motorsDirectionMask = M1_BACKWARD | M2_FORWARD| M3_BACKWARD | M4_FORWARD;
        }
    }


    if (direction == LOW && isForbidden == LOW) {
        Serial.println("Mowing forward");
        motorsDirectionMask = M1_FORWARD | M2_FORWARD | M3_FORWARD | M4_FORWARD;
    } else if (direction == HIGH && isForbidden == LOW) {
        Serial.println("Mowing backward");
        motorsDirectionMask = M1_BACKWARD | M2_BACKWARD | M3_BACKWARD | M4_BACKWARD;
    }

    
    setMotorDirections(motorsDirectionMask, MOTORLATCH, MOTORDATA, MOTORCLK);


    if (motorsDirectionMask != lastDirectionMask) {
        lastDirectionMask = motorsDirectionMask;
        analogWrite(M1_PWM, 0);
        analogWrite(M2_PWM, 0);
        analogWrite(M3_PWM, 0);
        analogWrite(M4_PWM, 0);
    }

    analogWrite(M1_PWM, 100);
    analogWrite(M2_PWM, 100);
    analogWrite(M3_PWM, 100);
    analogWrite(M4_PWM, 100);
    
}


// --- Функція для встановлення напрямку руху моторів ---

void setMotorDirections(byte directionStateMask, int motorLatch, int motorData, int motorClk) {
    //  Відправляємо байт на регістр
    digitalWrite(motorLatch, LOW);         // 1. Відкрити "засувку"
    shiftOut(motorData, motorClk, MSBFIRST, directionStateMask); // 2. Відправити 8 біт
    digitalWrite(motorLatch, HIGH);        // 3. Закрити "засувку"
}


