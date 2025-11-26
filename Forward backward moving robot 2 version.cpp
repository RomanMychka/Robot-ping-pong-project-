#include <Arduino.h>
#include <AFMotor_R4.h>

AF_DCMotor motorM1(1);  
AF_DCMotor motorM2(2);  
AF_DCMotor motorM3(3); 
AF_DCMotor motorM4(4);  

// Піни для логіки
const int directionLogicPin = A1;
const int forbiddenLogicPin = A0;

// Параметри швидкості
const int maxSpeed = 135;
const int escapeSpeed = 250; 
const int accelPeriodMS = 1; 

// Параметри механіки обходу
const unsigned long forbiddenTimeoutMS = 3000;
const unsigned long escapeDurationMS = 750; 

// Клас для керування окремо кожним мотором
class MotorController {
private:
    AF_DCMotor& motor; 
    unsigned long lastSpeedUpdateTime = 0;
    unsigned long currentSpeed = 0;

public:
    MotorController(AF_DCMotor& Motor) : motor(Motor) { }

    // Функція для плавної зміни швидкості
    void axeleratedSpeedSet(int targetSpeed, int accelPeriodMS) {
        if (millis() - lastSpeedUpdateTime >= accelPeriodMS) {
            lastSpeedUpdateTime = millis();
        
            if (currentSpeed < targetSpeed) {
                currentSpeed++;
            } else if (currentSpeed > targetSpeed) {
                currentSpeed--;
            }
            currentSpeed = constrain(currentSpeed, 0, 255);
            motor.setSpeed(currentSpeed);
        }
    }

    void setMotorDirection(uint8_t direction) {
        motor.run(direction);
    }

    int getCurrentSpeed() const {
        return currentSpeed;
    }
};

class StateMachine {
private: 
    int directionLogicPin;
    int forbiddenLogicPin;

    // Змінні для збереження поточного етапу обходу
    int directionState = 0;
    bool escapeTriggered = false;
    bool forbiddenTriggered = false;

    unsigned long escapeDelayMS = 0;
    unsigned long forbiddenStartTime = 0;
    
    bool wasForbidden = false;

public:
    StateMachine(int directionLogicPin, int forbiddenLogicPin) 
        : directionLogicPin(directionLogicPin), forbiddenLogicPin(forbiddenLogicPin) {}

    void setEscapeDelay(unsigned long escapeDelayMS) {
        this->escapeDelayMS = escapeDelayMS;
    }

    // Функція для отримання поточного напрямку
    int getDirection() {
        directionState = digitalRead(directionLogicPin);
        switch (directionState) {
            case HIGH:
                directionState = FORWARD;
                break;
            case LOW:
                directionState = BACKWARD;
                break;
        }
        return directionState;
    }

    /* 
    Функція для оновлення стану обходу 
    (виявлено заборонений стан, він утримується протягом escapeDelayMS, розпочато обхід перешкоди, обхід утримувавши протягом escapeDurationMS, вихід з обходу)
    */
    void updateForbiddenStates() {
        int isForbidden = digitalRead(forbiddenLogicPin);

        if (isForbidden == HIGH && !wasForbidden) {
            wasForbidden = true;
            forbiddenTriggered = true;
            forbiddenStartTime = millis();
            Serial.println("Forbidden detected");
        }
        else if (isForbidden == HIGH && wasForbidden && !escapeTriggered) {
            if (millis() - forbiddenStartTime >= escapeDelayMS) { 
                escapeTriggered = true;
                Serial.println("Escape triggered!");
            }
        }
        else if (isForbidden == LOW && wasForbidden) { 
            wasForbidden = false;
            forbiddenTriggered = false;
            Serial.println("Forbidden cleared"); 
        }
    }

    bool getForbidden() const {  
        return forbiddenTriggered && !escapeTriggered; 
    }
    
    bool getEscapeTriggered() const { 
        return escapeTriggered;
    }

    void resetEscape() {
        escapeTriggered = false;
        wasForbidden = false;
    }
};


// Клас для керування всіма моторами одночасно (рух робота вперед/назад, ліворуч/праворуч, плавна зміна швидкості)
class MotorsManager {
private:
    int globalSpeed = 0;
    int globalAccelPeriodMS = 0;

    MotorController& motor1;
    MotorController& motor2;
    MotorController& motor3;
    MotorController& motor4;

public:
    MotorsManager(MotorController& motor1, MotorController& motor2, 
                  MotorController& motor3, MotorController& motor4) 
        : motor1(motor1), motor2(motor2), motor3(motor3), motor4(motor4) {}

    void setTargetSpeed(int targetSpeed) {
        this->globalSpeed = targetSpeed;
    }

    void setAccelPeriod(int accelPeriodMS) {
        this->globalAccelPeriodMS = accelPeriodMS;
    }

    void moveForward() {
        motor1.setMotorDirection(FORWARD);
        motor2.setMotorDirection(BACKWARD);
        motor3.setMotorDirection(FORWARD);
        motor4.setMotorDirection(BACKWARD);
    }

    void moveBackward() {
        motor1.setMotorDirection(BACKWARD);
        motor2.setMotorDirection(FORWARD);
        motor3.setMotorDirection(BACKWARD);
        motor4.setMotorDirection(FORWARD);
    }

    void turnLeft() {
        motor1.setMotorDirection(BACKWARD);
        motor2.setMotorDirection(FORWARD);
        motor3.setMotorDirection(FORWARD);
        motor4.setMotorDirection(BACKWARD);
    }

    void turnRight() {
        motor1.setMotorDirection(FORWARD);
        motor2.setMotorDirection(BACKWARD);
        motor3.setMotorDirection(BACKWARD);
        motor4.setMotorDirection(FORWARD);
    }

    void stop() {
        motor1.setMotorDirection(RELEASE);
        motor2.setMotorDirection(RELEASE);
        motor3.setMotorDirection(RELEASE);
        motor4.setMotorDirection(RELEASE);
    }

    bool isStopped() const { 
        return motor1.getCurrentSpeed() == 0 && 
               motor2.getCurrentSpeed() == 0 && 
               motor3.getCurrentSpeed() == 0 && 
               motor4.getCurrentSpeed() == 0;
    }

    void applyCurrentAcceleratedSpeed() {
        motor1.axeleratedSpeedSet(globalSpeed, globalAccelPeriodMS);
        motor2.axeleratedSpeedSet(globalSpeed, globalAccelPeriodMS);
        motor3.axeleratedSpeedSet(globalSpeed, globalAccelPeriodMS);
        motor4.axeleratedSpeedSet(globalSpeed, globalAccelPeriodMS);
    }
};


// Управлінський клас
class RobotController {
private:
    StateMachine& stateMachine;
    MotorsManager& motorsManager;

    int escapeDirection = 0;
    unsigned long escapeStartTime = 0; 
    bool escapeInProgress = false;

    int currentDirection = -1;
    int setedDirection = -1;
    bool waitingForStop = false;

public:
    RobotController(StateMachine& stateMachine, MotorsManager& motorsManager) 
        : stateMachine(stateMachine), motorsManager(motorsManager) {}

    void update() {
        // Оновлення стану
        stateMachine.updateForbiddenStates();
        
        if (stateMachine.getEscapeTriggered()) {
            motorsManager.setAccelPeriod(accelPeriodMS); 
            handleEscape();
        }
        else if (stateMachine.getForbidden()) {
            motorsManager.setAccelPeriod(accelPeriodMS); 
            handleForbidden();
        }
        else {
            motorsManager.setAccelPeriod(accelPeriodMS);
            handleNormal();
        }

        motorsManager.applyCurrentAcceleratedSpeed();
    }

private: 
    void handleEscape() {
        // Якщо обхід не виконується - починаємо виконання
        if (!escapeInProgress) {
            escapeInProgress = true;
            escapeStartTime = millis();
            escapeDirection = random(0, 2);
            
            currentDirection = -1;
            waitingForStop = false;
            
            Serial.print("Escape: ");
            Serial.println(escapeDirection == 0 ? "RIGHT" : "LEFT");
            
            if (escapeDirection == 0) {
                motorsManager.turnRight();
            } else {
                motorsManager.turnLeft();
            }
            
            motorsManager.setTargetSpeed(escapeSpeed);
        } 

        // Якщо обхід виконується протягом escapeDurationMS - завершуємо
        else if (millis() - escapeStartTime >= escapeDurationMS) {
            Serial.println("Escape complete");
            escapeInProgress = false;
            motorsManager.setTargetSpeed(0);
            motorsManager.stop();
            stateMachine.resetEscape();
            currentDirection = -1;
        }
    }

    void handleForbidden() {
        motorsManager.setTargetSpeed(0);
        motorsManager.stop();
        waitingForStop = false;
    }

    void handleNormal() {
        int newDirection = stateMachine.getDirection();

        // Якщо робот змінює напрямок - виконуємо зупинку
        if (newDirection != currentDirection && currentDirection != -1) {
            if (!waitingForStop) {
                Serial.println("Direction changing - stopping");
                setedDirection = newDirection;
                waitingForStop = true;
                motorsManager.setTargetSpeed(0);
                return;
            }
        }
        
        // Якщо робот зупинився - встановлюємо новий напрямок
        if (waitingForStop) {
            if (motorsManager.isStopped()) {
                Serial.println("Stopped - applying new direction");
                currentDirection = setedDirection;
                waitingForStop = false;
                
                if (currentDirection == FORWARD) {
                    motorsManager.moveForward();
                } else {
                    motorsManager.moveBackward();
                }
                
                motorsManager.setTargetSpeed(maxSpeed);
            }
            return;
        }

        // Ініціалізація напрямку
        if (currentDirection == -1) {
            Serial.print("Initial direction: ");
            Serial.println(newDirection == FORWARD ? "FORWARD" : "BACKWARD");
            currentDirection = newDirection;
        }
        
        // Встановлення напрямку
        if (currentDirection == FORWARD) {
            motorsManager.moveForward();
        } else {
            motorsManager.moveBackward();
        }
        
        // Встановлення швидкості
        motorsManager.setTargetSpeed(maxSpeed);
    }
};

MotorController motor1(motorM1);
MotorController motor2(motorM2);
MotorController motor3(motorM3);
MotorController motor4(motorM4);

MotorsManager motorsManager(motor1, motor2, motor3, motor4);
StateMachine stateMachine(directionLogicPin, forbiddenLogicPin);
RobotController robotController(stateMachine, motorsManager);

void setup() {
    Serial.begin(9600);
    randomSeed(analogRead(A2));
    
    pinMode(forbiddenLogicPin, INPUT);
    pinMode(directionLogicPin, INPUT);
    
    stateMachine.setEscapeDelay(forbiddenTimeoutMS);
    
    Serial.println("=== Robot Started ===");
}

void loop() {
    robotController.update();
}