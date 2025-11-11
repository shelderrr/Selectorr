#include <Wire.h>
#include "Adafruit_TCS34725.h"
#include <Servo.h>
#include <ArduinoJson.h>


#define CLK 2
#define DT 3
#define SW 4


const int pinIN1 = 11;
const int pinIN2 = 12;
const int pinENA = 10;


#define TRIG_OBJ 7
#define ECHO_OBJ 6


#define SERVO_PIN 5


Adafruit_TCS34725 tcs = Adafruit_TCS34725(
    TCS34725_INTEGRATIONTIME_154MS,
    TCS34725_GAIN_16X
);


Servo empujador;


int motorSpeed = 0;
int lastStateCLK;
bool encoderButtonPressed = false;
bool motorDirection = true;


float tamanoMedido = 0.0;
String tamanoClasificado = "NINGUNO";
bool frutoDesviado = false;


uint16_t sensorR = 0, sensorG = 0, sensorB = 0, sensorC = 0;
String colorReportado = "NO_CLASIFICADO";


const float UMBRAL_TAMANO_CM = 5.0;


#define STOP      90
#define EMPUJA    0
#define VUELVE    180
#define GIRO      1500
#define PAUSA     500
bool servoCasa = true;


unsigned long lastSendTime = 0;
const long sendInterval = 500;


bool objetoDetectado = false;


float leerDistancia(int trigPin, int echoPin) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    long duracion = pulseIn(echoPin, HIGH, 30000);
    if (duracion == 0) return 0.0;
    return duracion * 0.034 / 2.0;
}


void setMotorDirection() {
    if (motorDirection == true) {
        digitalWrite(pinIN1, HIGH);
        digitalWrite(pinIN2, LOW);
    }
    else {
        digitalWrite(pinIN1, LOW);
        digitalWrite(pinIN2, HIGH);
    }
}


void leerColorYReportar() {
    uint32_t totalR = 0, totalG = 0, totalB = 0, totalC = 0;
    for (int i = 0; i < 3; i++) {
        uint16_t r, g, b, c;
        tcs.getRawData(&r, &g, &b, &c);
        totalR += r;
        totalG += g;
        totalB += b;
        totalC += c;
    }
    sensorR = (uint16_t)(totalR / 3.0);
    sensorG = (uint16_t)(totalG / 3.0);
    sensorB = (uint16_t)(totalB / 3.0);
    sensorC = (uint16_t)(totalC / 3.0);

    if (sensorC > 150) {
        if ((sensorR > sensorG * 1.10) && (sensorR > sensorB * 1.10)) {
            colorReportado = "ROJO";
        }
        else {
            colorReportado = "OTRO_COLOR";
        }
    }
    else {
        colorReportado = "OSCURO";
    }
}


String clasificarPorTamano(float tamano) {
    if (tamano < 1.0) {
        return "NO_APLICA";
    }
    if (tamano < UMBRAL_TAMANO_CM) {
        return "PEQUENO";
    }
    else {
        return "GRANDE";
    }
}


void desviar() {
    if (!servoCasa) return;
    servoCasa = false;


    empujador.write(EMPUJA); delay(GIRO);
    empujador.write(STOP);   delay(PAUSA);
    empujador.write(VUELVE); delay(GIRO);
    empujador.write(STOP);   delay(PAUSA);


    servoCasa = true;
    frutoDesviado = true;
}


void enviarEstadoSistema() {
    StaticJsonDocument<512> doc;
    doc["motor"]["speed"] = motorSpeed;
    doc["motor"]["direction"] = (motorDirection ? "FORWARD" : "REVERSE");
    doc["encoder"]["button_pressed"] = (digitalRead(SW) == LOW);
    doc["servo"]["position"] = empujador.read();
    doc["colorSensor"]["red"] = sensorR;
    doc["colorSensor"]["green"] = sensorG;
    doc["colorSensor"]["blue"] = sensorB;
    doc["colorSensor"]["clear"] = sensorC;
    doc["colorSensor"]["classified_report"] = colorReportado;
    doc["ultrasonic"]["measured_size_cm"] = tamanoMedido;
    doc["classification"]["size_threshold_cm"] = UMBRAL_TAMANO_CM;
    doc["classification"]["result"] = tamanoClasificado;
    doc["classification"]["diversion_status"] = (frutoDesviado ? "DIVERTED" : "PASSED");
    serializeJson(doc, Serial);
    Serial.println();
}


void handleMotorCommand() {
    if (Serial.available() > 0) {
        String command = Serial.readStringUntil('\n');
        command.trim();
        if (command.startsWith("M,")) {
            int firstComma = command.indexOf(',');
            int secondComma = command.indexOf(',', firstComma + 1);
            String speedStr = command.substring(firstComma + 1, secondComma);
            motorSpeed = speedStr.toInt();
            motorSpeed = constrain(motorSpeed, 0, 255);
            char directionChar = command.charAt(secondComma + 1);
            if (directionChar == 'F') {
                motorDirection = true;
            }
            else if (directionChar == 'R') {
                motorDirection = false;
            }
            setMotorDirection();
            analogWrite(pinENA, motorSpeed);
        }
    }
}


void setup() {
    Serial.begin(9600);
    pinMode(CLK, INPUT);
    pinMode(DT, INPUT);
    pinMode(SW, INPUT_PULLUP);
    lastStateCLK = digitalRead(CLK);
    pinMode(pinIN1, OUTPUT);
    pinMode(pinIN2, OUTPUT);
    pinMode(pinENA, OUTPUT);
    setMotorDirection();
    analogWrite(pinENA, motorSpeed);
    pinMode(TRIG_OBJ, OUTPUT);
    pinMode(ECHO_OBJ, INPUT);


    if (!tcs.begin()) {
        Serial.println("Error al iniciar TCS34725. Verifique cableado.");
    }
    else {
        Serial.println("Sensor TCS34725 detectado correctamente.");
    }


    empujador.attach(SERVO_PIN);
    empujador.write(STOP);
    delay(1000);
    servoCasa = true;


    Serial.println("=== SISTEMA DE CLASIFICACION POR TAMANO (SERVO 360° INTEGRADO) ===");
}


void loop() {
    handleMotorCommand();


    int currentStateCLK = digitalRead(CLK);
    if (currentStateCLK != lastStateCLK && currentStateCLK == HIGH) {
        if (digitalRead(DT) != currentStateCLK) {
            motorSpeed -= 5;
        }
        else {
            motorSpeed += 5;
        }
        motorSpeed = constrain(motorSpeed, 0, 255);
        analogWrite(pinENA, motorSpeed);
    }
    lastStateCLK = currentStateCLK;


    if (digitalRead(SW) == LOW && !encoderButtonPressed) {
        encoderButtonPressed = true;
        motorDirection = !motorDirection;
        setMotorDirection();
    }
    if (digitalRead(SW) == HIGH) {
        encoderButtonPressed = false;
    }


    tamanoMedido = leerDistancia(TRIG_OBJ, ECHO_OBJ);
    frutoDesviado = false;
    tamanoClasificado = "NINGUNO";

    if (tamanoMedido > 2.0 && tamanoMedido < 15.0) {
        if (!objetoDetectado) {
            objetoDetectado = true;
            leerColorYReportar();
            tamanoClasificado = clasificarPorTamano(tamanoMedido);

            if (tamanoClasificado == "PEQUENO") {
                desviar();
                Serial.println("PEQUEÑO DETECTADO → DESVIADO");
            }
            else {
                empujador.write(STOP);
                frutoDesviado = false;
                Serial.println("GRANDE DETECTADO → PASA");
            }


            while (leerDistancia(TRIG_OBJ, ECHO_OBJ) < 15.0 && leerDistancia(TRIG_OBJ, ECHO_OBJ) > 2.0) {
                delay(100);
            }
        }
    }
    else {
        objetoDetectado = false;
        tamanoMedido = 0.0;
        tamanoClasificado = "NINGUNO";
        colorReportado = "NO_CLASIFICADO";
        sensorR = sensorG = sensorB = sensorC = 0;


        if (empujador.read() != STOP) {
            empujador.write(STOP);
        }
    }


    unsigned long currentTime = millis();
    if (currentTime - lastSendTime >= sendInterval) {
        enviarEstadoSistema();
        lastSendTime = currentTime;
    }


    delay(10);
}
