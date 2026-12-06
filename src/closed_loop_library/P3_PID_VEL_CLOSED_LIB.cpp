#include <Arduino.h>
#include <numbers>
#include <PIDController.hpp>

// ---------------- Encoder ----------------
// A y B son las señales del encoder; si A adelanta a B gira en sentido horario
const int channelPinA = 26;
const int channelPinB = 27;

volatile int ISRCounter = 0;      // posición en cuentas (x4)
volatile uint8_t encoderState = 0;

static const int8_t QUAD_TABLE[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

const uint PPR_encoder = 385;
const float conv = (2 * std::numbers::pi) / (4 * PPR_encoder);   // cuentas -> rad

// ---------------- PWM ----------------
const int pwm1 = 32;
const int pwm2 = 33;
const int freq = 1000;
const uint8_t resolution = 10;
const int PWM_MAX = (1 << resolution) - 1;   // 1023

// ---------------- PID ----------------
const unsigned long t_window = 10;           // periodo de control en ms
const float Ts = t_window / 1000.0f;         // periodo en segundos

//float Kp = 0.0719f;
float Kp = 0.0719f;
float Ki = 2.36f;    // Ki = Kp / Ti
float kd = 0.0f;
int32_t referencia = 0;   // en cuentas
int32_t pos = 0;
int32_t pos_prev = 0;
float vel = 0.0f;

// ---------------- Motor ----------------
void giro_horario(int duty_cycle) {
  ledcWrite(pwm2, 0);
  ledcWrite(pwm1, duty_cycle);
}

void giro_antihorario(int duty_cycle) {
  ledcWrite(pwm1, 0);
  ledcWrite(pwm2, duty_cycle);
}

// ---------------- ISR encoder ----------------
void IRAM_ATTR handleEncoderISR() {
  uint8_t a = digitalRead(channelPinA);
  uint8_t b = digitalRead(channelPinB);

  uint8_t currentState = (a << 1) | b;
  uint8_t index = (encoderState << 2) | currentState;

  ISRCounter += QUAD_TABLE[index];
  encoderState = currentState;
}


// ---------------- PID CON LIBRERÍA ----------------
PID::PIDParameters<float> parameters(Kp, Ki, kd);
PID::PIDController<float> pidController(parameters);

int fibonacci(int n)
{
   if (n <= 1) {
        return n;
    }
    return fibonacci(n - 1) + fibonacci(n - 2);

}

//----------------PID ACTUACION-----------
void P3_actua_GARCIA( int32_t m ) {
  if (m >= 0) {
    giro_horario(m);
  } else {
    giro_antihorario(-m);                 // el duty siempre positivo
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  pinMode(channelPinA, INPUT_PULLUP);
  pinMode(channelPinB, INPUT_PULLUP);

  // PWM antes de empezar a controlar
  ledcAttach(pwm1, freq, resolution);
  ledcAttach(pwm2, freq, resolution);
  giro_horario(0);

  // Estado inicial AB antes de activar interrupciones
  encoderState = (digitalRead(channelPinA) << 1) | digitalRead(channelPinB);
  attachInterrupt(digitalPinToInterrupt(channelPinA), handleEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channelPinB), handleEncoderISR, CHANGE);

  pos_prev = ISRCounter;

  pidController.Input = vel;
  pidController.SetSampleTime(t_window);
  pidController.SetOutputLimits(-PWM_MAX, PWM_MAX);
  pidController.TurnOn();


}

void loop() {
  // Nueva referencia por serie
  if (Serial.available() > 0) {
    String dato = Serial.readStringUntil('\n');
    referencia = dato.toInt();
    pidController.Setpoint = referencia;
  }

  // Lazo de control a periodo fijo (fuera de la ISR)

  if ( pidController.Update() )
  {
    int32_t m = (int32_t)pidController.Output;

    pos = ISRCounter;
    vel = float( 1000 * ( pos - pos_prev ) )/( t_window );
    pos_prev = pos;
    pidController.Input = vel;


    Serial.print(referencia);
    Serial.print(" ");    
    Serial.print((int32_t)vel);
    Serial.print(" "); 
    Serial.println(m);
    

    P3_actua_GARCIA( m );

   
  }
}