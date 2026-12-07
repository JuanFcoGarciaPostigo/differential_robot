#include <Arduino.h>
#include <numbers>
#include <PIDController.hpp>

// ---------------- Constructive parameters of the Robot ----------------
const float L = 0.0;
const float R = 0.0;

// ---------------- PWM ----------------
const int freq = 1000;
const uint8_t resolution = 10;
const int PWM_MAX = (1 << resolution) - 1;   // 1023

// ---------------- Encoder and sample time ----------------
const uint PPR_encoder = 385;
const unsigned long t_window = 10;           // periodo de control en ms
static const DRAM_ATTR int8_t QUAD_TABLE[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

// ---------------- PID CON LIBRERÍA ----------------
float Kp = 0.0719f;
float Ki = 2.36f;    // Ki = Kp / Ti
float Kd = 0.0f;

PID::PIDParameters<float> parameters(Kp, Ki, Kd);
PID::PIDController<float> pidControllerM1(parameters); //Two templates are required for setting different inputs
PID::PIDController<float> pidControllerM2(parameters);
// ---------------- Clase motor ( con todas las funciones para actualizar pid y demás) ----------------
class motor
{
public:
    motor(uint channelPinA, uint channelPinB, uint PPR, uint pwm1, uint pwm2) :
    m_channelPinA(channelPinA), m_channelPinB(channelPinB), m_pwm1(pwm1), m_pwm2(pwm2), m_PPR_encoder(PPR)
    {}

    //Encoder variables
    volatile int ISRCounter = 0;      // position in counts (x4)
    volatile uint8_t encoderState = 0;

    //Motor state variables
    int pos_prev = 0;
    int pos = 0;
    int odom_prev = 0; //Odometry previous counter
    float vel = 0.0f;
    int32_t referencia = 0; //in ticks/s (x4)
    int32_t m = 0; //control action
    //Encoder pins
    const uint m_channelPinA;
    const uint m_channelPinB;
    // Configura todo el hardware de este motor
    void begin()
    {
        //Setup of the motor pins as inputs with pull-up resist
        pinMode(m_channelPinA, INPUT_PULLUP);
        pinMode(m_channelPinB, INPUT_PULLUP);

        //Setup of the PWM pins
        ledcAttach(m_pwm1, freq, resolution);
        ledcAttach(m_pwm2, freq, resolution);
        
        encoderState = (digitalRead(m_channelPinA) << 1) | digitalRead(m_channelPinB);
       
    }

    //Actualizar valor PID
    bool updatePID(PID::PIDController<float>* pid)
    {
        if (!pid->Update()) return false;

        // Acción de control
        m = static_cast<int32_t>(pid->Output);
        // Cálculo de la velocidad (counts/s)
        computeGetVelocity(false);
        // Realimentación para el siguiente ciclo
        pid->Input = vel;
        // Mover el motor
        turn(m);

        return true;
    }
    float getDeltaRad()
    {
        int odom = ISRCounter;
        int delta = odom - odom_prev;
        odom_prev = odom;

        return delta*conv;
    }
    // Debe llamarse una vez cada t_window ms
    float computeGetVelocity(bool Rads)
    {
        pos = ISRCounter;
        vel = 1000.0f * (pos - pos_prev) / t_window;   // ticks/s
        pos_prev = pos;

        if(Rads)  return vel*conv;
        else return vel;
    }

    // duty_cycle > 0: un sentido; duty_cycle < 0: el contrario
    void turn( int duty_cycle) { //We need to ensure that m_pwm1 and m_pwm2 are properly chosen in order to get forward por positive duty_cycle and backwards for negative
        uint pwm1, pwm2;

        if ( duty_cycle >= 0 ){pwm1 = m_pwm1; pwm2 = m_pwm2;} 
        else { pwm1 = m_pwm2; pwm2 = m_pwm1; duty_cycle = -duty_cycle;}
       
        ledcWrite( pwm1, duty_cycle);
        ledcWrite( pwm2, 0);
    }
    float getConv()
    {
        return conv;
    }

private:
    const uint m_pwm1;
    const uint m_pwm2;
    const uint m_PPR_encoder; //Pulses per revolution
    const float conv = (2 * std::numbers::pi) / (4 * m_PPR_encoder);   // ticks -> rads

  
};
// ---------------- Motores (globales para poder usarlos en loop) ----------------
motor motor1(26, 27, PPR_encoder, 32, 33); //Motor SGM25
motor motor2(16, 17, PPR_encoder, 18, 19); //Motor JGA25

// ---------------- ISR encoder 1----------------
void IRAM_ATTR handleEncoderISR1() {
    uint8_t a = digitalRead(motor1.m_channelPinA);
    uint8_t b = digitalRead(motor1.m_channelPinB);

    uint8_t currentState = (a << 1) | b;
    uint8_t index = (motor1.encoderState << 2) | currentState;

    motor1.ISRCounter += QUAD_TABLE[index];
    motor1.encoderState = currentState;
}
// ---------------- ISR encoder 2----------------
void IRAM_ATTR handleEncoderISR2() {
    uint8_t a = digitalRead(motor2.m_channelPinA);
    uint8_t b = digitalRead(motor2.m_channelPinB);

    uint8_t currentState = (a << 1) | b;
    uint8_t index = (motor2.encoderState << 2) | currentState;

    motor2.ISRCounter += QUAD_TABLE[index];
    motor2.encoderState = currentState;
}

//---------------- Inverse kinematics --------------
void inverseKinematics(float vp, float w)
{
    //This functions receives the speed references of the robot and returns the necessary motor speeds directly to pointers motor_1 and motor_2
    //Linear speed in m/s of the wheels
    float vl = vp - w*(L/2);
    float vr = vp + w*(L/2);

    //Angular speed in rad/s of the wheels

    float wl = vl/R;
    float wr = vr/R;

    //Angular speed in ticks/s, units that the controller can handle
    const float k =  motor1.getConv();
    motor1.referencia = lroundf( wl/k);
    motor2.referencia = lroundf(wr/k);

    //PID setpoint assign in order to give the controller new reference
    pidControllerM1.Setpoint= motor1.referencia;
    pidControllerM2.Setpoint = motor2.referencia;
}
//---------------- Odometry --------------
struct Pose { float x = 0.0f, y = 0.0f, theta = 0.0f; };
Pose pose;

void updateOdometry()
{
    // Read both deltas at the same time
    const float dRadL = motor1.getDeltaRad();    
    const float dRadR = motor2.getDeltaRad();   

    const float dsL = R * dRadL;                 // m
    const float dsR = R * dRadR;                 // m

    const float ds     = 0.5f * (dsL + dsR);
    const float dtheta = (dsR - dsL) / L;       

    
    const float thetaMid = pose.theta + 0.5f * dtheta;
    pose.x += ds * cosf(thetaMid);
    pose.y += ds * sinf(thetaMid);

    
    const float thetaNew = pose.theta + dtheta;
    pose.theta = atan2f(sinf(thetaNew), cosf(thetaNew));
}
void setup()
{
    //Initialisation of serial comunication
    Serial.begin(115200);
    Serial.setTimeout(20);

    //Initialisation of the motor
    motor1.begin();
    motor2.begin();

    //HW interruptions
    attachInterrupt(digitalPinToInterrupt(motor1.m_channelPinA), handleEncoderISR1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(motor1.m_channelPinB), handleEncoderISR1, CHANGE);

    attachInterrupt(digitalPinToInterrupt(motor2.m_channelPinA), handleEncoderISR2,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(motor2.m_channelPinB), handleEncoderISR2, CHANGE); 

    //Initialisation of the pid parameters
    pidControllerM1.Input = motor1.vel;
    pidControllerM1.SetSampleTime(t_window);
    pidControllerM1.SetOutputLimits( -PWM_MAX, PWM_MAX);
    pidControllerM1.TurnOn();

    pidControllerM2.Input = motor2.vel;
    pidControllerM2.SetSampleTime(t_window);
    pidControllerM2.SetOutputLimits( -PWM_MAX, PWM_MAX);
    pidControllerM2.TurnOn();
}
void loop()
{
     if (Serial.available() > 0) {
        String dato = Serial.readStringUntil('\n'); //Now we suppose that the reference is only vp 
        float vp = dato.toFloat(); 
        
        inverseKinematics( vp, 0.0); 
    }

    //Update pid controller of both motors
    motor1.updatePID(&pidControllerM1);
    motor2.updatePID(&pidControllerM2);


}