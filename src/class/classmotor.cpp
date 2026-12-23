#include <Arduino.h>
#include <numbers>
#include <PIDController.hpp>
#include <array>
//---------Libraries for wifi and ROS communication------
#include <micro_ros_platformio.h>
#include <WiFi.h>
#include "robot_web.h" //server creado 
#include <rcl/rcl.h>
#include <rclc/rclc.h>
//----------Micro-ros type include
#include <geometry_msgs/msg/pose2_d.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
//---------FreeRtos includes---------
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

//---------Parameters and variables for Wifi-----
#include "secrets.h"

IPAddress agent_ip(172, 25, 226, 116); //Ip of where the agent is, in this case it is the laptop
size_t agent_port = 8888;

// ---------------- micro-ROS ----------------
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_publisher_t pose_publisher = rcl_get_zero_initialized_publisher();
geometry_msgs__msg__Pose2D pose_msg;

//Subcriber variables
rcl_subscription_t cmd_vel_sub = rcl_get_zero_initialized_subscription();
geometry_msgs__msg__Twist cmd_vel_msg;
rclc_executor_t executor;

// Última referencia recibida, compartida entre núcleos
float cmd_v = 0.0f, cmd_w = 0.0f;
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Constructive parameters of the Robot ----------------
const float L = 0.188;
const float R = 0.0345;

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
    bool updatePID(PID::PIDController<float>* pid, bool update)
    {
        if (!update) return false; //! operador loigco not

        if (pid->Setpoint == 0) { //Si el setpoint es 0, hay que resettear el PID para eliminar la integral
            pid->TurnOff();
            pid->TurnOn();      // integral a 0
            pid->Output = 0;    // PWM a 0
        }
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
motor motor1(27, 26, PPR_encoder, 32, 33); //Motor SGM25, Rueda derecha
motor motor2(17, 16, PPR_encoder, 19, 18); //Motor JGA25, Rueda izquierda


// ---------------- Sensores ultrasonicos (lectura no bloqueante) ----------------
// Orden: 0 = izquierdo, 1 = central, 2 = derecho.
const uint8_t N_SENS = 3;
const uint8_t TRIG[N_SENS] = {14, 22, 23};
const uint8_t ECHO[N_SENS] = {13, 35, 34};

const float DISTANCIA_MINIMA = 20.0f;       // cm
const float HIST_OBSTACULO = 3.0f;          // histéresis para evitar parpadeos
const unsigned long INTERVALO_DISPARO_MS = 20; // un sensor cada 20 ms; cada uno cada 60 ms

float distanciaSensor[N_SENS] = {999.0f, 999.0f, 999.0f};
bool obstaculoSensor[N_SENS] = {false, false, false};
int cuentaCerca[N_SENS] = {0, 0, 0};
int cuentaLejos[N_SENS] = {0, 0, 0};
bool obstaculo = false;

volatile unsigned long inicioEcho[N_SENS] = {0, 0, 0};
volatile unsigned long duracionEcho[N_SENS] = {0, 0, 0};
volatile bool ecoNuevo[N_SENS] = {false, false, false};
portMUX_TYPE echoMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR medirEcho(uint8_t i)
{
    if (digitalRead(ECHO[i]) == HIGH)
    {
        inicioEcho[i] = micros();
    }
    else
    {
        unsigned long inicio = inicioEcho[i];
        if (inicio != 0)
        {
            portENTER_CRITICAL_ISR(&echoMux);
            duracionEcho[i] = micros() - inicio;
            ecoNuevo[i] = true;
            inicioEcho[i] = 0;
            portEXIT_CRITICAL_ISR(&echoMux);
        }
    }
}

void IRAM_ATTR ecoIzquierdoISR() { medirEcho(0); }
void IRAM_ATTR ecoCentralISR()   { medirEcho(1); }
void IRAM_ATTR ecoDerechoISR()   { medirEcho(2); }

void decidirObstaculo(uint8_t i)
{
    if (distanciaSensor[i] < DISTANCIA_MINIMA)
    {
        cuentaLejos[i] = 0;
        if (cuentaCerca[i] < 2) cuentaCerca[i]++;
        if (cuentaCerca[i] >= 2) obstaculoSensor[i] = true;
    }
    else if (distanciaSensor[i] > DISTANCIA_MINIMA + HIST_OBSTACULO)
    {
        cuentaCerca[i] = 0;
        if (cuentaLejos[i] < 3) cuentaLejos[i]++;
        if (cuentaLejos[i] >= 3) obstaculoSensor[i] = false;
    }

    obstaculo = obstaculoSensor[0] || obstaculoSensor[1] || obstaculoSensor[2];
}

void dispararSensor(uint8_t i)
{
    digitalWrite(TRIG[i], LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG[i], HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG[i], LOW);
}

// Se llama continuamente desde loop(). Nunca espera al pulso ECHO:
// las interrupciones miden su duración mientras el PID sigue trabajando.
void actualizarUltrasonicos()
{
    static uint8_t turno = 0;
    static unsigned long ultimoDisparo = 0;
    static bool disparado[N_SENS] = {false, false, false};

    const unsigned long ahora = millis();
    if (ahora - ultimoDisparo < INTERVALO_DISPARO_MS) return;
    ultimoDisparo = ahora;

    // Recoger el eco del disparo anterior de este sensor.
    unsigned long ancho = 0;
    bool recibido = false;
    portENTER_CRITICAL(&echoMux);
    if (ecoNuevo[turno])
    {
        ancho = duracionEcho[turno];
        ecoNuevo[turno] = false;
        recibido = true;
    }
    portEXIT_CRITICAL(&echoMux);

    if (disparado[turno])
    {
        if (recibido && ancho > 0)
        {
            float d = ancho * 0.0343f / 2.0f;
            distanciaSensor[turno] = (d <= 300.0f) ? d : 999.0f;
        }
        else
        {
            distanciaSensor[turno] = 999.0f; // sin eco: no se detecta obstáculo
        }
        decidirObstaculo(turno);
    }

    // Disparar solo un sensor cada vez para reducir interferencias entre ecos.
    dispararSensor(turno);
    disparado[turno] = true;

    turno++;
    if (turno >= N_SENS) turno = 0;
}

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
    motor1.referencia = lroundf(wr/k);
    motor2.referencia = lroundf(wl/k);

    //PID setpoint assign in order to give the controller new reference
    pidControllerM1.Setpoint= motor1.referencia;
    pidControllerM2.Setpoint = motor2.referencia;
}

//---------------- Odometry --------------
struct Pose { float x = 0.0f, y = 0.0f, theta = 0.0f; };
Pose pose;

// Protege el acceso a la pose entre los dos núcleos
portMUX_TYPE poseMux = portMUX_INITIALIZER_UNLOCKED;

Pose getPose()
{
    Pose localPose;

    portENTER_CRITICAL(&poseMux); //this is necessary because there are two cores modifying the pose so we need to not permit access from the other core while reading
    localPose = pose;
    portEXIT_CRITICAL(&poseMux);

    return localPose;
}
void updateOdometry()
{
    const float dRadR = motor1.getDeltaRad();
    const float dRadL = motor2.getDeltaRad();

    const float dsL = R * dRadL;
    const float dsR = R * dRadR;

    const float ds = 0.5f * (dsL + dsR);
    const float dtheta = (dsR - dsL) / L;

    // Copia local de la pose
    Pose p = getPose();

    const float thetaMid = p.theta + 0.5f * dtheta;

    p.x += ds * cosf(thetaMid);
    p.y += ds * sinf(thetaMid);

    const float thetaNew = p.theta + dtheta;
    p.theta = atan2f(sinf(thetaNew), cosf(thetaNew));

    // Actualizar pose protegida
    portENTER_CRITICAL(&poseMux);
    pose = p;
    portEXIT_CRITICAL(&poseMux);
}

//------Task selector -----

enum Task {
    STANDBY,
    TASK_1,
    TASK_2,
    TASK_3,
    TASK_4,
    TASK_5,
    TASK_6,
    TASK_7
};
Task currentTask = STANDBY;
uint8_t  state = 0;
void selectTask(uint8_t task)
{
    if (task >= 0 && task <= 7)
    {
        currentTask = static_cast<Task>(task);
        state = 0;
    }
}

//------Standby -----
void stop()
{

    inverseKinematics(0.0, 0.0);
}
//------Task 1-----
void task1()
{
     
    static unsigned long startTime = 0;

    if (state == 0)
    {
        inverseKinematics(0.1, 0.0);
        startTime = millis();
        state = 1;
    }

    if (state == 1 && millis() - startTime >= 20000)
    {
        inverseKinematics(0.0, 0.0);
        state = 2;
    }
}
//------Task 2-----
void task2()
{
    Pose currentPose = getPose();
    static float x0 = 0.0; //Begginning pose
    static float y0 = 0.0;

    if (state == 0)
    {
        x0 = currentPose.x;
        y0 = currentPose.y;

        inverseKinematics(0.1, 0.0);
        state = 1;
    }
    if (state == 1)
        {
            float d = sqrt(
            (currentPose.x - x0) * (currentPose.x - x0) +
            (currentPose.y - y0) * (currentPose.y - y0)
        );

        if (d >= 2.0)
        {
            inverseKinematics(0.0, 0.0);
            state = 2;
        }
    }
}
//--------Task 3 ----
void task3()
{
    static unsigned long startTime = 0;
    if (state == 0)
    {
        inverseKinematics(0.2513, 0.6283);
        startTime = millis();
        state = 1;
    }

    if (state == 1 && millis() - startTime >= 10000)
    {
        inverseKinematics(0.0, 0.0);
        state = 2;
    }
}
//FreeRtos task that run in the other core of the esp32
void odometryPublisherTask(void * parameter)
{
    const TickType_t period = pdMS_TO_TICKS(10);   // antes 100
    TickType_t lastWakeTime = xTaskGetTickCount();

    Pose localPose;
    uint8_t count = 0;

    while (true)
    {
        // Atender mensajes entrantes (cmd_vel)
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

        // Publicar la pose cada 10 iteraciones (10 ms x 10 = 100 ms, como antes)
        if (++count >= 10)
        {
            count = 0;

            portENTER_CRITICAL(&poseMux);
            localPose = pose;
            portEXIT_CRITICAL(&poseMux);

            pose_msg.x = localPose.x;
            pose_msg.y = localPose.y;
            pose_msg.theta = localPose.theta;

            rcl_ret_t ret = rcl_publish(
                &pose_publisher,
                &pose_msg,
                NULL
            );

            if (ret != RCL_RET_OK) {
                Serial.printf("rcl_publish error: %d\n", ret);
            }
        }

        vTaskDelayUntil(&lastWakeTime, period);
    }
}
//--------Task 4 ----
float Kp_theta = 4.0f;   // rad/s per rad 
const float W_MAX    = 0.5f;   // rad/s, angular speed saturation
void task4()
{
    static float x0, y0, theta0; //It only initializes one time at the first call
    Pose currentPose;
    if (state == 0)
    {
        currentPose = getPose();
        x0 = currentPose.x; y0 = currentPose.y; theta0 = currentPose.theta; 
        state = 1;
    }
    if (state == 1)
    {
        currentPose = getPose();
        float e = theta0 - currentPose.theta;
        e = atan2f(sinf(e), cosf(e));                  // normaliza a [-pi, pi]
        float w = constrain(Kp_theta * e, -W_MAX, W_MAX); 
        inverseKinematics(0.1f, w);

        float d = (currentPose.x - x0) * cosf(theta0)
        + (currentPose.y - y0) * sinf(theta0); //De pose difference is being projected in the initial line being described by theta0
        if (d >= 2.0f) { inverseKinematics(0.0f, 0.0f); state = 2; }
    }
}
//--------Task 5 ----
struct Waypoint{
    float x;
    float y;
};

Waypoint path[] = {
    {0.5f, 0.0f},
    {0.5f, 0.5f},
    {0.0f, 0.5f},
    {0.0f, 0.0f}
};
const int NUM_POINTS = sizeof(path) / sizeof(path[0]);

int currentPoint = 0;

const float LOOKAHEAD = 0.8f;   // [m] cambio de waypoint intermedio
const float GOAL_TOL  = 0.03f;   // [m] tolerancia en el punto final
const float V_REF     = 0.1f;    // [m/s] velocidad de avance

void task5()
{
    static float x0, y0, theta0;   // pose inicial de la trayectoria
    static float xd, yd;           // waypoint actual en coordenadas globales

    // Estado 0: preparar el waypoint
    if (state == 0)
    {
        if (currentPoint == 0)     // el origen se guarda solo al empezar
        {
            Pose startPose = getPose();
            x0 = startPose.x;
            y0 = startPose.y;
            theta0 = startPose.theta;
        }

        // Transformar waypoint local a coordenadas globales
        xd = x0 + path[currentPoint].x * cosf(theta0)
                - path[currentPoint].y * sinf(theta0);

        yd = y0 + path[currentPoint].x * sinf(theta0)
                + path[currentPoint].y * cosf(theta0);

        state = (currentPoint == 0) ? 1 : 2;   // girar parado solo al inicio
    }

    // Estado 1: orientarse hacia el primer punto
    if (state == 1)
    {
        Pose currentPose = getPose();

        float theta_d = atan2f(yd - currentPose.y, xd - currentPose.x);
        float e = theta_d - currentPose.theta;
        e = atan2f(sinf(e), cosf(e));

        if (fabsf(e) < 0.03f)
        {
            inverseKinematics(0.0f, 0.0f);
            state = 2;
        }
        else
        {
            float w = constrain(Kp_theta * e, -W_MAX, W_MAX);
            inverseKinematics(0.0f, w);
        }
    }

    // Estado 2: avanzar apuntando continuamente al waypoint
    if (state == 2)
    {
        Pose currentPose = getPose();

        float dx = xd - currentPose.x;
        float dy = yd - currentPose.y;
        float d = sqrtf(dx * dx + dy * dy);

        float theta_d = atan2f(dy, dx);
        float e = theta_d - currentPose.theta;
        e = atan2f(sinf(e), cosf(e));

        bool isLast = (currentPoint == NUM_POINTS - 1);
        float radius = isLast ? GOAL_TOL : LOOKAHEAD;

        if (d >= radius)
        {
            float w = constrain(Kp_theta * e, -W_MAX, W_MAX);
            float v = V_REF * fmaxf(0.0f, cosf(e));   // frena si está desalineado
            inverseKinematics(v, w);
        }
        else
        {
            if (isLast) inverseKinematics(0.0f, 0.0f);
            state = 3;                                // en intermedios no se para
        }
    }

    // Estado 3: pasar al siguiente waypoint
    if (state == 3)
    {
        currentPoint++;

        if (currentPoint >= NUM_POINTS)
        {
            currentPoint = 0;
            state = 4;             // trayectoria completada
        }
        else
        {
            state = 0;
        }
    }

    // Estado 4: robot parado
    if (state == 4)
    {
        inverseKinematics(0.0f, 0.0f);
    }
}
//--------Task 6 ----
void task6()
{
    static float x0 = 0.0f;
    static float y0 = 0.0f;

    if (state == 0)
    {
        Pose currentPose = getPose();
        x0 = currentPose.x;
        y0 = currentPose.y;
        state = 1;
    }

    if (state == 1)
    {
        Pose currentPose = getPose();
        float d = sqrtf(
            (currentPose.x - x0) * (currentPose.x - x0) +
            (currentPose.y - y0) * (currentPose.y - y0)
        );

        if (d >= 2.0f)
        {
            inverseKinematics(0.0f, 0.0f);
            state = 2;
            return;
        }

        // La lectura ultrasónica no bloquea el control PID.
        if (obstaculoSensor[1])
            inverseKinematics(0.0f, 0.0f);
        else
            inverseKinematics(0.1f, 0.0f);
    }
}

//--------Task 7 ----
void cmd_vel_callback(const void* msgin)
{
    const geometry_msgs__msg__Twist* m = (const geometry_msgs__msg__Twist*)msgin;

    portENTER_CRITICAL(&cmdMux);
    cmd_v = m->linear.x;
    cmd_w = m->angular.z;
    portEXIT_CRITICAL(&cmdMux);
}

void task7()
{
    float v, w;

    portENTER_CRITICAL(&cmdMux);
    v = cmd_v;
    w = cmd_w;
    portEXIT_CRITICAL(&cmdMux);

    inverseKinematics(v, w);
}
//--------Micro-Ros initialisation function-------
bool initMicroROS()
{
    // Allocator
    allocator = rcl_get_default_allocator();

    // Support
    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
        return false;

    // Node
    if (rclc_node_init_default(
        &node,
        "robot_node",
        "",
        &support) != RCL_RET_OK)
        return false;

    // Initialize pose message
    geometry_msgs__msg__Pose2D__init(&pose_msg);
    // Publisher
    if (rclc_publisher_init_default( 
        &pose_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Pose2D),
        "/Pose2D") != RCL_RET_OK)
        return false;

    // Initialize vel message
    geometry_msgs__msg__Twist__init(&cmd_vel_msg);
    // Subscriber 
    if (rclc_subscription_init_default(
        &cmd_vel_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel") != RCL_RET_OK)
        return false;

    if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK)
        return false;

    if (rclc_executor_add_subscription(
        &executor, &cmd_vel_sub, &cmd_vel_msg,
        &cmd_vel_callback, ON_NEW_DATA) != RCL_RET_OK)
        return false;
    return true;
}
void setup()
{
    //Initialisation of serial comunication
    Serial.begin(115200);
    Serial.setTimeout(20);


    // Inicializacion de los sensores ultrasonicos
    pinMode(TRIG[0], OUTPUT);
    pinMode(ECHO[0], INPUT);
    pinMode(TRIG[1], OUTPUT);
    pinMode(ECHO[1], INPUT);
    pinMode(TRIG[2], OUTPUT);
    pinMode(ECHO[2], INPUT);

    digitalWrite(TRIG[0], LOW);
    digitalWrite(TRIG[1], LOW);
    digitalWrite(TRIG[2], LOW);

    attachInterrupt(digitalPinToInterrupt(ECHO[0]), ecoIzquierdoISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ECHO[1]), ecoCentralISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ECHO[2]), ecoDerechoISR, CHANGE);

   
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

    //-------Conexion Wifi e inicialización del servidor
    Serial.println("Conectando al WiFi...");
    WiFi.begin(WIFI_SSID, WIFI_PSK);
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
    }

    Serial.println("\nWiFi conectado");
    Serial.print("IP del ESP32: ");
    Serial.println(WiFi.localIP());
    initWebServer();
    Serial.println("Servidor web iniciado");

    //Initialise ESP32 micro-ros communication
    set_microros_wifi_transports(WIFI_SSID, WIFI_PSK, agent_ip, agent_port); //this command establishes communication between ros2 agent and esp32 client via wifi

    if (initMicroROS())
    {
    Serial.println("Micro-ROS inicializado correctamente");

    delay(2000);

    // Crear tarea de publicación en el núcleo 0
    BaseType_t result = xTaskCreatePinnedToCore(
        odometryPublisherTask,
        "OdometryPublisher",
        8192,
        NULL,
        1,
        NULL,
        0
    );

    if (result != pdPASS) {
        Serial.println("Error creando tarea de odometria");
    }
    else {
        Serial.println("Tarea de odometria iniciada");
    }
    }
    else
    {
        Serial.println("Error inicializando micro-ROS");
    }
}

//--------Loop code
void loop()
{
    handleWebServer();
    actualizarUltrasonicos();
    static Task previousTask = currentTask; //Keeps the value between calls, it is only assigned to currentTask once

    if ( currentTask != previousTask)
    {
        state = 0;
        

        if ( currentTask == TASK_5 ){currentPoint = 0;} //Reset currentPoint if task5 is not completed
        previousTask = currentTask;
    }
   

    bool update1 = pidControllerM1.Update(); //Timer counter surpassed PID frecuency
    bool update2 = pidControllerM2.Update();

    if (update1)
    { 
        updateOdometry(); //Calculate odometry if the time step ocurred
    }

    //Update pid controller of both motors
    motor1.updatePID(&pidControllerM1, update1);
    motor2.updatePID(&pidControllerM2, update2);

    switch (currentTask) //Task selection
    {
        case STANDBY: stop(); break;
        case TASK_1: task1(); break;
        case TASK_2: task2(); break;
        case TASK_3: task3(); break;
        case TASK_4: task4(); break;
        case TASK_5: task5(); break;
        case TASK_6: task6(); break;
        case TASK_7: task7(); break;
    }

}