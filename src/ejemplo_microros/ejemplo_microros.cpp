
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <WiFi.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

// Datos de la red WiFi
char ssid[] = "Galaxy A55 5G C3D8";
char psk[]  = "burger33";

// IP local del ordenador donde se ejecuta micro-ROS Agent
IPAddress agent_ip(10, 26, 255, 116); // Sustituir por tu IP
size_t agent_port = 8888;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

void error_loop() {
    while (true) {
        Serial.println("Error inicializando micro-ROS");
        delay(1000);
    }
}

#define RCCHECK(fn) { \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { \
        Serial.print("Error en "); \
        Serial.print(#fn); \
        Serial.print(" | Codigo: "); \
        Serial.println(rc); \
        error_loop(); \
    } \
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println("Conectando a micro-ROS por WiFi...");

    // Configurar transporte WiFi/UDP
    set_microros_wifi_transports(ssid, psk, agent_ip, agent_port);

    set_microros_wifi_transports(ssid, psk, agent_ip, agent_port);

    delay(3000);

    Serial.print("IP del ESP32: ");
    Serial.println(WiFi.localIP());

    Serial.print("IP del Agent: ");
    Serial.println(agent_ip);

    Serial.println("Inicializando micro-ROS...");
    // Inicializar micro-ROS
    allocator = rcl_get_default_allocator();

    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

    // Crear nodo ROS 2
    RCCHECK(rclc_node_init_default(
        &node,
        "esp32_robot",
        "",
        &support
    ));

    Serial.println("Nodo micro-ROS inicializado correctamente");
}

void loop() {
    delay(1000);
}
