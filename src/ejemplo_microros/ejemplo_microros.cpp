#include <Arduino.h>

#include <micro_ros_platformio.h>

//Inclusion de cabeceras de micro-ROS
#include <rcl/rcl.h> //API base de ROS2
#include <rcl/error_handling.h> //Macros para detectar/gestionar erruores
#include <rclc/rclc.h> 
#include <rclc/executor.h> //Planificador que lanza callbacks

#include <std_msgs/msg/int32.h> //Definición del mensaje Int32
#include <stdio.h> //Para el print F
// ---------------- MICRO-ROS ----------------

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t publisher;

std_msgs__msg__Int32 msg;

int contador = 0;

// ---------------- SETUP ----------------

void setup()
{
    // Puerto serie USB
    Serial.begin(115200);
    delay(2000);

    // Transporte micro-ROS por puerto serie
    set_microros_serial_transports(Serial);

    delay(2000);

    allocator = rcl_get_default_allocator();

    // Inicializar ROS 2
    rclc_support_init(
        &support,
        0,
        NULL,
        &allocator
    );

    // Crear nodo
    rclc_node_init_default(
        &node,
        "esp32_node",
        "",
        &support
    );

    // Crear publisher
    rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "/ping"
    );

    msg.data = 0;
}

// ---------------- LOOP ----------------

void loop()
{
    msg.data = contador++;

    rcl_publish(
        &publisher,
        &msg,
        NULL
    );

    delay(1000);
}