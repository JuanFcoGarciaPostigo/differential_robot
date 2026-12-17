#ifndef ROBOT_WEB_H
#define ROBOT_WEB_H

#include <Arduino.h>

void initWebServer();
void handleWebServer();

void selectTask(uint8_t task);

#endif