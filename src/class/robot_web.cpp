
#include "robot_web.h"
#include <WiFi.h>
#include <WebServer.h>

// Servidor HTTP
WebServer server(80);

// Función definida en classmotor.cpp
extern void selectTask(uint8_t task);

// Página principal
void handleRoot()
{
    const char html[] PROGMEM = R"rawliteral(
    <!DOCTYPE html>
    <html>
    <head>
        <meta name="viewport" content="width=device-width, initial-scale=1">
        <title>Robot diferencial</title>
        <style>
            body {
                font-family: Arial;
                text-align: center;
                background: #f2f2f2;
                padding: 20px;
            }
            button {
                width: 80%;
                max-width: 300px;
                padding: 18px;
                margin: 8px;
                font-size: 18px;
                border: none;
                border-radius: 8px;
                background: #1976d2;
                color: white;
            }
            #status {
                margin: 20px;
                font-size: 18px;
            }
        </style>
    </head>

    <body>
        <h1>Control del robot</h1>
        <div id="status">Selecciona una tarea</div>

        <button onclick="selectTask(0)">Standby</button>
        <button onclick="selectTask(1)">Tarea 1</button>
        <button onclick="selectTask(2)">Tarea 2</button>
        <button onclick="selectTask(3)">Tarea 3</button>
        <button onclick="selectTask(4)">Tarea 4</button>
        <button onclick="selectTask(5)">Tarea 5</button>
        <button onclick="selectTask(6)">Tarea 6</button>
        <button onclick="selectTask(7)">Tarea 7</button>

        <script>
            function selectTask(n) {
                fetch('/task?n=' + n)
                    .then(response => response.text())
                    .then(data => {
                        document.getElementById('status').innerText = data;
                    });
            }
        </script>
    </body>
    </html>
    )rawliteral";

    server.send(200, "text/html", html);
}

// Recepción de selección de tarea
void handleTask()
{
    int task = server.arg("n").toInt();

    if (task >= 0 && task <= 7)
    {
        selectTask(task);
        if( task == 0)
        {
              server.send(200, "text/plain", "Robot en STANDBY");
        }
        else
        {
        server.send(200, "text/plain",
                    "Tarea " + String(task) + " seleccionada");
        }
    }
    else
    {
        server.send(400, "text/plain", "Tarea no valida");
    }
}

// Inicialización del servidor
void initWebServer()
{
    server.on("/", HTTP_GET, handleRoot);
    server.on("/task", HTTP_GET, handleTask);

    server.begin();
}

// Atención de peticiones HTTP
void handleWebServer()
{
    server.handleClient();
}
