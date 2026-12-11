#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>

// Kredensial Hotspot HP
const char *ssid = "MENTOS";
const char *password = "SODA45rom.";

// OTA password
const char *otaPassword = "balance123";

WebServer server(80);

// Menyimpan perintah terakhir dari HP
String currentCommand = "STOP";

// Parameter PID sementara
float Kp = 18.0;
float Ki = 0.0;
float Kd = 0.8;

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Self Balancing Robot</title>
    <style>
        body {
            font-family: Arial, sans-serif;
            text-align: center;
            background: #ffffff;
            color: #111111;
            padding: 20px;
            margin: 0;
        }

        .stack {
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 8px;
        }

        button {
            width: 180px;
            height: 44px;
            font-size: 14px;
            border: 1px solid #111111;
            border-radius: 4px;
            background: #ffffff;
            color: #111111;
            cursor: pointer;
        }

        button:active {
            background: #111111;
            color: #ffffff;
        }

        input {
            width: 164px;
            padding: 7px;
            border: 1px solid #111111;
            border-radius: 4px;
            background: #ffffff;
            color: #111111;
            text-align: center;
        }

        hr {
            border: none;
            border-top: 1px solid #cccccc;
            margin: 20px auto;
            max-width: 220px;
        }
    </style>
</head>

<body>
    <h2>Self Balancing Robot</h2>
    <p>Hotspot Control Panel</p>

    <div class="stack">
        <button onclick="sendCommand('FORWARD')">MAJU</button>
        <button onclick="sendCommand('BACKWARD')">MUNDUR</button>
        <button onclick="sendCommand('LEFT')">KIRI</button>
        <button onclick="sendCommand('RIGHT')">KANAN</button>
        <button onclick="sendCommand('STOP')">STOP</button>
    </div>

    <hr>

    <h3>PID Tuning</h3>

    <div class="stack">
        <input id="kp" type="number" step="0.1" value="18" placeholder="Kp">
        <input id="ki" type="number" step="0.01" value="0" placeholder="Ki">
        <input id="kd" type="number" step="0.1" value="0.8" placeholder="Kd">
        <button onclick="sendPID()">UPDATE PID</button>
    </div>

    <p id="status">Ready</p>

    <script>
        async function sendCommand(command) {
            try {
                await fetch('/command?value=' + command);
                document.getElementById('status').innerText = 'Command: ' + command;
            } catch (error) {
                document.getElementById('status').innerText = 'Connection error';
            }
        }

        async function sendPID() {
            const kp = document.getElementById('kp').value;
            const ki = document.getElementById('ki').value;
            const kd = document.getElementById('kd').value;

            try {
                await fetch(`/pid?kp=${kp}&ki=${ki}&kd=${kd}`);
                document.getElementById('status').innerText = 'PID updated';
            } catch (error) {
                document.getElementById('status').innerText = 'PID update failed';
            }
        }
    </script>
</body>
</html>
)rawliteral";

void handleRoot()
{
    server.send(200, "text/html", webpage);
}

void handleCommand()
{
    if (server.hasArg("value"))
    {
        currentCommand = server.arg("value");
        Serial.print("Command received: ");
        Serial.println(currentCommand);
        server.send(200, "text/plain", "OK");
    }
    else
    {
        server.send(400, "text/plain", "Missing command");
    }
}

void handlePID()
{
    if (server.hasArg("kp") && server.hasArg("ki") && server.hasArg("kd"))
    {
        Kp = server.arg("kp").toFloat();
        Ki = server.arg("ki").toFloat();
        Kd = server.arg("kd").toFloat();
        Serial.println("PID updated:");
        Serial.printf("Kp: %.2f | Ki: %.2f | Kd: %.2f\n", Kp, Ki, Kd);
        server.send(200, "text/plain", "PID Updated");
    }
    else
    {
        server.send(400, "text/plain", "Missing PID values");
    }
}

void setup()
{
    Serial.begin(115200);

    // Mode Station (menyambung ke hotspot HP)
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);

    Serial.println();
    Serial.print("Connecting to hotspot: ");
    Serial.println(ssid);

    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
    }

    Serial.println();
    Serial.println("Wi-Fi connected!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());

    server.on("/", handleRoot);
    server.on("/command", handleCommand);
    server.on("/pid", handlePID);
    server.begin();

    ArduinoOTA.setHostname("SelfBalanceBot");
    ArduinoOTA.setPassword(otaPassword);

    ArduinoOTA
        .onStart([]()
                 { Serial.println("OTA Update Started"); })
        .onEnd([]()
               { Serial.println("\nOTA Update Finished"); })
        .onProgress([](unsigned int progress, unsigned int total)
                    { Serial.printf("Progress: %u%%\r", (progress * 100) / total); })
        .onError([](ota_error_t error)
                 { Serial.printf("OTA Error: %u\n", error); });

    ArduinoOTA.begin();

    Serial.println("Web server ready");
    Serial.println("OTA ready");
}

void loop()
{
    server.handleClient();
    ArduinoOTA.handle();
}