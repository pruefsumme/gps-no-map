from flask import Flask, Response, render_template_string, request, jsonify
import paho.mqtt.client as mqtt
import json
import time
import threading
import queue
import logging
from datetime import datetime
from flask_cors import CORS
import os

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)

def load_env(path=".env"):
    if not os.path.exists(path):
        return
    with open(path, "r", encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip()
            value = value.strip().strip('"').strip("'")
            if key and key not in os.environ:
                os.environ[key] = value

def read_int_env(name, default):
    try:
        return int(os.getenv(name, "") or default)
    except ValueError:
        return default

def read_bool_env(name, default):
    value = os.getenv(name)
    if value is None:
        return default
    return value.strip().lower() in {"1", "true", "yes", "y", "on"}

app = Flask(__name__)
CORS(app)

class MQTTSSEBridge:
    def __init__(self, mqtt_broker="", mqtt_port=1883, mqtt_username=None, mqtt_password=None):
        self.mqtt_broker = mqtt_broker
        self.mqtt_port = mqtt_port
        self.mqtt_username = mqtt_username
        self.mqtt_password = mqtt_password
        
        self.mqtt_client = None
        self.mqtt_connected = False
        
        self.clients = {}
        self.client_counter = 0
        
        self.stats = {
            "scan_2d_count": 0,
            "pointcloud_count": 0,
            "status_updates": 0,
            "connected_clients": 0,
            "uwb_measurements": {},
            "uwb_stations": {},
            "last_2d_scan": None,
            "last_pointcloud": None,
            "mqtt_status": "disconnected"
        }
        
        self.topics = [
            "gpsno/v2/test/lidar/2d",
            "gpsno/v2/test/lidar/3d", 
            "gpsno/v2/test/lidar/status",
            "gpsno/v2/test/uwb/measurements/+",
            "gpsno/v2/test/uwb/stations/+",
            "gpsno/v2/stations/+/telemetry/scan",
            "gpsno/v2/stations/+/telemetry/pose",
            "gpsno/v2/stations/+/telemetry/map",
            "gpsno/v2/stations/+/telemetry/map_image",
            "gpsno/v2/stations/+/telemetry/status"
        ]
        
        self.setup_mqtt()
    
    def setup_mqtt(self):
        try:
            self.mqtt_client = mqtt.Client(client_id="mqtt_sse_bridge")
            
            self.mqtt_client.on_connect = self.on_mqtt_connect
            self.mqtt_client.on_disconnect = self.on_mqtt_disconnect
            self.mqtt_client.on_message = self.on_mqtt_message
            
            if self.mqtt_username and self.mqtt_password:
                self.mqtt_client.username_pw_set(self.mqtt_username, self.mqtt_password)
                logger.info(f"MQTT Credentials gesetzt für User: {self.mqtt_username}")
            
            logger.info("MQTT Client konfiguriert")
            
        except Exception as e:
            logger.error(f"MQTT Setup Fehler: {e}")
    
    def connect_mqtt(self):
        try:
            logger.info(f"Verbinde zu MQTT Broker {self.mqtt_broker}:{self.mqtt_port}")
            self.mqtt_client.connect(self.mqtt_broker, self.mqtt_port, 60)
            self.mqtt_client.loop_start()
            return True
        except Exception as e:
            logger.error(f"MQTT Verbindung fehlgeschlagen: {e}")
            self.stats["mqtt_status"] = "error"
            return False
    
    def disconnect_mqtt(self):
        if self.mqtt_client:
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
        self.mqtt_connected = False
        self.stats["mqtt_status"] = "disconnected"
    
    def on_mqtt_connect(self, client, userdata, flags, rc):
        if rc == 0:
            logger.info("MQTT erfolgreich verbunden")
            self.mqtt_connected = True
            self.stats["mqtt_status"] = "connected"
            
            for topic in self.topics:
                client.subscribe(topic)
                logger.info(f"Topic abonniert: {topic}")
        else:
            logger.error(f"MQTT Verbindung fehlgeschlagen, Code: {rc}")
            self.stats["mqtt_status"] = "error"
    
    def on_mqtt_disconnect(self, client, userdata, rc):
        logger.warning("MQTT Verbindung getrennt")
        self.mqtt_connected = False
        self.stats["mqtt_status"] = "disconnected"
    
    def on_mqtt_message(self, client, userdata, msg):
        try:
            topic = msg.topic
            payload = msg.payload.decode('utf-8')
            
            self.broadcast_to_clients(topic, payload)
            
            if topic == "gpsno/v2/test/lidar/2d" or topic.endswith("/telemetry/scan"):
                self.stats["scan_2d_count"] += 1
                self.stats["last_2d_scan"] = datetime.now().isoformat()
            elif topic == "gpsno/v2/test/lidar/3d":
                self.stats["pointcloud_count"] += 1
                self.stats["last_pointcloud"] = datetime.now().isoformat()
            elif topic == "gpsno/v2/test/lidar/status" or topic.endswith("/telemetry/status"):
                self.stats["status_updates"] += 1
            elif topic.startswith("gpsno/v2/test/uwb/measurements"):
                try:
                    data = json.loads(payload)
                    source = data.get("source")
                    if source not in self.stats["uwb_measurements"]:
                        self.stats["uwb_measurements"][source] = 0
                    
                    self.stats["uwb_measurements"][source] += 1

                except json.JSONDecodeError:
                    logger.warning("UWB Nachricht konnte nicht geparst werden")
            elif topic.startswith("gpsno/v2/test/uwb/stations"):
                try:
                    data = json.loads(payload)
                    mac_address = data.get("mac_address")
                    if mac_address:
                        self.stats["uwb_stations"][mac_address] = data
                except json.JSONDecodeError:
                    logger.warning("UWB Stations Nachricht konnte nicht geparst werden")
                                    
            logger.debug(f"MQTT Nachricht empfangen: {topic} ({len(payload)} bytes)")
            
        except Exception as e:
            logger.error(f"Fehler beim Verarbeiten der MQTT Nachricht: {e}")
    
    def broadcast_to_clients(self, topic, data):
        message = {
            "topic": topic,
            "data": data,
            "timestamp": time.time()
        }
        
        disconnected_clients = []
        for client_id, client_queue in self.clients.items():
            try:
                client_queue.put_nowait(message)
            except queue.Full:
                logger.warning(f"Client {client_id} Queue voll, entferne Client")
                disconnected_clients.append(client_id)
            except Exception as e:
                logger.error(f"Fehler beim Senden an Client {client_id}: {e}")
                disconnected_clients.append(client_id)
        
        for client_id in disconnected_clients:
            self.remove_client(client_id)
    
    def add_client(self):
        self.client_counter += 1
        client_id = f"client_{self.client_counter}"
        self.clients[client_id] = queue.Queue(maxsize=100)
        self.stats["connected_clients"] = len(self.clients)
        logger.info(f"SSE Client hinzugefügt: {client_id} (Total: {len(self.clients)})")
        return client_id
    
    def remove_client(self, client_id):
        if client_id in self.clients:
            del self.clients[client_id]
            self.stats["connected_clients"] = len(self.clients)
            logger.info(f"SSE Client entfernt: {client_id} (Total: {len(self.clients)})")
    
    def get_client_queue(self, client_id):
        return self.clients.get(client_id)

bridge = None

def create_bridge(mqtt_broker="localhost", mqtt_port=1883, mqtt_username=None, mqtt_password=None):
    global bridge
    bridge = MQTTSSEBridge(mqtt_broker, mqtt_port, mqtt_username, mqtt_password)
    return bridge.connect_mqtt()

@app.route('/')
def index():
    html = """
    <!DOCTYPE html>
    <html>
    <head>
        <title>MQTT SSE Bridge</title>
        <style>
            body { font-family: Arial, sans-serif; margin: 40px; background: #f5f5f5; }
            .container { max-width: 1200px; margin: 0 auto; }
            .card { background: white; padding: 20px; margin: 20px 0; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }
            .status { display: inline-block; padding: 4px 12px; border-radius: 20px; color: white; font-size: 12px; }
            .status.connected { background: #4CAF50; }
            .status.disconnected { background: #f44336; }
            .stats { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 20px; }
            .stat-item { text-align: center; }
            .stat-value { font-size: 24px; font-weight: bold; color: #2196F3; }
            .log { background: #1e1e1e; color: #00ff00; padding: 15px; border-radius: 4px; height: 300px; overflow-y: auto; font-family: monospace; font-size: 12px; }
            button { background: #2196F3; color: white; border: none; padding: 10px 20px; border-radius: 4px; cursor: pointer; }
            button:hover { background: #1976D2; }
            button:disabled { background: #ccc; cursor: not-allowed; }
        </style>
    </head>
    <body>
        <div class="container">
            <h1>Bridge</h1>
            
            <div class="card">
                <h2>Status</h2>
                <p>MQTT: <span class="status" id="mqttStatus">disconnected</span></p>
                <p>SSE Verbindung: <span class="status" id="sseStatus">disconnected</span></p>
                <button onclick="toggleSSE()" id="sseButton">SSE Verbinden</button>
            </div>
            
            <div class="card">
                <h2>Statistiken</h2>
                <div class="stats">
                    <div class="stat-item">
                        <div class="stat-value" id="scan2dCount">0</div>
                        <div>2D Scans</div>
                    </div>
                    <div class="stat-item">
                        <div class="stat-value" id="pointcloudCount">0</div>
                        <div>3D Punktwolken</div>
                    </div>
                    <div class="stat-item">
                        <div class="stat-value" id="clientCount">0</div>
                        <div>SSE Clients</div>
                    </div>
                    <div class="stat-item">
                        <div class="stat-value" id="statusCount">0</div>
                        <div>Status Updates</div>
                    </div>
                </div>
            </div>
            
            <div class="card">
                <h2>Live Log</h2>
                <div class="log" id="log"></div>
                <button onclick="clearLog()">Log löschen</button>
            </div>
        </div>
        
        <script>
            let eventSource = null;
            let isConnected = false;
            
            function updateStatus() {
                fetch('/api/status')
                    .then(response => response.json())
                    .then(data => {
                        // MQTT Status
                        const mqttStatusElement = document.getElementById('mqttStatus');
                        mqttStatusElement.textContent = data.mqtt_status;
                        mqttStatusElement.className = 'status ' + data.mqtt_status;
                        
                        // Statistiken
                        document.getElementById('scan2dCount').textContent = data.scan_2d_count;
                        document.getElementById('pointcloudCount').textContent = data.pointcloud_count;
                        document.getElementById('clientCount').textContent = data.connected_clients;
                        document.getElementById('statusCount').textContent = data.status_updates;
                    })
                    .catch(error => console.error('Status Update Fehler:', error));
            }
            
            function toggleSSE() {
                if (isConnected) {
                    disconnectSSE();
                } else {
                    connectSSE();
                }
            }
            
            function connectSSE() {
                eventSource = new EventSource('/events');
                
                eventSource.onopen = function(event) {
                    isConnected = true;
                    document.getElementById('sseStatus').textContent = 'connected';
                    document.getElementById('sseStatus').className = 'status connected';
                    document.getElementById('sseButton').textContent = 'SSE Trennen';
                    addLog('SSE Verbindung hergestellt');
                };
                
                eventSource.onmessage = function(event) {
                    const message = JSON.parse(event.data);
                    addLog(`${message.topic}: ${message.data.length} bytes`);
                };
                
                eventSource.onerror = function(event) {
                    addLog('SSE Verbindungsfehler');
                    if (isConnected) {
                        disconnectSSE();
                    }
                };
            }
            
            function disconnectSSE() {
                if (eventSource) {
                    eventSource.close();
                    eventSource = null;
                }
                isConnected = false;
                document.getElementById('sseStatus').textContent = 'disconnected';
                document.getElementById('sseStatus').className = 'status disconnected';
                document.getElementById('sseButton').textContent = 'SSE Verbinden';
                addLog('SSE Verbindung getrennt');
            }
            
            function addLog(message) {
                const log = document.getElementById('log');
                const timestamp = new Date().toLocaleTimeString();
                log.innerHTML += `[${timestamp}] ${message}\\n`;
                log.scrollTop = log.scrollHeight;
            }
            
            function clearLog() {
                document.getElementById('log').innerHTML = '';
            }
            
            // Status alle 2 Sekunden aktualisieren
            setInterval(updateStatus, 2000);
            updateStatus();
        </script>
    </body>
    </html>
    """
    return render_template_string(html)

@app.route('/events')
def events():
    if not bridge:
        return Response("Bridge nicht initialisiert", status=500)
    
    def event_stream():
        client_id = bridge.add_client()
        client_queue = bridge.get_client_queue(client_id)
        
        try:
            while True:
                try:
                    message = client_queue.get(timeout=30)
                    
                    yield f"data: {json.dumps(message)}\n\n"
                    
                except queue.Empty:
                    heartbeat = {
                        "topic": "heartbeat",
                        "data": "ping",
                        "timestamp": time.time()
                    }
                    yield f"data: {json.dumps(heartbeat)}\n\n"
                    
        except GeneratorExit:
            bridge.remove_client(client_id)
        except Exception as e:
            logger.error(f"Fehler im SSE Stream für {client_id}: {e}")
            bridge.remove_client(client_id)
    
    return Response(
        event_stream(),
        mimetype='text/event-stream',
        headers={
            'Cache-Control': 'no-cache',
            'Connection': 'keep-alive',
            'Access-Control-Allow-Origin': '*',
            'Access-Control-Allow-Headers': 'Cache-Control'
        }
    )

@app.route('/api/status')
def api_status():
    if not bridge:
        return jsonify({"error": "Bridge nicht initialisiert"}), 500
    
    return jsonify(bridge.stats)

@app.route('/api/config', methods=['GET', 'POST'])
def api_config():
    global bridge
    
    if request.method == 'GET':
        return jsonify({
            "mqtt_broker": bridge.mqtt_broker if bridge else "localhost",
            "mqtt_port": bridge.mqtt_port if bridge else 1883,
            "mqtt_connected": bridge.mqtt_connected if bridge else False,
            "topics": bridge.topics if bridge else []
        })
    
    elif request.method == 'POST':
        data = request.get_json()
        
        if bridge:
            bridge.disconnect_mqtt()
        
        success = create_bridge(
            mqtt_broker=data.get('mqtt_broker', 'localhost'),
            mqtt_port=data.get('mqtt_port', 1883),
            mqtt_username=data.get('mqtt_username'),
            mqtt_password=data.get('mqtt_password')
        )
        
        return jsonify({"success": success, "message": "Konfiguration aktualisiert"})

if __name__ == '__main__':
    import argparse
    
    load_env()

    BROKER_HOST = os.getenv("MQTT_BROKER_HOST", "")
    BROKER_PORT = read_int_env("MQTT_BROKER_PORT", 1883)
    BROKER_USER = os.getenv("MQTT_BROKER_USERNAME", "")
    BROKER_PASSWORD = os.getenv("MQTT_BROKER_PASSWORD", "")
    
    parser = argparse.ArgumentParser(description='MQTT - SSE Bridge')
    parser.add_argument('--web-port', type=int, default=read_int_env("WEB_PORT", 5000), help='Web Server Port')
    parser.add_argument('--debug', action='store_true', default=read_bool_env("DEBUG", False), help='Debug Modus')
    
    args = parser.parse_args()
    
    if create_bridge(BROKER_HOST, BROKER_PORT, BROKER_USER, BROKER_PASSWORD):
        logger.info("MQTT Bridge erfolgreich gestartet")
    else:
        logger.error("MQTT Verbindung fehlgeschlagen")
    
    logger.info(f"Web Server startet auf Port {args.web_port}")
    try:
        app.run(host='0.0.0.0', port=args.web_port, debug=args.debug, threaded=True)
    except KeyboardInterrupt:
        logger.info("Server wird beendet...")
        if bridge:
            bridge.disconnect_mqtt()
    except Exception as e:
        logger.error(f"Server Fehler: {e}")
        if bridge:
            bridge.disconnect_mqtt()