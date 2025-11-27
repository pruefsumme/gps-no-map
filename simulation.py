import numpy as np
import json
import time
import threading
from datetime import datetime
import paho.mqtt.client as mqtt
import logging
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

def read_float_env(name, default):
    try:
        return float(os.getenv(name, "") or default)
    except ValueError:
        return default

class LidarMqttClient:
    def __init__(self, broker_host="localhost", broker_port=1883, client_id="lidar_simulator", broker_user=None, broker_password=None):
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.client_id = client_id
        self.broker_user = broker_user
        self.broker_password = broker_password

        self.topic_2d_scan = "gpsno/v2/test/lidar/2d"
        self.topic_3d_pointcloud = "gpsno/v2/test/lidar/3d" 
        self.topic_status = "gpsno/v2/test/lidar/status"
        
        self.noise_level = 0.02
        self.max_range = 50.0
        self.scan_frequency = 10.0
        self.pointcloud_frequency = 1.0
        self.uwb_frequency = 1.0
        
        self.is_running = False
        self.mqtt_client = None
        self.scan_thread = None
        self.pointcloud_thread = None
        self.uwb_thread = None
        
        self.moving_obstacles = [
            {"pos": [10, 0], "velocity": [0.5, 0.3], "radius": 1.0},
            {"pos": [-5, 8], "velocity": [-0.2, 0.4], "radius": 0.8},
            {"pos": [0, 15], "velocity": [0.3, -0.6], "radius": 1.2}
        ]

        self.stations = [
            {"id": 1, "mac_address": "00:11:22:33:44:55", "type": "ANCHOR"},
            {"id": 2, "mac_address": "00:11:22:33:44:56", "type": "ANCHOR"},
            {"id": 3, "mac_address": "00:11:22:33:44:57", "type": "ANCHOR"},
            {"id": 4, "mac_address": "00:11:22:33:44:58", "type": "ANCHOR"},
           #{"id": 5, "mac_address": "00:11:22:33:44:59", "type": "TAG"}
        ]

        self.measurements = [
            {"source": "00:11:22:33:44:55", "data": [
                {"value": 20, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:56"},
                {"value": 28.284, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:57"}  # Diagonale
            ]},
            {"source": "00:11:22:33:44:56", "data": [
                {"value": 20, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:57"},
                {"value": 28.284, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:58"}  # Diagonale
            ]},
            {"source": "00:11:22:33:44:57", "data": [
                {"value": 20, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:58"}
            ]},
                {"source": "00:11:22:33:44:58", "data": [
                    {"value": 20, "unit": "METER", "type": "UWB", "target": "00:11:22:33:44:55"}
            ]}
        ]
        
        self.start_time = time.time()
        
    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            logger.info(f"Mit MQTT Broker verbunden: {self.broker_host}:{self.broker_port}")
            self.publish_status("connected")
        else:
            logger.error(f"MQTT Verbindung fehlgeschlagen. Code: {rc}")
    
    def on_disconnect(self, client, userdata, rc):
        logger.info("Von MQTT Broker getrennt")
        self.publish_status("disconnected")
        
    def on_publish(self, client, userdata, mid):
        logger.debug(f"Message {mid} gesendet")
    
    def connect_mqtt(self):
        try:
            self.mqtt_client = mqtt.Client(client_id=self.client_id)
            if self.broker_user and self.broker_password:
                self.mqtt_client = mqtt.Client(client_id=self.client_id)
                self.mqtt_client.username_pw_set(self.broker_user, self.broker_password)
            self.mqtt_client.on_connect = self.on_connect
            self.mqtt_client.on_disconnect = self.on_disconnect
            self.mqtt_client.on_publish = self.on_publish
            
            logger.info(f"Verbinde zu MQTT Broker {self.broker_host}:{self.broker_port}")
            self.mqtt_client.connect(self.broker_host, self.broker_port, 60)
            self.mqtt_client.loop_start()
            
            time.sleep(2)
            return True
            
        except Exception as e:
            logger.error(f"MQTT Verbindung fehlgeschlagen: {e}")
            return False
    
    def disconnect_mqtt(self):
        if self.mqtt_client:
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
    
    def publish_status(self, status):
        status_data = {
            "client_id": self.client_id,
            "status": status,
            "timestamp": time.time(),
            "uptime": time.time() - self.start_time
        }
        
        if self.mqtt_client:
            self.mqtt_client.publish(self.topic_status, json.dumps(status_data))
    
    def update_obstacles(self):
        current_time = time.time() - self.start_time
        
        for obstacle in self.moving_obstacles:
            obstacle["pos"][0] += obstacle["velocity"][0] * (1.0 / self.scan_frequency) * 5
            obstacle["pos"][1] += obstacle["velocity"][1] * (1.0 / self.scan_frequency) * 5
            
            if abs(obstacle["pos"][0]) > 25:
                obstacle["velocity"][0] *= -1
            if abs(obstacle["pos"][1]) > 25:
                obstacle["velocity"][1] *= -1
    
    def generate_2d_scan(self, sensor_pos=(0, 0)):
        angle_min = -np.pi
        angle_max = np.pi
        angle_increment = 0.01
        
        angles = np.arange(angle_min, angle_max, angle_increment)
        ranges = []
        
        static_obstacles = [
            (20, 10, 3),
            (-15, -8, 2),
            (0, 25, 5),
            (-25, 0, 2)
        ]
        
        obstacles = static_obstacles.copy()
        for obs in self.moving_obstacles:
            obstacles.append((obs["pos"][0], obs["pos"][1], obs["radius"]))
        
        for angle in angles:
            dx = np.cos(angle)
            dy = np.sin(angle)
            
            min_distance = self.max_range
            
            for obs_x, obs_y, radius in obstacles:
                rel_x = obs_x - sensor_pos[0]
                rel_y = obs_y - sensor_pos[1]
                
                t = (rel_x * dx + rel_y * dy)
                if t > 0:
                    closest_x = t * dx
                    closest_y = t * dy
                    distance_to_center = np.sqrt((rel_x - closest_x)**2 + (rel_y - closest_y)**2)
                    
                    if distance_to_center <= radius:
                        collision_distance = t - np.sqrt(radius**2 - distance_to_center**2)
                        if collision_distance > 0:
                            min_distance = min(min_distance, collision_distance)
            
            noise = np.random.normal(0, self.noise_level)
            measured_range = min_distance + noise
            ranges.append(max(0.1, measured_range))
        
        return {
            "header": {
                "timestamp": time.time(),
                "frame_id": "lidar_frame",
                "seq": int(time.time() * 1000) % 1000000
            },
            "angle_min": angle_min,
            "angle_max": angle_max,
            "angle_increment": angle_increment,
            "range_min": 0.1,
            "range_max": self.max_range,
            "ranges": ranges,
            "intensities": [np.random.uniform(50, 255) for _ in ranges],
        }
    
    def generate_3d_pointcloud(self, num_points=5000):
        points = []
        intensities = []
        colors = []
        
        current_time = time.time() - self.start_time
        
        for _ in range(num_points):
            if np.random.random() < 0.4:
                x = np.random.uniform(-40, 40)
                y = np.random.uniform(-40, 40)
                z = np.random.uniform(0, 25 + 5 * np.sin(current_time * 0.1))
                intensity = np.random.uniform(120, 255)
                color = [100, 100, 150]
            elif np.random.random() < 0.3:
                angle = current_time * 0.2 + np.random.uniform(0, 2*np.pi)
                r = np.random.uniform(10, 30)
                x = r * np.cos(angle) + np.random.normal(0, 1)
                y = r * np.sin(angle) + np.random.normal(0, 1)
                z = np.random.uniform(0, 3)
                intensity = np.random.uniform(150, 255)
                color = [200, 50, 50]
            elif np.random.random() < 0.4:
                x = np.random.uniform(-50, 50)
                y = np.random.uniform(-50, 50)
                z = np.random.uniform(-0.5, 0.5)
                intensity = np.random.uniform(80, 150)
                color = [80, 80, 80]
            else:
                x = np.random.uniform(-35, 35)
                y = np.random.uniform(-35, 35)
                z = np.random.uniform(0, 12)
                intensity = np.random.uniform(40, 120)
                color = [50, 150, 50] 
            
            noise = np.random.normal(0, self.noise_level, 3)
            points.append([x + noise[0], y + noise[1], z + noise[2]])
            intensities.append(intensity)
            colors.append(color)
        
        return {
            "header": {
                "timestamp": time.time(),
                "frame_id": "lidar_frame",
                "seq": int(time.time() * 100) % 1000000
            },
            "height": 1,
            "width": len(points),
            "fields": ["x", "y", "z", "intensity", "r", "g", "b"],
            "points": points,
            "intensities": intensities,
            "colors": colors,
            "point_count": len(points),
        }
    
    def scan_loop(self):
        logger.info(f"2D Scan Loop gestartet ({self.scan_frequency} Hz)")
        
        while self.is_running:
            try:
                start_time = time.time()
                
                self.update_obstacles()
                
                scan_data = self.generate_2d_scan()
                
                message = json.dumps(scan_data, separators=(',', ':'))
                result = self.mqtt_client.publish(self.topic_2d_scan, message, qos=1)
                
                if result.rc == mqtt.MQTT_ERR_SUCCESS:
                    logger.debug("2D Scan publiziert")
                else:
                    logger.warning(f"2D Scan Publikation fehlgeschlagen: {result.rc}")
                
                elapsed = time.time() - start_time
                sleep_time = max(0, (1.0 / self.scan_frequency) - elapsed)
                time.sleep(sleep_time)
                
            except Exception as e:
                logger.error(f"Fehler im 2D Scan Loop: {e}")
                time.sleep(1)
    
    def pointcloud_loop(self):
        logger.info(f"3D Punktwolken Loop gestartet ({self.pointcloud_frequency} Hz)")
        
        while self.is_running:
            try:
                start_time = time.time()
                
                pointcloud_data = self.generate_3d_pointcloud()
                
                message = json.dumps(pointcloud_data, separators=(',', ':'))
                result = self.mqtt_client.publish(self.topic_3d_pointcloud, message, qos=1)
                
                if result.rc == mqtt.MQTT_ERR_SUCCESS:
                    logger.debug("3D Punktwolke publiziert")
                else:
                    logger.warning(f"3D Punktwolke Publikation fehlgeschlagen: {result.rc}")
                
                elapsed = time.time() - start_time
                sleep_time = max(0, (1.0 / self.pointcloud_frequency) - elapsed)
                time.sleep(sleep_time)
                
            except Exception as e:
                logger.error(f"Fehler im 3D Punktwolken Loop: {e}")
                time.sleep(1)

    def uwb_loop(self):
        logger.info("UWB Loop gestartet (1 Hz)")
        
        while self.is_running:
            try:
                start_time = time.time()

                for s in self.stations:
                    message = json.dumps(s, separators=(',', ':'))
                    topic_id = s["mac_address"].replace(":", "").lower()
                    result = self.mqtt_client.publish(f"gpsno/v2/test/uwb/stations/{topic_id}", message, qos=1)

                    if result.rc == mqtt.MQTT_ERR_SUCCESS:
                        logger.debug("UWB Station publiziert")
                    else:
                        logger.warning(f"UWB Publikation fehlgeschlagen: {result.rc}")

                for m in self.measurements:
                    message = json.dumps(m, separators=(',', ':'))
                    topic_id = m["source"].replace(":", "").lower()
                    result = self.mqtt_client.publish(f"gpsno/v2/test/uwb/measurements/{topic_id}", message, qos=1)

                    if result.rc == mqtt.MQTT_ERR_SUCCESS:
                        logger.debug("UWB Daten publiziert")
                    else:
                        logger.warning(f"UWB Publikation fehlgeschlagen: {result.rc}")

                elapsed = time.time() - start_time
                sleep_time = max(0, 1.0 - elapsed)
                time.sleep(sleep_time)
                
            except Exception as e:
                logger.error(f"Fehler im UWB Loop: {e}")
                time.sleep(1)
    
    def start(self):
        if self.is_running:
            logger.warning("Client läuft bereits!")
            return False
    
        if not self.connect_mqtt():
            return False
        
        self.is_running = True
        
        self.scan_thread = threading.Thread(target=self.scan_loop, daemon=True)
        self.pointcloud_thread = threading.Thread(target=self.pointcloud_loop, daemon=True)
        self.uwb_thread = threading.Thread(target=self.uwb_loop, daemon=True)
        
        self.scan_thread.start()
        self.pointcloud_thread.start()
        self.uwb_thread.start()

        self.publish_status("running")
        logger.info("LiDAR Client gestartet")
        return True
    
    def stop(self):
        if not self.is_running:
            logger.warning("Client läuft nicht!")
            return
        
        logger.info("Stoppe LiDAR Client...")
        self.is_running = False
        
        if self.scan_thread and self.scan_thread.is_alive():
            self.scan_thread.join(timeout=2)
        if self.pointcloud_thread and self.pointcloud_thread.is_alive():
            self.pointcloud_thread.join(timeout=2)
        
        self.disconnect_mqtt()
        logger.info("LiDAR Client gestoppt")

    def set_uwb_frequency(self, frequency):
        self.uwb_frequency = max(0.1, min(10.0, frequency))
        logger.info(f"UWB Frequenz auf {self.uwb_frequency} Hz gesetzt")
    
    def set_scan_frequency(self, frequency):
        self.scan_frequency = max(0.1, min(100.0, frequency))
        logger.info(f"2D Scan Frequenz auf {self.scan_frequency} Hz gesetzt")
    
    def set_pointcloud_frequency(self, frequency):
        self.pointcloud_frequency = max(0.01, min(10.0, frequency))
        logger.info(f"3D Punktwolken Frequenz auf {self.pointcloud_frequency} Hz gesetzt")

if __name__ == "__main__":
    import signal
    import sys
    
    load_env()

    BROKER_HOST = os.getenv("MQTT_BROKER_HOST", "")
    BROKER_PORT = read_int_env("MQTT_BROKER_PORT", 1883)
    BROKER_USER = os.getenv("MQTT_BROKER_USERNAME", "")
    BROKER_PASSWORD = os.getenv("MQTT_BROKER_PASSWORD", "")
    CLIENT_ID = os.getenv("MQTT_CLIENT_ID", "liadar-simulator")
    SCAN_FREQUENCY = read_float_env("SCAN_FREQUENCY", 10.0)
    POINTCLOUD_FREQUENCY = read_float_env("POINTCLOUD_FREQUENCY", 1.0)
    UWB_FREQUENCY = read_float_env("UWB_FREQUENCY", 1.0)
    
    lidar_client = LidarMqttClient(
        broker_host=BROKER_HOST,
        broker_port=BROKER_PORT,
        broker_user=BROKER_USER,
        broker_password=BROKER_PASSWORD,
        client_id=CLIENT_ID
    )
    
    def signal_handler(sig, frame):
        print("\nStoppe LiDAR Client...")
        lidar_client.stop()
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    lidar_client.set_scan_frequency(SCAN_FREQUENCY)
    lidar_client.set_pointcloud_frequency(POINTCLOUD_FREQUENCY)
    lidar_client.set_uwb_frequency(UWB_FREQUENCY)
    
    if lidar_client.start():      
        try:
            while True:
                time.sleep(30)
                lidar_client.publish_status("running")
                
        except KeyboardInterrupt:
            pass
    else:
        print("LiDAR Client konnte nicht gestartet werden!")
        sys.exit(1)