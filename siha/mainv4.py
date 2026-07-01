import sys
from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from PyQt5.QtWebEngineWidgets import QWebEngineView
from datetime import datetime
import math
import json
import threading
import time
import cv2
import numpy as np
import os

# Haberleşme modülünü import et
from transmit import SavasanIHAClient, TelemetriPaketi

# MAVLink import
try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    MAVLINK_AVAILABLE = False
    print("WARNING: pymavlink modülü bulunamadı. MAVLink desteği devre dışı.")
    print("Yüklemek için: pip install pymavlink")

# YOLO import
try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False
    print("WARNING: ultralytics modülü bulunamadı. YOLO desteği devre dışı.")
    print("Yüklemek için: pip install ultralytics")

class MapWidget(QWebEngineView):
    """OpenStreetMap tabanlı harita widget'ı"""
    
    def __init__(self):
        super().__init__()
        self.current_lat = 41.508775
        self.current_lon = 36.118335
        self.current_heading = 0
        self.waypoints = []
        self.home_position = None
        self.geofence = []
        
        self.init_map()
    
    def init_map(self):
        """Haritayı başlat"""
        html_content = """
<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8">
    <title>BÜRKÜT-VTOL Harita</title>
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
    <style>
        body { margin: 0; padding: 0; }
        #map { width: 100%; height: 100vh; }
        .drone-icon {
            width: 40px;
            height: 40px;
            background: transparent;
        }
        .info-panel {
            position: absolute;
            top: 10px;
            right: 10px;
            background: rgba(255, 255, 255, 0.9);
            padding: 10px;
            border-radius: 5px;
            font-family: Arial;
            font-size: 12px;
            z-index: 1000;
            box-shadow: 0 2px 5px rgba(0,0,0,0.3);
        }
        .waypoint-label {
            background: white;
            padding: 2px 5px;
            border-radius: 3px;
            font-size: 10px;
            font-weight: bold;
        }
    </style>
</head>
<body>
    <div id="map"></div>
    <div class="info-panel" id="infoPanel">
        <b>📍 Konum Bilgisi</b><br>
        Enlem: <span id="lat">--</span><br>
        Boylam: <span id="lon">--</span><br>
        İrtifa: <span id="alt">--</span>m<br>
        Hız: <span id="speed">--</span>m/s
    </div>
    
    <script>
        // Harita başlat
        var map = L.map('map').setView([41.508775, 36.118335], 16);
        
        // OpenStreetMap tile layer
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
            attribution: '© OpenStreetMap contributors',
            maxZoom: 19
        }).addTo(map);
        
        // Google Satellite layer (alternatif)
        var satelliteLayer = L.tileLayer('https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}', {
            attribution: '© Google',
            maxZoom: 20
        });
        
        // Layer control
        var baseMaps = {
            "OpenStreetMap": L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png'),
            "Uydu": satelliteLayer
        };
        L.control.layers(baseMaps).addTo(map);
        
        // Drone ikonu (SVG)
        var droneIcon = L.divIcon({
            className: 'drone-icon',
            html: '<svg width="40" height="40" viewBox="0 0 40 40" style="transform: rotate(0deg);">' +
                  '<g id="drone">' +
                  '<circle cx="20" cy="20" r="8" fill="#FF0000" stroke="white" stroke-width="2"/>' +
                  '<line x1="20" y1="12" x2="20" y2="5" stroke="white" stroke-width="3"/>' +
                  '<polygon points="20,5 17,10 23,10" fill="white"/>' +
                  '<text x="20" y="25" text-anchor="middle" fill="white" font-size="10" font-weight="bold">✈</text>' +
                  '</g></svg>',
            iconSize: [40, 40],
            iconAnchor: [20, 20]
        });
        
        // Drone marker
        var droneMarker = L.marker([41.508775, 36.118335], {icon: droneIcon}).addTo(map);
        droneMarker.bindPopup("<b>BÜRKÜT-VTOL</b><br>Konumda bekliyor...");
        
        // Yol çizgisi (drone'un gittiği yol)
        var pathLine = L.polyline([], {
            color: '#FF0000',
            weight: 3,
            opacity: 0.7,
            smoothFactor: 1
        }).addTo(map);
        
        var pathCoords = [];
        
        // Home marker
        var homeMarker = null;
        
        // Waypoint markers
        var waypointMarkers = [];
        
        // Geofence
        var geofencePolygon = null;
        
        // Ölçek ekle
        L.control.scale({imperial: false}).addTo(map);
        
        // Koordinat gösterimi
        map.on('mousemove', function(e) {
            document.getElementById('lat').textContent = e.latlng.lat.toFixed(6);
            document.getElementById('lon').textContent = e.latlng.lng.toFixed(6);
        });
        
        // Python'dan çağrılacak fonksiyonlar
        function updateDronePosition(lat, lon, heading, alt, speed) {
            var newPos = [lat, lon];
            droneMarker.setLatLng(newPos);
            
            // Heading'e göre drone ikonunu döndür
            var iconHtml = '<svg width="40" height="40" viewBox="0 0 40 40" style="transform: rotate(' + heading + 'deg);">' +
                          '<g id="drone">' +
                          '<circle cx="20" cy="20" r="8" fill="#FF0000" stroke="white" stroke-width="2"/>' +
                          '<line x1="20" y1="12" x2="20" y2="5" stroke="white" stroke-width="3"/>' +
                          '<polygon points="20,5 17,10 23,10" fill="white"/>' +
                          '<text x="20" y="25" text-anchor="middle" fill="white" font-size="10" font-weight="bold">✈</text>' +
                          '</g></svg>';
            
            droneMarker.setIcon(L.divIcon({
                className: 'drone-icon',
                html: iconHtml,
                iconSize: [40, 40],
                iconAnchor: [20, 20]
            }));
            
            // Yol çizgisine ekle
            pathCoords.push(newPos);
            if (pathCoords.length > 100) {
                pathCoords.shift(); // Son 100 noktayı tut
            }
            pathLine.setLatLngs(pathCoords);
            
            // Popup güncelle
            droneMarker.setPopupContent(
                "<b>BÜRKÜT-VTOL</b><br>" +
                "Konum: " + lat.toFixed(6) + ", " + lon.toFixed(6) + "<br>" +
                "İrtifa: " + alt.toFixed(1) + "m<br>" +
                "Hız: " + speed.toFixed(1) + "m/s<br>" +
                "Yönelme: " + heading.toFixed(0) + "°"
            );
            
            // Info panel güncelle
            document.getElementById('lat').textContent = lat.toFixed(6);
            document.getElementById('lon').textContent = lon.toFixed(6);
            document.getElementById('alt').textContent = alt.toFixed(1);
            document.getElementById('speed').textContent = speed.toFixed(1);
        }
        
        function centerOnDrone() {
            map.setView(droneMarker.getLatLng(), map.getZoom());
        }
        
        function setHomePosition(lat, lon) {
            if (homeMarker) {
                map.removeLayer(homeMarker);
            }
            
            var homeIcon = L.divIcon({
                className: 'home-icon',
                html: '<div style="font-size: 30px;">🏠</div>',
                iconSize: [30, 30],
                iconAnchor: [15, 15]
            });
            
            homeMarker = L.marker([lat, lon], {icon: homeIcon}).addTo(map);
            homeMarker.bindPopup("<b>Home Position</b><br>Kalkış Noktası");
        }
        
        function addWaypoint(lat, lon, alt, index) {
            var waypointIcon = L.divIcon({
                className: 'waypoint-icon',
                html: '<div style="background: blue; color: white; border-radius: 50%; width: 25px; height: 25px; ' +
                      'text-align: center; line-height: 25px; font-weight: bold; border: 2px solid white;">' + 
                      (index + 1) + '</div>',
                iconSize: [25, 25],
                iconAnchor: [12, 12]
            });
            
            var marker = L.marker([lat, lon], {icon: waypointIcon}).addTo(map);
            marker.bindPopup("<b>Waypoint " + (index + 1) + "</b><br>" +
                           "Lat: " + lat.toFixed(6) + "<br>" +
                           "Lon: " + lon.toFixed(6) + "<br>" +
                           "Alt: " + alt + "m");
            
            waypointMarkers.push(marker);
        }
        
        function clearWaypoints() {
            waypointMarkers.forEach(function(marker) {
                map.removeLayer(marker);
            });
            waypointMarkers = [];
        }
        
        function setGeofence(coords) {
            if (geofencePolygon) {
                map.removeLayer(geofencePolygon);
            }
            
            if (coords && coords.length > 0) {
                geofencePolygon = L.polygon(coords, {
                    color: 'red',
                    fillColor: '#f03',
                    fillOpacity: 0.2,
                    weight: 2,
                    dashArray: '10, 5'
                }).addTo(map);
                
                geofencePolygon.bindPopup("<b>Geofence</b><br>Uçuş Sınırı");
            }
        }
        
        function clearPath() {
            pathCoords = [];
            pathLine.setLatLngs(pathCoords);
        }
        
        function setMapType(type) {
            if (type === 'satellite') {
                map.removeLayer(baseMaps["OpenStreetMap"]);
                satelliteLayer.addTo(map);
            } else {
                map.removeLayer(satelliteLayer);
                baseMaps["OpenStreetMap"].addTo(map);
            }
        }
        
        function zoomIn() {
            map.zoomIn();
        }
        
        function zoomOut() {
            map.zoomOut();
        }
        
        // Harita tıklama olayı
        map.on('click', function(e) {
            console.log("Clicked: " + e.latlng.lat + ", " + e.latlng.lng);
        });
    </script>
</body>
</html>
        """
        
        # HTML dosyasını kaydet ve yükle
        temp_path = os.path.join(os.path.dirname(__file__), 'temp_map.html')
        with open(temp_path, 'w', encoding='utf-8') as f:
            f.write(html_content)
        
        self.setUrl(QUrl.fromLocalFile(temp_path))
    
    def update_position(self, lat, lon, heading, alt, speed):
        """Drone pozisyonunu güncelle"""
        self.current_lat = lat
        self.current_lon = lon
        self.current_heading = heading
        
        js_code = f"updateDronePosition({lat}, {lon}, {heading}, {alt}, {speed});"
        self.page().runJavaScript(js_code)
    
    def center_on_drone(self):
        """Haritayı drone üzerine ortala"""
        self.page().runJavaScript("centerOnDrone();")
    
    def set_home_position(self, lat, lon):
        """Home pozisyonunu ayarla"""
        self.home_position = (lat, lon)
        js_code = f"setHomePosition({lat}, {lon});"
        self.page().runJavaScript(js_code)
    
    def add_waypoint(self, lat, lon, alt):
        """Waypoint ekle"""
        index = len(self.waypoints)
        self.waypoints.append((lat, lon, alt))
        js_code = f"addWaypoint({lat}, {lon}, {alt}, {index});"
        self.page().runJavaScript(js_code)
    
    def clear_waypoints(self):
        """Tüm waypoint'leri temizle"""
        self.waypoints = []
        self.page().runJavaScript("clearWaypoints();")
    
    def set_geofence(self, coordinates):
        """Geofence (uçuş sınırı) çiz"""
        self.geofence = coordinates
        coords_str = json.dumps(coordinates)
        js_code = f"setGeofence({coords_str});"
        self.page().runJavaScript(js_code)
    
    def clear_path(self):
        """Yol çizgisini temizle"""
        self.page().runJavaScript("clearPath();")
    
    def set_map_type(self, map_type):
        """Harita tipini değiştir (street/satellite)"""
        js_code = f"setMapType('{map_type}');"
        self.page().runJavaScript(js_code)
    
    def zoom_in(self):
        """Yakınlaştır"""
        self.page().runJavaScript("zoomIn();")
    
    def zoom_out(self):
        """Uzaklaştır"""
        self.page().runJavaScript("zoomOut();")

class YOLODetector(QObject):
    """YOLO tabanlı nesne algılama ve takip sistemi"""
    
    detection_signal = pyqtSignal(np.ndarray, list)
    target_locked = pyqtSignal(dict)
    target_lost = pyqtSignal()
    fps_update = pyqtSignal(float)
    
    def __init__(self):
        super().__init__()
        self.model = None
        self.camera = None
        self.running = False
        self.thread = None
        
        self.locked_target = None
        self.target_history = []
        self.max_history = 10
        self.lost_frame_count = 0
        self.max_lost_frames = 15
        
        self.camera_index = 0
        self.frame_width = 640
        self.frame_height = 480
        
        self.fps = 0
        self.frame_count = 0
        self.start_time = time.time()
        
        self.confidence_threshold = 0.5
        self.iou_threshold = 0.45
        self.target_classes = ['person', 'car', 'truck', 'bus', 'motorcycle', 'bicycle']
        
    def load_model(self, model_path='yolov8n.pt'):
        if not YOLO_AVAILABLE:
            return False
        
        try:
            self.model = YOLO(model_path)
            return True
        except Exception as e:
            print(f"Model yükleme hatası: {e}")
            return False
    
    def start_camera(self, camera_index=0):
        try:
            self.camera_index = camera_index
            self.camera = cv2.VideoCapture(camera_index)
            
            if not self.camera.isOpened():
                return False
            
            self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
            self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
            self.camera.set(cv2.CAP_PROP_FPS, 30)
            
            return True
        except Exception as e:
            print(f"Kamera başlatma hatası: {e}")
            return False
    
    def start_detection(self):
        if not self.model or not self.camera:
            return False
        
        self.running = True
        self.thread = threading.Thread(target=self._detection_loop, daemon=True)
        self.thread.start()
        return True
    
    def stop_detection(self):
        self.running = False
        if self.camera:
            self.camera.release()
        self.locked_target = None
    
    def _detection_loop(self):
        while self.running:
            ret, frame = self.camera.read()
            if not ret:
                time.sleep(0.01)
                continue
            
            results = self.model(frame, conf=self.confidence_threshold, iou=self.iou_threshold, verbose=False)
            
            detections = []
            for result in results:
                boxes = result.boxes
                for box in boxes:
                    class_id = int(box.cls[0])
                    class_name = self.model.names[class_id]
                    
                    if class_name in self.target_classes:
                        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                        confidence = float(box.conf[0])
                        
                        detection = {
                            'class': class_name,
                            'confidence': confidence,
                            'bbox': [int(x1), int(y1), int(x2), int(y2)],
                            'center': [int((x1 + x2) / 2), int((y1 + y2) / 2)],
                            'width': int(x2 - x1),
                            'height': int(y2 - y1)
                        }
                        detections.append(detection)
            
            self._track_target(detections)
            annotated_frame = self._draw_detections(frame.copy(), detections)
            
            self.detection_signal.emit(annotated_frame, detections)
            
            self.frame_count += 1
            if self.frame_count % 30 == 0:
                elapsed = time.time() - self.start_time
                self.fps = self.frame_count / elapsed
                self.fps_update.emit(self.fps)
    
    def _track_target(self, detections):
        if not detections:
            if self.locked_target:
                self.lost_frame_count += 1
                if self.lost_frame_count > self.max_lost_frames:
                    self.locked_target = None
                    self.target_history.clear()
                    self.target_lost.emit()
            return
        
        if self.locked_target is None:
            best_detection = max(detections, key=lambda x: x['confidence'])
            self.locked_target = best_detection
            self.target_history = [best_detection]
            self.lost_frame_count = 0
            self.target_locked.emit(best_detection)
        else:
            locked_center = self.locked_target['center']
            
            min_distance = float('inf')
            best_match = None
            
            for detection in detections:
                detection_center = detection['center']
                distance = math.sqrt(
                    (locked_center[0] - detection_center[0])**2 + 
                    (locked_center[1] - detection_center[1])**2
                )
                
                size_diff = abs(self.locked_target['width'] - detection['width']) + \
                           abs(self.locked_target['height'] - detection['height'])
                
                score = distance + size_diff * 0.5
                
                if score < min_distance and distance < 150:
                    min_distance = score
                    best_match = detection
            
            if best_match:
                self.locked_target = best_match
                self.target_history.append(best_match)
                if len(self.target_history) > self.max_history:
                    self.target_history.pop(0)
                self.lost_frame_count = 0
                self.target_locked.emit(best_match)
            else:
                self.lost_frame_count += 1
                if self.lost_frame_count > self.max_lost_frames:
                    self.locked_target = None
                    self.target_history.clear()
                    self.target_lost.emit()
    
    def _draw_detections(self, frame, detections):
        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 0, 0), 2)
            
            label = f"{det['class']}: {det['confidence']:.2f}"
            cv2.putText(frame, label, (x1, y1 - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
        
        if self.locked_target:
            x1, y1, x2, y2 = self.locked_target['bbox']
            
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 3)
            
            cx, cy = self.locked_target['center']
            cv2.drawMarker(frame, (cx, cy), (0, 255, 0), 
                          cv2.MARKER_CROSS, 20, 2)
            
            label = f"LOCKED: {self.locked_target['class']}"
            cv2.putText(frame, label, (x1, y1 - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            for i in range(1, len(self.target_history)):
                pt1 = tuple(self.target_history[i-1]['center'])
                pt2 = tuple(self.target_history[i]['center'])
                cv2.line(frame, pt1, pt2, (0, 255, 255), 2)
        
        cv2.putText(frame, f"FPS: {self.fps:.1f}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        
        status = "LOCKED" if self.locked_target else "SEARCHING"
        color = (0, 255, 0) if self.locked_target else (0, 0, 255)
        cv2.putText(frame, f"Status: {status}", (10, 60), 
                   cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
        
        return frame
    
    def get_locked_target_info(self):
        if not self.locked_target:
            return None
        
        return {
            'center_x': self.locked_target['center'][0],
            'center_y': self.locked_target['center'][1],
            'width': self.locked_target['width'],
            'height': self.locked_target['height'],
            'class': self.locked_target['class'],
            'confidence': self.locked_target['confidence']
        }

class VideoWidget(QLabel):
    clicked = pyqtSignal(int, int)
    
    def __init__(self):
        super().__init__()
        self.setScaledContents(True)
        self.setMinimumSize(640, 480)
        
    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            x = event.x()
            y = event.y()
            self.clicked.emit(x, y)

class MAVLinkConnection(QObject):
    telemetry_received = pyqtSignal(dict)
    connection_status = pyqtSignal(bool, str)
    heartbeat_received = pyqtSignal()
    
    def __init__(self):
        super().__init__()
        self.connection = None
        self.connected = False
        self.running = False
        self.thread = None
        
        self.last_data = {
            'lat': 0,
            'lon': 0,
            'alt': 0,
            'heading': 0,
            'groundspeed': 0,
            'battery_voltage': 0,
            'battery_remaining': 100,
            'roll': 0,
            'pitch': 0,
            'yaw': 0,
            'armed': False,
            'mode': 'UNKNOWN'
        }
        
    def connect(self, connection_string):
        if not MAVLINK_AVAILABLE:
            self.connection_status.emit(False, "pymavlink modülü yüklü değil")
            return False
        
        try:
            self.connection = mavutil.mavlink_connection(connection_string)
            self.connection_status.emit(False, "Heartbeat bekleniyor...")
            msg = self.connection.wait_heartbeat(timeout=5)
            
            if msg:
                self.connected = True
                self.running = True
                
                self.thread = threading.Thread(target=self._read_loop, daemon=True)
                self.thread.start()
                
                self.connection_status.emit(True, f"Bağlandı: SysID={msg.get_srcSystem()}, CompID={msg.get_srcComponent()}")
                return True
            else:
                self.connection_status.emit(False, "Heartbeat alınamadı")
                return False
                
        except Exception as e:
            self.connection_status.emit(False, f"Bağlantı hatası: {str(e)}")
            return False
    
    def disconnect(self):
        self.running = False
        self.connected = False
        if self.connection:
            self.connection.close()
        self.connection_status.emit(False, "Bağlantı kesildi")
    
    def _read_loop(self):
        while self.running:
            try:
                msg = self.connection.recv_match(blocking=True, timeout=1)
                if msg:
                    self._process_message(msg)
            except Exception as e:
                print(f"MAVLink okuma hatası: {e}")
                time.sleep(0.1)
    
    def _process_message(self, msg):
        msg_type = msg.get_type()
        
        if msg_type == 'HEARTBEAT':
            self.heartbeat_received.emit()
            self.last_data['armed'] = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            self.last_data['mode'] = mavutil.mode_string_v10(msg)
        
        elif msg_type == 'GLOBAL_POSITION_INT':
            self.last_data['lat'] = msg.lat / 1e7
            self.last_data['lon'] = msg.lon / 1e7
            self.last_data['alt'] = msg.relative_alt / 1000.0
            self.last_data['heading'] = msg.hdg / 100.0
            self.last_data['groundspeed'] = math.sqrt(msg.vx**2 + msg.vy**2) / 100.0
            
        elif msg_type == 'ATTITUDE':
            self.last_data['roll'] = math.degrees(msg.roll)
            self.last_data['pitch'] = math.degrees(msg.pitch)
            self.last_data['yaw'] = math.degrees(msg.yaw)
        
        elif msg_type == 'SYS_STATUS':
            self.last_data['battery_voltage'] = msg.voltage_battery / 1000.0
            self.last_data['battery_remaining'] = msg.battery_remaining
        
        self.telemetry_received.emit(self.last_data.copy())
    
    def arm(self):
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def disarm(self):
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def set_mode(self, mode_name):
        if not self.connected:
            return False
        
        mode_id = self.connection.mode_mapping().get(mode_name.upper())
        if mode_id is None:
            return False
        
        self.connection.mav.set_mode_send(
            self.connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )
        return True
    
    def takeoff(self, altitude):
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, altitude
        )
        return True
    
    def goto_position(self, lat, lon, alt):
        if not self.connected:
            return False
        
        self.connection.mav.mission_item_send(
            self.connection.target_system,
            self.connection.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, 0, 0, 0, 0, 0,
            lat, lon, alt
        )
        return True
    
    def land(self):
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def return_to_launch(self):
        return self.set_mode('RTL')
    
    def get_available_modes(self):
        if not self.connected or not self.connection:
            return []
        
        mode_mapping = self.connection.mode_mapping()
        return list(mode_mapping.keys())

class AnalogGauge(QWidget):
    def __init__(self, title="", min_val=0, max_val=100, parent=None):
        super().__init__(parent)
        self.title = title
        self.min_val = min_val
        self.max_val = max_val
        self.value = 0
        self.setMinimumSize(150, 150)
        
    def setValue(self, value):
        self.value = max(self.min_val, min(self.max_val, value))
        self.update()
        
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        width = self.width()
        height = self.height()
        side = min(width, height)
        
        painter.translate(width / 2, height / 2)
        painter.scale(side / 200.0, side / 200.0)
        
        painter.setPen(QPen(QColor(60, 70, 80), 2))
        painter.setBrush(QBrush(QColor(40, 50, 60)))
        painter.drawEllipse(-80, -80, 160, 160)
        
        painter.setPen(QPen(QColor(200, 200, 200), 2))
        for i in range(0, 240, 20):
            painter.save()
            painter.rotate(-120 + i)
            if i % 40 == 0:
                painter.drawLine(0, -70, 0, -60)
            else:
                painter.drawLine(0, -70, 0, -65)
            painter.restore()
        
        font = QFont('Arial', 8, QFont.Bold)
        painter.setFont(font)
        painter.setPen(QColor(220, 220, 220))
        for i in range(0, 13):
            angle = -120 + i * 20
            val = self.min_val + (self.max_val - self.min_val) * i / 12
            rad = angle * math.pi / 180
            x = 55 * math.sin(rad)
            y = -55 * math.cos(rad)
            painter.drawText(int(x - 10), int(y + 5), str(int(val)))
        
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor(220, 50, 50)))
        
        angle = -120 + (self.value - self.min_val) / (self.max_val - self.min_val) * 240
        painter.save()
        painter.rotate(angle)
        
        needle = QPolygon([
            QPoint(0, -60),
            QPoint(-4, 0),
            QPoint(0, 10),
            QPoint(4, 0)
        ])
        painter.drawPolygon(needle)
        painter.restore()
        
        painter.setBrush(QBrush(QColor(100, 100, 100)))
        painter.drawEllipse(-8, -8, 16, 16)

class Gyroscope(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.pitch = 0
        self.roll = 0
        self.yaw = 0
        self.setMinimumSize(150, 150)
        
    def setAngles(self, pitch, roll, yaw):
        self.pitch = pitch
        self.roll = roll
        self.yaw = yaw
        self.update()
        
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        width = self.width()
        height = self.height()
        side = min(width, height)
        
        painter.translate(width / 2, height / 2)
        painter.scale(side / 200.0, side / 200.0)
        
        painter.setPen(QPen(QColor(30, 30, 40), 2))
        painter.setBrush(QBrush(QColor(20, 25, 35)))
        painter.drawEllipse(-85, -85, 170, 170)
        
        painter.setPen(QPen(QColor(100, 150, 200), 3))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(-80, -80, 160, 160)
        
        painter.save()
        painter.rotate(self.roll)
        
        sky_rect = QRectF(-80, -80 - self.pitch * 0.5, 160, 80 + self.pitch * 0.5)
        sky_gradient = QLinearGradient(0, -80, 0, 0)
        sky_gradient.setColorAt(0, QColor(50, 100, 200))
        sky_gradient.setColorAt(1, QColor(100, 150, 255))
        
        painter.setBrush(QBrush(sky_gradient))
        painter.setPen(Qt.NoPen)
        painter.drawRect(sky_rect)
        
        ground_rect = QRectF(-80, -self.pitch * 0.5, 160, 80 + self.pitch * 0.5)
        ground_gradient = QLinearGradient(0, 0, 0, 80)
        ground_gradient.setColorAt(0, QColor(139, 90, 43))
        ground_gradient.setColorAt(1, QColor(101, 67, 33))
        
        painter.setBrush(QBrush(ground_gradient))
        painter.setPen(Qt.NoPen)
        painter.drawRect(ground_rect)
        
        painter.setPen(QPen(QColor(255, 255, 255), 2))
        painter.drawLine(-80, int(-self.pitch * 0.5), 80, int(-self.pitch * 0.5))
        
        painter.setPen(QPen(QColor(255, 255, 255), 1))
        painter.setFont(QFont('Arial', 6))
        
        for i in range(-4, 5):
            if i == 0:
                continue
            y = int(-self.pitch * 0.5 + i * 15)
            if -75 < y < 75:
                if i % 2 == 0:
                    painter.drawLine(-30, y, 30, y)
                    painter.drawText(-50, y + 3, f"{-i*10}°")
                else:
                    painter.drawLine(-15, y, 15, y)
        
        painter.restore()
        
        painter.setPen(QPen(QColor(255, 200, 0), 3))
        painter.setBrush(Qt.NoBrush)
        
        painter.drawLine(-40, 0, -10, 0)
        painter.drawLine(10, 0, 40, 0)
        painter.drawEllipse(-8, -8, 16, 16)
        painter.drawLine(0, 0, 0, -5)
        
        painter.save()
        painter.setPen(QPen(QColor(255, 100, 100), 2))
        
        for angle in [-60, -30, 0, 30, 60]:
            painter.save()
            painter.rotate(angle)
            if angle == 0:
                painter.drawLine(0, -75, 0, -85)
                triangle = QPolygon([
                    QPoint(0, -85),
                    QPoint(-5, -75),
                    QPoint(5, -75)
                ])
                painter.setBrush(QBrush(QColor(255, 100, 100)))
                painter.drawPolygon(triangle)
            else:
                painter.drawLine(0, -75, 0, -80)
            painter.restore()
        
        painter.rotate(self.roll)
        painter.setPen(QPen(QColor(255, 200, 0), 2))
        painter.drawLine(0, -70, 0, -75)
        triangle = QPolygon([
            QPoint(0, -70),
            QPoint(-4, -78),
            QPoint(4, -78)
        ])
        painter.setBrush(QBrush(QColor(255, 200, 0)))
        painter.drawPolygon(triangle)
        
        painter.restore()
        
        painter.save()
        painter.setPen(QPen(QColor(100, 255, 100), 2))
        painter.setFont(QFont('Arial', 8, QFont.Bold))
        
        painter.drawArc(-70, 50, 140, 60, 0, 180 * 16)
        
        directions = [
            (0, 'N'), (90, 'E'), (180, 'S'), (270, 'W')
        ]
        
        for angle, text in directions:
            relative_angle = (angle - self.yaw) % 360
            if -90 <= relative_angle <= 90 or relative_angle > 270:
                display_angle = relative_angle if relative_angle <= 180 else relative_angle - 360
                
                if -90 <= display_angle <= 90:
                    rad = math.radians(display_angle)
                    x = int(60 * math.sin(rad))
                    y = int(80 - 60 * math.cos(rad))
                    
                    if text == 'N':
                        painter.setPen(QPen(QColor(255, 100, 100), 2))
                        painter.setFont(QFont('Arial', 10, QFont.Bold))
                    else:
                        painter.setPen(QPen(QColor(100, 255, 100), 2))
                        painter.setFont(QFont('Arial', 8))
                    
                    painter.drawText(x - 5, y, text)
        
        painter.setPen(QPen(QColor(255, 200, 0), 3))
        painter.setBrush(QBrush(QColor(255, 200, 0)))
        arrow = QPolygon([
            QPoint(0, 75),
            QPoint(-5, 85),
            QPoint(5, 85)
        ])
        painter.drawPolygon(arrow)
        
        painter.restore()
        
        painter.setPen(QColor(200, 200, 200))
        painter.setFont(QFont('Arial', 7))
        painter.drawText(-85, -90, f"P: {self.pitch:.1f}°")
        painter.drawText(-85, -75, f"R: {self.roll:.1f}°")
        painter.drawText(-85, -60, f"Y: {self.yaw:.1f}°")

class LogWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()
        
    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet("""
            QTextEdit {
                background-color: #1e1e1e;
                color: #d4d4d4;
                font-family: 'Consolas', 'Courier New', monospace;
                font-size: 11px;
                border: 1px solid #3e3e3e;
            }
        """)
        layout.addWidget(self.log_text)
        
        controls = QWidget()
        controls_layout = QHBoxLayout(controls)
        controls_layout.setContentsMargins(0, 5, 0, 0)
        
        self.auto_scroll_check = QCheckBox("Otomatik Kaydır")
        self.auto_scroll_check.setChecked(True)
        controls_layout.addWidget(self.auto_scroll_check)
        
        clear_btn = QPushButton("Temizle")
        clear_btn.clicked.connect(self.clear_logs)
        clear_btn.setFixedWidth(80)
        controls_layout.addWidget(clear_btn)
        
        export_btn = QPushButton("Dışa Aktar")
        export_btn.clicked.connect(self.export_logs)
        export_btn.setFixedWidth(80)
        controls_layout.addWidget(export_btn)
        
        controls_layout.addStretch()
        
        layout.addWidget(controls)
        
    def add_log(self, message, level="INFO"):
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        colors = {
            "INFO": "#4ec9b0",
            "SUCCESS": "#4caf50",
            "WARNING": "#ff9800",
            "ERROR": "#f44336",
            "DEBUG": "#9cdcfe",
            "TELEMETRY": "#ce9178",
            "MAVLINK": "#ce78ce",
            "YOLO": "#ffd700"
        }
        
        color = colors.get(level, "#d4d4d4")
        
        formatted_message = f'<span style="color: #808080;">[{timestamp}]</span> '
        formatted_message += f'<span style="color: {color}; font-weight: bold;">[{level}]</span> '
        formatted_message += f'<span style="color: #d4d4d4;">{message}</span>'
        
        self.log_text.append(formatted_message)
        
        if self.auto_scroll_check.isChecked():
            scrollbar = self.log_text.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
    
    def add_telemetry_log(self, data):
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        log_html = f'<div style="background-color: #2d2d2d; padding: 5px; margin: 3px 0; border-left: 3px solid #ce9178;">'
        log_html += f'<span style="color: #808080;">[{timestamp}]</span> '
        log_html += f'<span style="color: #ce9178; font-weight: bold;">[TELEMETRY]</span><br>'
        log_html += f'<span style="color: #9cdcfe;">├─ Konum:</span> <span style="color: #b5cea8;">{data["iha_enlem"]:.6f}</span>, '
        log_html += f'<span style="color: #b5cea8;">{data["iha_boylam"]:.6f}</span><br>'
        log_html += f'<span style="color: #9cdcfe;">├─ İrtifa:</span> <span style="color: #b5cea8;">{data["iha_irtifa"]:.1f}m</span> | '
        log_html += f'<span style="color: #9cdcfe;">Hız:</span> <span style="color: #b5cea8;">{data["iha_hiz"]:.1f}m/s</span><br>'
        log_html += f'<span style="color: #9cdcfe;">├─ Yönelme:</span> <span style="color: #b5cea8;">{data["iha_yonelme"]}°</span> | '
        log_html += f'<span style="color: #9cdcfe;">Batarya:</span> <span style="color: #b5cea8;">{data["iha_batarya"]}%</span><br>'
        
        if data["iha_kilitlenme"]:
            log_html += f'<span style="color: #9cdcfe;">└─ 🎯 Hedef:</span> '
            log_html += f'<span style="color: #f44336;">X:{data["hedef_merkez_x"]} Y:{data["hedef_merkez_y"]} </span>'
            log_html += f'<span style="color: #ff9800;">W:{data["hedef_genislik"]} H:{data["hedef_yukseklik"]}</span>'
        else:
            log_html += f'<span style="color: #9cdcfe;">└─ Otonom:</span> '
            log_html += f'<span style="color: {"#4caf50" if data["iha_otonom"] else "#f44336"}">'
            log_html += f'{"Aktif" if data["iha_otonom"] else "Pasif"}</span>'
        
        log_html += '</div>'
        
        self.log_text.append(log_html)
        
        if self.auto_scroll_check.isChecked():
            scrollbar = self.log_text.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
    
    def add_response_log(self, response_data):
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        log_html = f'<div style="background-color: #1a3a1a; padding: 5px; margin: 3px 0; border-left: 3px solid #4caf50;">'
        log_html += f'<span style="color: #808080;">[{timestamp}]</span> '
        log_html += f'<span style="color: #4caf50; font-weight: bold;">[RESPONSE]</span><br>'
        
        if 'sunucusaati' in response_data:
            st = response_data['sunucusaati']
            log_html += f'<span style="color: #9cdcfe;">├─ Sunucu Saati:</span> '
            log_html += f'<span style="color: #b5cea8;">{st["saat"]:02d}:{st["dakika"]:02d}:{st["saniye"]:02d}.{st["milisaniye"]:03d}</span><br>'
        
        if 'konumBilgileri' in response_data:
            teams = response_data['konumBilgileri']
            log_html += f'<span style="color: #9cdcfe;">└─ Tespit Edilen Takımlar:</span> '
            log_html += f'<span style="color: #ff9800; font-weight: bold;">{len(teams)}</span><br>'
            
            for i, team in enumerate(teams[:3]):
                prefix = "  ├─" if i < len(teams) - 1 and i < 2 else "  └─"
                log_html += f'<span style="color: #6a9955;">{prefix} Takım {team["takim_numarasi"]}:</span> '
                log_html += f'<span style="color: #b5cea8;">{team["iha_enlem"]:.4f}, {team["iha_boylam"]:.4f} | '
                log_html += f'↑{team["iha_irtifa"]}m | ⚡{team["iha_hizi"]}m/s</span><br>'
        
        log_html += '</div>'
        
        self.log_text.append(log_html)
        
        if self.auto_scroll_check.isChecked():
            scrollbar = self.log_text.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
    
    def clear_logs(self):
        self.log_text.clear()
        self.add_log("Loglar temizlendi", "INFO")
    
    def export_logs(self):
        filename, _ = QFileDialog.getSaveFileName(
            self, "Logları Kaydet", 
            f"burkut_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt",
            "Text Files (*.txt);;All Files (*)"
        )
        
        if filename:
            try:
                with open(filename, 'w', encoding='utf-8') as f:
                    plain_text = self.log_text.toPlainText()
                    f.write(plain_text)
                self.add_log(f"Loglar kaydedildi: {filename}", "SUCCESS")
            except Exception as e:
                self.add_log(f"Log kaydetme hatası: {str(e)}", "ERROR")

# BurkutVTOL sınıfının devamı bir sonraki mesajda...
class BurkutVTOL(QMainWindow):
    def __init__(self):
        super().__init__()
        
        # Haberleşme istemcisi
        self.client = None
        self.connected = False
        
        # MAVLink bağlantısı
        self.mavlink = MAVLinkConnection()
        self.mavlink.telemetry_received.connect(self.on_mavlink_telemetry)
        self.mavlink.connection_status.connect(self.on_mavlink_connection_status)
        self.mavlink.heartbeat_received.connect(self.on_mavlink_heartbeat)
        self.mavlink_connected = False
        
        # YOLO dedektörü
        self.yolo_detector = YOLODetector()
        self.yolo_detector.detection_signal.connect(self.on_yolo_detection)
        self.yolo_detector.target_locked.connect(self.on_target_locked)
        self.yolo_detector.target_lost.connect(self.on_target_lost)
        self.yolo_detector.fps_update.connect(self.on_fps_update)
        self.yolo_active = False
        
        # Heartbeat sayacı
        self.heartbeat_count = 0
        
        # Telemetri verileri (varsayılan değerler)
        self.telemetry_data = {
            'takim_numarasi': 1,
            'iha_enlem': 41.508775,
            'iha_boylam': 36.118335,
            'iha_irtifa': 0,
            'iha_dikilme': 0,
            'iha_yonelme': 0,
            'iha_yatis': 0,
            'iha_hiz': 0,
            'iha_batarya': 100,
            'iha_otonom': 0,
            'iha_kilitlenme': 0,
            'hedef_merkez_x': 0,
            'hedef_merkez_y': 0,
            'hedef_genislik': 0,
            'hedef_yukseklik': 0
        }
        
        self.initUI()
        
        # Başlangıç logu
        self.log_widget.add_log("BÜRKÜT-VTOL Kontrol İstasyonu başlatıldı", "SUCCESS")
        self.log_widget.add_log("Sunucuya bağlanmak için 'Hızlı Kumanda' panelini kullanın", "INFO")
        
        if MAVLINK_AVAILABLE:
            self.log_widget.add_log("MAVLink desteği aktif", "SUCCESS")
        else:
            self.log_widget.add_log("MAVLink desteği yok - pymavlink yükleyin", "WARNING")
        
        if YOLO_AVAILABLE:
            self.log_widget.add_log("YOLO desteği aktif", "SUCCESS")
        else:
            self.log_widget.add_log("YOLO desteği yok - ultralytics yükleyin", "WARNING")
        
        # Ana timer - telemetri gönderimi (1 Hz)
        self.telemetry_timer = QTimer()
        self.telemetry_timer.timeout.connect(self.send_telemetry)
        self.telemetry_timer.start(1000)
        
        # Harita güncelleme timer (10 Hz)
        self.map_timer = QTimer()
        self.map_timer.timeout.connect(self.update_map)
        self.map_timer.start(100)
        
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_data)
        self.timer.start(100)
        
    def on_yolo_detection(self, frame, detections):
        """YOLO algılama sinyali geldiğinde"""
        height, width, channel = frame.shape
        bytes_per_line = 3 * width
        q_image = QImage(frame.data, width, height, bytes_per_line, QImage.Format_RGB888).rgbSwapped()
        pixmap = QPixmap.fromImage(q_image)
        
        self.video_widget.setPixmap(pixmap)
    
    def on_target_locked(self, target_info):
        """Hedef kilitlendiğinde"""
        self.telemetry_data['iha_kilitlenme'] = 1
        self.telemetry_data['hedef_merkez_x'] = target_info['center_x']
        self.telemetry_data['hedef_merkez_y'] = target_info['center_y']
        self.telemetry_data['hedef_genislik'] = target_info['width']
        self.telemetry_data['hedef_yukseklik'] = target_info['height']
        
        self.log_widget.add_log(
            f"🎯 Hedef KİLİTLENDİ: {target_info['class']} "
            f"(Güven: {target_info['confidence']:.2f}) "
            f"X:{target_info['center_x']} Y:{target_info['center_y']}",
            "YOLO"
        )
    
    def on_target_lost(self):
        """Hedef kaybedildiğinde"""
        self.telemetry_data['iha_kilitlenme'] = 0
        self.telemetry_data['hedef_merkez_x'] = 0
        self.telemetry_data['hedef_merkez_y'] = 0
        self.telemetry_data['hedef_genislik'] = 0
        self.telemetry_data['hedef_yukseklik'] = 0
        
        self.log_widget.add_log("❌ Hedef KAYBEDİLDİ", "WARNING")
    
    def on_fps_update(self, fps):
        """FPS güncellemesi"""
        self.fps_label.setText(f"FPS: {fps:.1f}")
    
    def on_mavlink_telemetry(self, data):
        """MAVLink'ten telemetri geldiğinde"""
        self.telemetry_data['iha_enlem'] = data['lat']
        self.telemetry_data['iha_boylam'] = data['lon']
        self.telemetry_data['iha_irtifa'] = data['alt']
        self.telemetry_data['iha_yonelme'] = int(data['heading'])
        self.telemetry_data['iha_hiz'] = data['groundspeed']
        self.telemetry_data['iha_batarya'] = int(data['battery_remaining'])
        self.telemetry_data['iha_dikilme'] = data['pitch']
        self.telemetry_data['iha_yatis'] = data['roll']
        
        if hasattr(self, 'mode_label'):
            armed_text = "ARMED" if data['armed'] else "DISARMED"
            color = "green" if data['armed'] else "red"
            self.mode_label.setText(f"{data['mode']} | {armed_text}")
            self.mode_label.setStyleSheet(f"color: {color}; font-weight: bold;")
    
    def on_mavlink_connection_status(self, connected, message):
        """MAVLink bağlantı durumu değiştiğinde"""
        self.mavlink_connected = connected
        
        if connected:
            self.mavlink_indicator.setText("🟢 Pixhawk Bağlı")
            self.mavlink_indicator.setStyleSheet("""
                color: #66ff66;
                font-weight: bold;
                background-color: #404040;
                padding: 5px 10px;
                border-radius: 3px;
            """)
            self.log_widget.add_log(message, "MAVLINK")
            self.mavlink_connect_btn.setText("✓ Bağlı")
            self.mavlink_connect_btn.setEnabled(False)
            self.mavlink_disconnect_btn.setEnabled(True)
            
            self.arm_btn.setEnabled(True)
            self.disarm_btn.setEnabled(True)
            self.takeoff_btn.setEnabled(True)
            self.land_btn.setEnabled(True)
            self.rtl_btn.setEnabled(True)
            
            modes = self.mavlink.get_available_modes()
            self.mode_combo.clear()
            self.mode_combo.addItems(modes)
            self.mode_combo.setEnabled(True)
            
            # İlk pozisyonu home olarak ayarla
            self.map_widget.set_home_position(
                self.telemetry_data['iha_enlem'],
                self.telemetry_data['iha_boylam']
            )
            self.log_widget.add_log("Home pozisyonu haritaya işaretlendi", "SUCCESS")
            
        else:
            self.mavlink_indicator.setText("🔴 Pixhawk Bağlı Değil")
            self.mavlink_indicator.setStyleSheet("""
                color: #ff6666;
                font-weight: bold;
                background-color: #404040;
                padding: 5px 10px;
                border-radius: 3px;
            """)
            self.log_widget.add_log(message, "MAVLINK")
            self.mavlink_connect_btn.setEnabled(True)
            self.mavlink_disconnect_btn.setEnabled(False)
            
            self.arm_btn.setEnabled(False)
            self.disarm_btn.setEnabled(False)
            self.takeoff_btn.setEnabled(False)
            self.land_btn.setEnabled(False)
            self.rtl_btn.setEnabled(False)
            self.mode_combo.setEnabled(False)
    
    def on_mavlink_heartbeat(self):
        """MAVLink heartbeat alındığında"""
        self.heartbeat_count += 1
        if self.heartbeat_count % 10 == 0:
            self.log_widget.add_log(f"Heartbeat OK ({self.heartbeat_count})", "DEBUG")
    
    def update_map(self):
        """Haritayı güncelle"""
        if hasattr(self, 'map_widget'):
            self.map_widget.update_position(
                self.telemetry_data['iha_enlem'],
                self.telemetry_data['iha_boylam'],
                self.telemetry_data['iha_yonelme'],
                self.telemetry_data['iha_irtifa'],
                self.telemetry_data['iha_hiz']
            )
        
    def initUI(self):
        self.setWindowTitle('BÜRKÜT-VTOL - Gelişmiş Kontrol İstasyonu (GPS Harita + YOLO)')
        self.setGeometry(50, 50, 1600, 900)
        
        self.setStyleSheet("""
            QMainWindow {
                background-color: #d6d6d6;
            }
        """)
        
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        main_layout = QVBoxLayout(central_widget)
        main_layout.setSpacing(3)
        main_layout.setContentsMargins(3, 3, 3, 3)
        
        # Üst Bar
        self.create_top_bar(main_layout)
        
        # Ana içerik - Splitter ile bölünmüş
        splitter = QSplitter(Qt.Horizontal)
        
        # Sol panel - Orijinal 2x2 grid
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)
        
        grid_layout = QGridLayout()
        grid_layout.setSpacing(3)
        
        # 1. GPS Harita Görünümü (Sol Üst) - YENİ!
        self.create_gps_map_view(grid_layout)
        
        # 2. YOLO Kamera Görünümü (Sağ Üst)
        self.create_yolo_camera(grid_layout)
        
        # 3. Hızlı Kumanda (Sol Alt)
        self.create_quick_control(grid_layout)
        
        # 4. Uçuş Bilgileri (Sağ Alt)
        self.create_flight_info(grid_layout)
        
        left_layout.addLayout(grid_layout)
        
        # Sağ panel - Log widget
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        
        log_header = QLabel("📊 Sistem Logları ve Telemetri")
        log_header.setStyleSheet("""
            background-color: #505050;
            color: white;
            padding: 8px;
            font-weight: bold;
            font-size: 12px;
        """)
        right_layout.addWidget(log_header)
        
        self.log_widget = LogWidget()
        right_layout.addWidget(self.log_widget)
        
        # Splitter'a panelleri ekle
        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setSizes([1000, 400])
        
        main_layout.addWidget(splitter)
        
        # Alt Menü
        self.create_bottom_menu(main_layout)
        
    def create_top_bar(self, layout):
        top_bar = QWidget()
        top_bar.setFixedHeight(35)
        top_bar.setStyleSheet("""
            background-color: #505050;
            color: white;
        """)
        
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(10, 0, 10, 0)
        
        title = QLabel("📡 BÜRKÜT-VTOL + GPS Harita + YOLO Takip")
        title.setStyleSheet("""
            color: white;
            font-size: 14px;
            font-weight: bold;
        """)
        top_layout.addWidget(title)
        
        # Bağlantı durumu göstergeleri
        self.connection_indicator = QLabel("🔴 Sunucu: Bağlı Değil")
        self.connection_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        top_layout.addWidget(self.connection_indicator)
        
        self.mavlink_indicator = QLabel("🔴 Pixhawk: Bağlı Değil")
        self.mavlink_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        top_layout.addWidget(self.mavlink_indicator)
        
        self.yolo_indicator = QLabel("🔴 YOLO: Pasif")
        self.yolo_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        top_layout.addWidget(self.yolo_indicator)
        
        top_layout.addStretch()
        
        # Toolbar icons
        toolbar = QWidget()
        toolbar_layout = QHBoxLayout(toolbar)
        toolbar_layout.setSpacing(5)
        toolbar_layout.setContentsMargins(0, 0, 0, 0)
        
        icons = ['📁', '💾', '📋', '🔍', '⚙️', '❓']
        for icon in icons:
            btn = QPushButton(icon)
            btn.setFixedSize(30, 30)
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #606060;
                    border: 1px solid #404040;
                    color: white;
                    font-size: 14px;
                }
                QPushButton:hover {
                    background-color: #707070;
                }
            """)
            toolbar_layout.addWidget(btn)
        
        top_layout.addWidget(toolbar)
        
        # Window controls
        window_controls = QWidget()
        wc_layout = QHBoxLayout(window_controls)
        wc_layout.setSpacing(2)
        wc_layout.setContentsMargins(0, 0, 0, 0)
        
        min_btn = QPushButton("—")
        max_btn = QPushButton("□")
        close_btn = QPushButton("✕")
        
        min_btn.clicked.connect(self.showMinimized)
        max_btn.clicked.connect(self.toggle_maximize)
        
        for btn in [min_btn, max_btn]:
            btn.setFixedSize(30, 30)
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #606060;
                    border: none;
                    color: white;
                }
                QPushButton:hover {
                    background-color: #808080;
                }
            """)
            wc_layout.addWidget(btn)
        
        close_btn.setFixedSize(30, 30)
        close_btn.setStyleSheet("""
            QPushButton {
                background-color: #d93025;
                border: none;
                color: white;
            }
            QPushButton:hover {
                background-color: #f44336;
            }
        """)
        close_btn.clicked.connect(self.close)
        wc_layout.addWidget(close_btn)
        
        top_layout.addWidget(window_controls)
        
        layout.addWidget(top_bar)
    
    def toggle_maximize(self):
        if self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()
    
    def create_gps_map_view(self, layout):
        """GPS Harita görünümü - YENİ!"""
        panel = QWidget()
        panel.setStyleSheet("""
            background-color: white;
            border: 2px solid #cc0000;
        """)
        
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(5, 5, 5, 5)
        panel_layout.setSpacing(5)
        
        # Header
        header = QWidget()
        header.setFixedHeight(30)
        header.setStyleSheet("background-color: #f0f0f0;")
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(5, 0, 5, 0)
        
        title = QLabel("🗺️ GPS Harita")
        title.setStyleSheet("font-weight: bold;")
        header_layout.addWidget(title)
        
        # Harita kontrolleri
        self.map_type_combo = QComboBox()
        self.map_type_combo.addItems(["OpenStreetMap", "Uydu"])
        self.map_type_combo.currentTextChanged.connect(self.change_map_type)
        header_layout.addWidget(self.map_type_combo)
        
        center_btn = QPushButton("🎯 Ortala")
        center_btn.clicked.connect(self.center_map_on_drone)
        center_btn.setFixedWidth(80)
        header_layout.addWidget(center_btn)
        
        clear_path_btn = QPushButton("🧹 Yolu Sil")
        clear_path_btn.clicked.connect(self.clear_map_path)
        clear_path_btn.setFixedWidth(80)
        header_layout.addWidget(clear_path_btn)
        
        zoom_in_btn = QPushButton("➕")
        zoom_in_btn.clicked.connect(self.zoom_in_map)
        zoom_in_btn.setFixedSize(25, 25)
        header_layout.addWidget(zoom_in_btn)
        
        zoom_out_btn = QPushButton("➖")
        zoom_out_btn.clicked.connect(self.zoom_out_map)
        zoom_out_btn.setFixedSize(25, 25)
        header_layout.addWidget(zoom_out_btn)
        
        header_layout.addStretch()
        
        label = QLabel("1")
        label.setStyleSheet("color: blue; font-size: 20px; font-weight: bold;")
        header_layout.addWidget(label)
        
        panel_layout.addWidget(header)
        
        # Map widget
        self.map_widget = MapWidget()
        panel_layout.addWidget(self.map_widget)
        
        layout.addWidget(panel, 0, 0)
    
    def change_map_type(self, map_type):
        """Harita tipini değiştir"""
        if map_type == "Uydu":
            self.map_widget.set_map_type('satellite')
        else:
            self.map_widget.set_map_type('street')
    
    def center_map_on_drone(self):
        """Haritayı drone üzerine ortala"""
        self.map_widget.center_on_drone()
        self.log_widget.add_log("Harita drone konumuna ortalandı", "INFO")
    
    def clear_map_path(self):
        """Haritadaki yol çizgisini temizle"""
        self.map_widget.clear_path()
        self.log_widget.add_log("Harita yolu temizlendi", "INFO")
    
    def zoom_in_map(self):
        """Haritayı yakınlaştır"""
        self.map_widget.zoom_in()
    
    def zoom_out_map(self):
        """Haritayı uzaklaştır"""
        self.map_widget.zoom_out()
    
    def create_yolo_camera(self, layout):
        """YOLO kamera görünümü"""
        panel = QWidget()
        panel.setStyleSheet("""
            background-color: white;
            border: 2px solid #cc0000;
        """)
        
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(5, 5, 5, 5)
        
        # Header
        header = QWidget()
        header.setFixedHeight(30)
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(5, 0, 5, 0)
        
        title = QLabel("YOLO Hedef Takip Kamerası")
        title.setStyleSheet("font-weight: bold;")
        header_layout.addWidget(title)
        
        header_layout.addStretch()
        
        self.time_label = QLabel("12:50:59:139")
        self.time_label.setStyleSheet("color: #666;")
        header_layout.addWidget(self.time_label)
        
        self.fps_label = QLabel("FPS: 0.0")
        self.fps_label.setStyleSheet("color: #666; font-weight: bold;")
        header_layout.addWidget(self.fps_label)
        
        self.auto_label = QLabel("Otonom: False")
        self.auto_label.setStyleSheet("color: red; font-weight: bold;")
        header_layout.addWidget(self.auto_label)
        
        self.mode_label = QLabel("MANUAL | DISARMED")
        self.mode_label.setStyleSheet("color: red; font-weight: bold;")
        header_layout.addWidget(self.mode_label)
        
        number_label = QLabel("2")
        number_label.setStyleSheet("color: red; font-size: 20px; font-weight: bold;")
        header_layout.addWidget(number_label)
        
        panel_layout.addWidget(header)
        
        # Video widget
        self.video_widget = VideoWidget()
        self.video_widget.setStyleSheet("background-color: #000; border: 1px solid #999;")
        self.video_widget.setScaledContents(True)
        
        # Başlangıç placeholder
        placeholder_layout = QVBoxLayout()
        placeholder = QLabel("YOLO Kamera Başlatılmadı\n\nHızlı Kumanda > YOLO sekmesinden\nkamerayı başlatın")
        placeholder.setStyleSheet("color: white; font-size: 14px;")
        placeholder.setAlignment(Qt.AlignCenter)
        placeholder_layout.addWidget(placeholder)
        
        panel_layout.addWidget(self.video_widget)
        
        # Footer buttons
        footer = QWidget()
        footer.setFixedHeight(35)
        footer_layout = QHBoxLayout(footer)
        footer_layout.setContentsMargins(0, 0, 0, 0)
        
        btn1 = QPushButton("📤 Kilitlenme Gönder")
        btn2 = QPushButton("💥 Kamikaze Modu")
        
        btn1.clicked.connect(self.send_lock_info)
        btn2.clicked.connect(self.send_kamikaze_info)
        
        for btn in [btn1, btn2]:
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #4CAF50;
                    color: white;
                    border: none;
                    padding: 5px 10px;
                    font-weight: bold;
                }
                QPushButton:hover {
                    background-color: #45a049;
                }
            """)
            footer_layout.addWidget(btn)
        
        panel_layout.addWidget(footer)
        
        layout.addWidget(panel, 0, 1)
    
    def create_quick_control(self, layout):
        panel = QWidget()
        panel.setStyleSheet("""
            background-color: white;
            border: 2px solid #cc0000;
        """)
        
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(10, 10, 10, 10)
        
        header = QWidget()
        header_layout = QHBoxLayout(header)
        
        title = QLabel("Hızlı Kumanda")
        title.setStyleSheet("font-weight: bold; font-size: 13px;")
        header_layout.addWidget(title)
        
        header_layout.addStretch()
        
        number = QLabel("3")
        number.setStyleSheet("color: #cc0000; font-size: 18px; font-weight: bold;")
        header_layout.addWidget(number)
        
        panel_layout.addWidget(header)
        
        # Tabs
        tabs = QTabWidget()
        
        # Tab 1: Sunucu Bağlantısı
        server_tab = QWidget()
        server_layout = QFormLayout(server_tab)
        
        self.server_url = QLineEdit("http://127.0.0.1:5000")
        self.username = QLineEdit("takimkadi")
        self.password = QLineEdit("takimsifresi")
        self.password.setEchoMode(QLineEdit.Password)
        
        server_layout.addRow("Sunucu:", self.server_url)
        server_layout.addRow("Kullanıcı:", self.username)
        server_layout.addRow("Şifre:", self.password)
        
        self.connect_btn = QPushButton("🔌 Bağlan")
        self.connect_btn.clicked.connect(self.connect_server)
        self.connect_btn.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #1976D2;
            }
        """)
        server_layout.addRow("", self.connect_btn)
        
        tabs.addTab(server_tab, "Sunucu")
        
        # Tab 2: MAVLink Bağlantısı
        mavlink_tab = QWidget()
        mavlink_layout = QVBoxLayout(mavlink_tab)
        
        conn_form = QFormLayout()
        
        self.mavlink_connection_string = QLineEdit("udp:127.0.0.1:14550")
        conn_form.addRow("Bağlantı:", self.mavlink_connection_string)
        
        examples = QLabel(
            "Örnekler:\n"
            "• USB: /dev/ttyACM0 (Linux)\n"
            "• USB: COM3 (Windows)\n"
            "• UDP: udp:127.0.0.1:14550\n"
            "• TCP: tcp:127.0.0.1:5760"
        )
        examples.setStyleSheet("color: #666; font-size: 9px;")
        conn_form.addRow("", examples)
        
        mavlink_layout.addLayout(conn_form)
        
        btn_layout = QHBoxLayout()
        
        self.mavlink_connect_btn = QPushButton("🔗 Pixhawk'a Bağlan")
        self.mavlink_connect_btn.clicked.connect(self.connect_mavlink)
        self.mavlink_connect_btn.setStyleSheet("""
            QPushButton {
                background-color: #9C27B0;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #7B1FA2;
            }
        """)
        btn_layout.addWidget(self.mavlink_connect_btn)
        
        self.mavlink_disconnect_btn = QPushButton("❌ Bağlantıyı Kes")
        self.mavlink_disconnect_btn.clicked.connect(self.disconnect_mavlink)
        self.mavlink_disconnect_btn.setEnabled(False)
        self.mavlink_disconnect_btn.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #d32f2f;
            }
            QPushButton:disabled {
                background-color: #cccccc;
                color: #888888;
            }
        """)
        btn_layout.addWidget(self.mavlink_disconnect_btn)
        
        mavlink_layout.addLayout(btn_layout)
        
        control_group = QGroupBox("Uçuş Kontrolleri")
        control_layout = QVBoxLayout()
        
        mode_layout = QHBoxLayout()
        mode_layout.addWidget(QLabel("Mod:"))
        self.mode_combo = QComboBox()
        self.mode_combo.setEnabled(False)
        self.mode_combo.currentTextChanged.connect(self.change_flight_mode)
        mode_layout.addWidget(self.mode_combo)
        control_layout.addLayout(mode_layout)
        
        arm_layout = QHBoxLayout()
        
        self.arm_btn = QPushButton("⚡ ARM")
        self.arm_btn.clicked.connect(self.arm_vehicle)
        self.arm_btn.setEnabled(False)
        self.arm_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #388E3C;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        arm_layout.addWidget(self.arm_btn)
        
        self.disarm_btn = QPushButton("🔌 DISARM")
        self.disarm_btn.clicked.connect(self.disarm_vehicle)
        self.disarm_btn.setEnabled(False)
        self.disarm_btn.setStyleSheet("""
            QPushButton {
                background-color: #FF9800;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #F57C00;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        arm_layout.addWidget(self.disarm_btn)
        
        control_layout.addLayout(arm_layout)
        
        self.takeoff_btn = QPushButton("🚁 Kalkış (10m)")
        self.takeoff_btn.clicked.connect(lambda: self.takeoff_vehicle(10))
        self.takeoff_btn.setEnabled(False)
        self.takeoff_btn.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #1976D2;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        control_layout.addWidget(self.takeoff_btn)
        
        land_layout = QHBoxLayout()
        
        self.land_btn = QPushButton("🛬 İniş")
        self.land_btn.clicked.connect(self.land_vehicle)
        self.land_btn.setEnabled(False)
        self.land_btn.setStyleSheet("""
            QPushButton {
                background-color: #FF5722;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #E64A19;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        land_layout.addWidget(self.land_btn)
        
        self.rtl_btn = QPushButton("🏠 RTL")
        self.rtl_btn.clicked.connect(self.rtl_vehicle)
        self.rtl_btn.setEnabled(False)
        self.rtl_btn.setStyleSheet("""
            QPushButton {
                background-color: #9C27B0;
                color: white;
                padding: 8px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #7B1FA2;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        land_layout.addWidget(self.rtl_btn)
        
        control_layout.addLayout(land_layout)
        
        control_group.setLayout(control_layout)
        mavlink_layout.addWidget(control_group)
        
        mavlink_layout.addStretch()
        
        tabs.addTab(mavlink_tab, "MAVLink")
        
        # Tab 3: YOLO Ayarları
        yolo_tab = QWidget()
        yolo_layout = QVBoxLayout(yolo_tab)
        
        yolo_form = QFormLayout()
        
        self.model_path = QLineEdit("yolov8n.pt")
        yolo_form.addRow("Model:", self.model_path)
        
        self.camera_index = QSpinBox()
        self.camera_index.setRange(0, 10)
        self.camera_index.setValue(0)
        yolo_form.addRow("Kamera ID:", self.camera_index)
        
        self.confidence_spin = QDoubleSpinBox()
        self.confidence_spin.setRange(0.1, 1.0)
        self.confidence_spin.setValue(0.5)
        self.confidence_spin.setSingleStep(0.05)
        yolo_form.addRow("Güven Eşiği:", self.confidence_spin)
        
        self.iou_spin = QDoubleSpinBox()
        self.iou_spin.setRange(0.1, 1.0)
        self.iou_spin.setValue(0.45)
        self.iou_spin.setSingleStep(0.05)
        yolo_form.addRow("IOU Eşiği:", self.iou_spin)
        
        yolo_layout.addLayout(yolo_form)
        
        yolo_btn_layout = QVBoxLayout()
        
        self.yolo_start_btn = QPushButton("🎥 YOLO'yu Başlat")
        self.yolo_start_btn.clicked.connect(self.start_yolo)
        self.yolo_start_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                padding: 10px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #388E3C;
            }
        """)
        yolo_btn_layout.addWidget(self.yolo_start_btn)
        
        self.yolo_stop_btn = QPushButton("⏹️ YOLO'yu Durdur")
        self.yolo_stop_btn.clicked.connect(self.stop_yolo)
        self.yolo_stop_btn.setEnabled(False)
        self.yolo_stop_btn.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                padding: 10px;
                font-weight: bold;
                border: none;
            }
            QPushButton:hover {
                background-color: #d32f2f;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        yolo_btn_layout.addWidget(self.yolo_stop_btn)
        
        yolo_layout.addLayout(yolo_btn_layout)
        
        yolo_info = QLabel(
            "YOLO Modelleri:\n"
            "• yolov8n.pt (Hızlı, Hafif)\n"
            "• yolov8s.pt (Dengeli)\n"
            "• yolov8m.pt (Orta)\n"
            "• yolov8l.pt (Ağır, Doğru)\n"
            "• yolov8x.pt (En Doğru)\n\n"
            "İlk çalıştırmada model\notomatik indirilecektir."
        )
        yolo_info.setStyleSheet("color: #666; font-size: 9px;")
        yolo_layout.addWidget(yolo_info)
        
        yolo_layout.addStretch()
        
        tabs.addTab(yolo_tab, "🎯 YOLO")
        
        # Tab 4: Harita Araçları - YENİ!
        map_tools_tab = QWidget()
        map_tools_layout = QVBoxLayout(map_tools_tab)
        
        # Waypoint ekleme
        wp_group = QGroupBox("Waypoint Ekle")
        wp_layout = QFormLayout()
        
        self.wp_lat = QDoubleSpinBox()
        self.wp_lat.setRange(-90, 90)
        self.wp_lat.setValue(41.508775)
        self.wp_lat.setDecimals(6)
        self.wp_lat.setSingleStep(0.000001)
        wp_layout.addRow("Enlem:", self.wp_lat)
        
        self.wp_lon = QDoubleSpinBox()
        self.wp_lon.setRange(-180, 180)
        self.wp_lon.setValue(36.118335)
        self.wp_lon.setDecimals(6)
        self.wp_lon.setSingleStep(0.000001)
        wp_layout.addRow("Boylam:", self.wp_lon)
        
        self.wp_alt = QSpinBox()
        self.wp_alt.setRange(0, 500)
        self.wp_alt.setValue(50)
        wp_layout.addRow("İrtifa:", self.wp_alt)
        
        add_wp_btn = QPushButton("➕ Waypoint Ekle")
        add_wp_btn.clicked.connect(self.add_waypoint_to_map)
        add_wp_btn.setStyleSheet("""
            QPushButton {
                background-color: #2196F3;
                color: white;
                padding: 6px;
                font-weight: bold;
            }
        """)
        wp_layout.addRow("", add_wp_btn)
        
        wp_group.setLayout(wp_layout)
        map_tools_layout.addWidget(wp_group)
        
        # Geofence
        geofence_group = QGroupBox("Geofence (Uçuş Sınırı)")
        geofence_layout = QVBoxLayout()
        
        draw_geofence_btn = QPushButton("📐 Örnek Geofence Çiz")
        draw_geofence_btn.clicked.connect(self.draw_sample_geofence)
        draw_geofence_btn.setStyleSheet("""
            QPushButton {
                background-color: #FF5722;
                color: white;
                padding: 6px;
                font-weight: bold;
            }
        """)
        geofence_layout.addWidget(draw_geofence_btn)
        
        geofence_group.setLayout(geofence_layout)
        map_tools_layout.addWidget(geofence_group)
        
        # Harita temizleme
        clear_all_btn = QPushButton("🧹 Haritayı Temizle")
        clear_all_btn.clicked.connect(self.clear_all_map_items)
        clear_all_btn.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                padding: 8px;
                font-weight: bold;
            }
        """)
        map_tools_layout.addWidget(clear_all_btn)
        
        map_tools_layout.addStretch()
        
        tabs.addTab(map_tools_tab, "🗺️ Harita")
        
        # Tab 5: Test Kontrolleri
        test_tab = QWidget()
        test_layout = QVBoxLayout(test_tab)
        
        test_info = QLabel(
            "Klavye Kontrolleri:\n\n"
            "↑↓: Hız artır/azalt\n"
            "WS: İrtifa artır/azalt\n"
            "AD: Yön değiştir\n"
            "QE: Roll (yatış)\n"
            "RF: Pitch (dikilme)\n"
            "O: Otonom mod\n"
            "L: Manuel hedef kilitle\n"
            "B: Batarya azalt (test)\n\n"
            "YOLO/MAVLink aktifken\nklavye kontrolleri devre dışı!"
        )
        test_info.setStyleSheet("color: #666; font-size: 10px;")
        test_layout.addWidget(test_info)
        test_layout.addStretch()
        
        tabs.addTab(test_tab, "Test")
        
        panel_layout.addWidget(tabs)
        
        layout.addWidget(panel, 1, 0)
    
    def add_waypoint_to_map(self):
        """Haritaya waypoint ekle"""
        lat = self.wp_lat.value()
        lon = self.wp_lon.value()
        alt = self.wp_alt.value()
        
        self.map_widget.add_waypoint(lat, lon, alt)
        self.log_widget.add_log(f"Waypoint eklendi: {lat:.6f}, {lon:.6f}, {alt}m", "SUCCESS")
    
    def draw_sample_geofence(self):
        """Örnek bir geofence çiz"""
        # Drone'un etrafında kare şeklinde geofence
        lat = self.telemetry_data['iha_enlem']
        lon = self.telemetry_data['iha_boylam']
        
        offset = 0.001  # Yaklaşık 100m
        
        geofence_coords = [
            [lat + offset, lon + offset],
            [lat + offset, lon - offset],
            [lat - offset, lon - offset],
            [lat - offset, lon + offset]
        ]
        
        self.map_widget.set_geofence(geofence_coords)
        self.log_widget.add_log("Geofence çizildi", "SUCCESS")
    
    def clear_all_map_items(self):
        """Haritadaki tüm öğeleri temizle"""
        self.map_widget.clear_waypoints()
        self.map_widget.clear_path()
        self.map_widget.set_geofence([])
        self.log_widget.add_log("Harita temizlendi", "INFO")
    
    def start_yolo(self):
        """YOLO'yu başlat"""
        if not YOLO_AVAILABLE:
            QMessageBox.warning(self, "Uyarı", "YOLO desteği yok!\n\nYüklemek için:\npip install ultralytics")
            return
        
        self.log_widget.add_log("YOLO başlatılıyor...", "YOLO")
        
        model_path = self.model_path.text()
        if not self.yolo_detector.load_model(model_path):
            QMessageBox.critical(self, "Hata", f"Model yüklenemedi: {model_path}")
            self.log_widget.add_log(f"Model yükleme hatası: {model_path}", "ERROR")
            return
        
        self.log_widget.add_log(f"Model yüklendi: {model_path}", "SUCCESS")
        
        self.yolo_detector.confidence_threshold = self.confidence_spin.value()
        self.yolo_detector.iou_threshold = self.iou_spin.value()
        
        camera_id = self.camera_index.value()
        if not self.yolo_detector.start_camera(camera_id):
            QMessageBox.critical(self, "Hata", f"Kamera başlatılamadı: {camera_id}")
            self.log_widget.add_log(f"Kamera başlatma hatası: {camera_id}", "ERROR")
            return
        
        self.log_widget.add_log(f"Kamera başlatıldı: {camera_id}", "SUCCESS")
        
        if not self.yolo_detector.start_detection():
            QMessageBox.critical(self, "Hata", "Algılama başlatılamadı!")
            self.log_widget.add_log("Algılama başlatma hatası", "ERROR")
            return
        
        self.yolo_active = True
        
        self.yolo_indicator.setText("🟢 YOLO: Aktif")
        self.yolo_indicator.setStyleSheet("""
            color: #66ff66;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        
        self.yolo_start_btn.setEnabled(False)
        self.yolo_stop_btn.setEnabled(True)
        
        self.log_widget.add_log("YOLO hedef takip sistemi aktif!", "SUCCESS")
        QMessageBox.information(self, "Başarılı", "YOLO başlatıldı!\nHedef takip sistemi aktif.")
    
    def stop_yolo(self):
        """YOLO'yu durdur"""
        self.yolo_detector.stop_detection()
        self.yolo_active = False
        
        self.yolo_indicator.setText("🔴 YOLO: Pasif")
        self.yolo_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        
        self.yolo_start_btn.setEnabled(True)
        self.yolo_stop_btn.setEnabled(False)
        
        self.video_widget.clear()
        
        self.log_widget.add_log("YOLO durduruldu", "WARNING")
    
    def connect_mavlink(self):
        """MAVLink bağlantısı kur"""
        connection_string = self.mavlink_connection_string.text()
        
        if not MAVLINK_AVAILABLE:
            QMessageBox.warning(self, "Uyarı", "pymavlink modülü yüklü değil!\n\nYüklemek için:\npip install pymavlink")
            return
        
        self.log_widget.add_log(f"Pixhawk'a bağlanılıyor: {connection_string}", "MAVLINK")
        
        thread = threading.Thread(target=lambda: self.mavlink.connect(connection_string), daemon=True)
        thread.start()
    
    def disconnect_mavlink(self):
        """MAVLink bağlantısını kes"""
        self.mavlink.disconnect()
        self.log_widget.add_log("Pixhawk bağlantısı kapatıldı", "MAVLINK")
    
    def arm_vehicle(self):
        if self.mavlink.arm():
            self.log_widget.add_log("ARM komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("ARM komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def disarm_vehicle(self):
        if self.mavlink.disarm():
            self.log_widget.add_log("DISARM komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("DISARM komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def takeoff_vehicle(self, altitude):
        if self.mavlink.takeoff(altitude):
            self.log_widget.add_log(f"Kalkış komutu gönderildi: {altitude}m", "MAVLINK")
        else:
            self.log_widget.add_log("Kalkış komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def land_vehicle(self):
        if self.mavlink.land():
            self.log_widget.add_log("İniş komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("İniş komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def rtl_vehicle(self):
        if self.mavlink.return_to_launch():
            self.log_widget.add_log("RTL modu aktif edildi", "MAVLINK")
        else:
            self.log_widget.add_log("RTL komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def change_flight_mode(self, mode):
        if mode and self.mavlink_connected:
            if self.mavlink.set_mode(mode):
                self.log_widget.add_log(f"Mod değiştirildi: {mode}", "MAVLINK")
            else:
                self.log_widget.add_log(f"Mod değiştirilemedi: {mode}", "ERROR")
        
    def create_flight_info(self, layout):
        panel = QWidget()
        panel.setStyleSheet("""
            background-color: white;
            border: 2px solid #cc0000;
        """)
        
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(10, 10, 10, 10)
        
        header = QWidget()
        header_layout = QHBoxLayout(header)
        
        title = QLabel("Uçuş Bilgileri")
        title.setStyleSheet("font-weight: bold; font-size: 13px;")
        header_layout.addWidget(title)
        
        header_layout.addStretch()
        
        number = QLabel("4")
        number.setStyleSheet("color: #cc0000; font-size: 18px; font-weight: bold;")
        header_layout.addWidget(number)
        
        panel_layout.addWidget(header)
        
        content = QWidget()
        content_layout = QHBoxLayout(content)
        content_layout.setSpacing(10)
        
        gauges_layout = QHBoxLayout()
        
        self.speed_gauge = AnalogGauge("Hız", 0, 120)
        self.speed_gauge.setValue(0)
        
        self.alt_gauge = AnalogGauge("İrtifa", 0, 500)
        self.alt_gauge.setValue(0)
        
        self.throttle_gauge = AnalogGauge("Batarya", 0, 100)
        self.throttle_gauge.setValue(100)
        
        self.gyroscope = Gyroscope()
        
        for gauge in [self.speed_gauge, self.alt_gauge, self.throttle_gauge, self.gyroscope]:
            gauges_layout.addWidget(gauge)
        
        content_layout.addLayout(gauges_layout)
        
        info_widget = QWidget()
        info_layout = QVBoxLayout(info_widget)
        info_layout.setSpacing(3)
        
        self.info_labels = {}
        
        info_fields = [
            ("Takım Numarası:", "takim_numarasi", "Kilitlenme:", "iha_kilitlenme"),
            ("Enlem:", "iha_enlem", "Hedef X:", "hedef_merkez_x"),
            ("Boylam:", "iha_boylam", "Hedef Y:", "hedef_merkez_y"),
            ("İrtifa:", "iha_irtifa", "Hedef W:", "hedef_genislik"),
            ("Batarya:", "iha_batarya", "Hedef H:", "hedef_yukseklik"),
            ("Otonom:", "iha_otonom", "Hız:", "iha_hiz"),
        ]
        
        for label1, key1, label2, key2 in info_fields:
            row = QWidget()
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(0, 2, 0, 2)
            row_layout.setSpacing(10)
            
            l1 = QLabel(label1)
            l1.setStyleSheet("color: #333; font-size: 11px;")
            v1 = QLabel("--")
            v1.setStyleSheet("color: #000; font-weight: bold; font-size: 11px;")
            self.info_labels[key1] = v1
            
            l2 = QLabel(label2)
            l2.setStyleSheet("color: #333; font-size: 11px;")
            v2 = QLabel("--")
            v2.setStyleSheet("color: #000; font-weight: bold; font-size: 11px;")
            self.info_labels[key2] = v2
            
            row_layout.addWidget(l1)
            row_layout.addWidget(v1)
            row_layout.addStretch()
            row_layout.addWidget(l2)
            row_layout.addWidget(v2)
            
            info_layout.addWidget(row)
        
        content_layout.addWidget(info_widget)
        
        panel_layout.addWidget(content)
        
        layout.addWidget(panel, 1, 1)
        
    def create_bottom_menu(self, layout):
        menu_bar = QWidget()
        menu_bar.setFixedHeight(40)
        menu_bar.setStyleSheet("background-color: #d0d0d0;")
        
        menu_layout = QHBoxLayout(menu_bar)
        menu_layout.setContentsMargins(5, 5, 5, 5)
        menu_layout.setSpacing(2)
        
        self.status_label = QLabel("Hazır - GPS Harita Entegrasyonu Aktif")
        self.status_label.setStyleSheet("""
            background-color: white;
            padding: 5px 10px;
            border: 1px solid #999;
        """)
        menu_layout.addWidget(self.status_label)
        
        menu_layout.addStretch()
        
        tabs = ["Geri", "Bağlantı", "Pilot", "İleri"]
        
        for tab in tabs:
            btn = QPushButton(tab)
            btn.setFixedHeight(30)
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #a0a0a0;
                    border: 1px solid #808080;
                    color: white;
                    padding: 5px 20px;
                    font-weight: bold;
                }
                QPushButton:hover {
                    background-color: #909090;
                }
            """)
            menu_layout.addWidget(btn)
        
        layout.addWidget(menu_bar)
    
    def connect_server(self):
        """Sunucuya bağlan"""
        try:
            self.log_widget.add_log("Sunucuya bağlanılıyor...", "INFO")
            
            url = self.server_url.text()
            username = self.username.text()
            password = self.password.text()
            
            self.client = SavasanIHAClient(url, username, password)
            
            if self.client.giris_yap():
                self.connected = True
                self.connection_indicator.setText("🟢 Sunucu: Bağlı")
                self.connection_indicator.setStyleSheet("""
                    color: #66ff66;
                    font-weight: bold;
                    background-color: #404040;
                    padding: 5px 10px;
                    border-radius: 3px;
                """)
                self.connect_btn.setText("✓ Bağlandı")
                self.connect_btn.setEnabled(False)
                
                self.log_widget.add_log(f"Sunucuya başarıyla bağlanıldı: {url}", "SUCCESS")
                self.status_label.setText("Bağlantı kuruldu - Telemetri gönderiliyor")
                
                QMessageBox.information(self, "Başarılı", "Sunucuya bağlandı!\nTelemetri otomatik gönderilmeye başladı.")
            else:
                self.log_widget.add_log("Sunucuya bağlanılamadı - Kimlik doğrulama hatası", "ERROR")
                QMessageBox.warning(self, "Hata", "Sunucuya bağlanılamadı!")
                
        except Exception as e:
            self.log_widget.add_log(f"Bağlantı hatası: {str(e)}", "ERROR")
            QMessageBox.critical(self, "Hata", f"Bağlantı hatası:\n{str(e)}")
    
    def send_telemetry(self):
        """Telemetri gönder"""
        if not self.connected or not self.client:
            return
        
        try:
            telemetri = TelemetriPaketi.olustur(
                takim_numarasi=self.telemetry_data['takim_numarasi'],
                iha_enlem=self.telemetry_data['iha_enlem'],
                iha_boylam=self.telemetry_data['iha_boylam'],
                iha_irtifa=self.telemetry_data['iha_irtifa'],
                iha_dikilme=self.telemetry_data['iha_dikilme'],
                iha_yonelme=self.telemetry_data['iha_yonelme'],
                iha_yatis=self.telemetry_data['iha_yatis'],
                iha_hiz=self.telemetry_data['iha_hiz'],
                iha_batarya=self.telemetry_data['iha_batarya'],
                iha_otonom=self.telemetry_data['iha_otonom'],
                iha_kilitlenme=self.telemetry_data['iha_kilitlenme'],
                hedef_merkez_x=self.telemetry_data['hedef_merkez_x'],
                hedef_merkez_y=self.telemetry_data['hedef_merkez_y'],
                hedef_genislik=self.telemetry_data['hedef_genislik'],
                hedef_yukseklik=self.telemetry_data['hedef_yukseklik']
            )
            
            self.log_widget.add_telemetry_log(self.telemetry_data)
            
            response = self.client.telemetri_gonder(telemetri)
            
            if response:
                self.log_widget.add_response_log(response)
                
                team_count = len(response.get('konumBilgileri', []))
                self.status_label.setText(f"Telemetri gönderildi - {team_count} takım tespit edildi")
            
        except Exception as e:
            self.log_widget.add_log(f"Telemetri gönderim hatası: {str(e)}", "ERROR")
            self.status_label.setText(f"Hata: {str(e)}")
    
    def send_lock_info(self):
        """Kilitlenme bilgisi gönder"""
        if not self.connected:
            QMessageBox.warning(self, "Uyarı", "Önce sunucuya bağlanmalısınız!")
            return
        
        if self.telemetry_data['iha_kilitlenme'] == 0:
            QMessageBox.information(self, "Bilgi", "Şu anda aktif bir kilitlenme yok!")
            return
        
        self.log_widget.add_log(
            f"Kilitlenme bilgisi gönderildi - Hedef: X:{self.telemetry_data['hedef_merkez_x']} "
            f"Y:{self.telemetry_data['hedef_merkez_y']} "
            f"W:{self.telemetry_data['hedef_genislik']} "
            f"H:{self.telemetry_data['hedef_yukseklik']}", 
            "SUCCESS"
        )
        QMessageBox.information(self, "Başarılı", "Kilitlenme bilgisi sunucuya gönderildi!")
    
    def send_kamikaze_info(self):
        """Kamikaze bilgisi gönder"""
        if not self.connected:
            QMessageBox.warning(self, "Uyarı", "Önce sunucuya bağlanmalısınız!")
            return
        
        reply = QMessageBox.question(
            self, 
            'Kamikaze Modu', 
            'Kamikaze modunu aktifleştirmek istediğinizden emin misiniz?',
            QMessageBox.Yes | QMessageBox.No, 
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self.log_widget.add_log("⚠️ KAMIKAZE MODU AKTİFLEŞTİRİLDİ!", "WARNING")
            self.status_label.setText("KAMIKAZE MODU AKTİF!")
            QMessageBox.warning(self, "Uyarı", "Kamikaze modu aktifleştirildi!")
    
    def update_data(self):
        """Verileri güncelle"""
        current_time = datetime.now()
        time_str = current_time.strftime("%H:%M:%S:%f")[:-3]
        self.time_label.setText(time_str)
        
        otonom_status = "True" if self.telemetry_data['iha_otonom'] == 1 else "False"
        otonom_color = "green" if self.telemetry_data['iha_otonom'] == 1 else "red"
        self.auto_label.setText(f"Otonom: {otonom_status}")
        self.auto_label.setStyleSheet(f"color: {otonom_color}; font-weight: bold;")
        
        self.speed_gauge.setValue(self.telemetry_data['iha_hiz'])
        self.alt_gauge.setValue(self.telemetry_data['iha_irtifa'])
        self.throttle_gauge.setValue(self.telemetry_data['iha_batarya'])
        
        self.gyroscope.setAngles(
            self.telemetry_data['iha_dikilme'],
            self.telemetry_data['iha_yatis'],
            self.telemetry_data['iha_yonelme']
        )
        
        self.info_labels['takim_numarasi'].setText(str(self.telemetry_data['takim_numarasi']))
        self.info_labels['iha_enlem'].setText(f"{self.telemetry_data['iha_enlem']:.6f}")
        self.info_labels['iha_boylam'].setText(f"{self.telemetry_data['iha_boylam']:.6f}")
        self.info_labels['iha_irtifa'].setText(f"{self.telemetry_data['iha_irtifa']:.1f}m")
        self.info_labels['iha_batarya'].setText(f"{self.telemetry_data['iha_batarya']}%")
        self.info_labels['iha_otonom'].setText("Aktif" if self.telemetry_data['iha_otonom'] == 1 else "Pasif")
        self.info_labels['iha_hiz'].setText(f"{self.telemetry_data['iha_hiz']:.1f}m/s")
        self.info_labels['iha_kilitlenme'].setText("Aktif" if self.telemetry_data['iha_kilitlenme'] == 1 else "Pasif")
        self.info_labels['hedef_merkez_x'].setText(str(self.telemetry_data['hedef_merkez_x']))
        self.info_labels['hedef_merkez_y'].setText(str(self.telemetry_data['hedef_merkez_y']))
        self.info_labels['hedef_genislik'].setText(str(self.telemetry_data['hedef_genislik']))
        self.info_labels['hedef_yukseklik'].setText(str(self.telemetry_data['hedef_yukseklik']))
        
        if self.telemetry_data['iha_batarya'] < 20:
            self.info_labels['iha_batarya'].setStyleSheet("color: red; font-weight: bold; font-size: 11px;")
        elif self.telemetry_data['iha_batarya'] < 50:
            self.info_labels['iha_batarya'].setStyleSheet("color: orange; font-weight: bold; font-size: 11px;")
        else:
            self.info_labels['iha_batarya'].setStyleSheet("color: green; font-weight: bold; font-size: 11px;")
        
        lock_color = "green" if self.telemetry_data['iha_kilitlenme'] == 1 else "red"
        self.info_labels['iha_kilitlenme'].setStyleSheet(f"color: {lock_color}; font-weight: bold; font-size: 11px;")
        
        auto_color = "green" if self.telemetry_data['iha_otonom'] == 1 else "red"
        self.info_labels['iha_otonom'].setStyleSheet(f"color: {auto_color}; font-weight: bold; font-size: 11px;")
    
    def keyPressEvent(self, event):
        """Klavye kontrolleri"""
        key = event.key()
        
        if self.mavlink_connected or self.yolo_active:
            return
        
        if key == Qt.Key_Up:
            self.telemetry_data['iha_hiz'] = min(120, self.telemetry_data['iha_hiz'] + 5)
            self.log_widget.add_log(f"Hız artırıldı: {self.telemetry_data['iha_hiz']:.1f}m/s", "DEBUG")
        
        elif key == Qt.Key_Down:
            self.telemetry_data['iha_hiz'] = max(0, self.telemetry_data['iha_hiz'] - 5)
            self.log_widget.add_log(f"Hız azaltıldı: {self.telemetry_data['iha_hiz']:.1f}m/s", "DEBUG")
        
        elif key == Qt.Key_W:
            self.telemetry_data['iha_irtifa'] = min(500, self.telemetry_data['iha_irtifa'] + 10)
            self.log_widget.add_log(f"İrtifa artırıldı: {self.telemetry_data['iha_irtifa']:.1f}m", "DEBUG")
        
        elif key == Qt.Key_S:
            self.telemetry_data['iha_irtifa'] = max(0, self.telemetry_data['iha_irtifa'] - 10)
            self.log_widget.add_log(f"İrtifa azaltıldı: {self.telemetry_data['iha_irtifa']:.1f}m", "DEBUG")
        
        elif key == Qt.Key_A:
            self.telemetry_data['iha_yonelme'] = (self.telemetry_data['iha_yonelme'] - 10) % 360
            self.log_widget.add_log(f"Sola dönüş: {self.telemetry_data['iha_yonelme']}°", "DEBUG")
        
        elif key == Qt.Key_D:
            self.telemetry_data['iha_yonelme'] = (self.telemetry_data['iha_yonelme'] + 10) % 360
            self.log_widget.add_log(f"Sağa dönüş: {self.telemetry_data['iha_yonelme']}°", "DEBUG")
        
        elif key == Qt.Key_Q:
            self.telemetry_data['iha_yatis'] = max(-45, self.telemetry_data['iha_yatis'] - 5)
            self.log_widget.add_log(f"Sola yatış: {self.telemetry_data['iha_yatis']}°", "DEBUG")
        
        elif key == Qt.Key_E:
            self.telemetry_data['iha_yatis'] = min(45, self.telemetry_data['iha_yatis'] + 5)
            self.log_widget.add_log(f"Sağa yatış: {self.telemetry_data['iha_yatis']}°", "DEBUG")
        
        elif key == Qt.Key_R:
            self.telemetry_data['iha_dikilme'] = min(45, self.telemetry_data['iha_dikilme'] + 5)
            self.log_widget.add_log(f"Yukarı dikilme: {self.telemetry_data['iha_dikilme']}°", "DEBUG")
        
        elif key == Qt.Key_F:
            self.telemetry_data['iha_dikilme'] = max(-45, self.telemetry_data['iha_dikilme'] - 5)
            self.log_widget.add_log(f"Aşağı dikilme: {self.telemetry_data['iha_dikilme']}°", "DEBUG")
        
        elif key == Qt.Key_O:
            self.telemetry_data['iha_otonom'] = 1 - self.telemetry_data['iha_otonom']
            status = "AKTİF" if self.telemetry_data['iha_otonom'] == 1 else "PASİF"
            self.log_widget.add_log(f"Otonom mod: {status}", "WARNING")
        
        elif key == Qt.Key_L and not self.yolo_active:
            self.telemetry_data['iha_kilitlenme'] = 1 - self.telemetry_data['iha_kilitlenme']
            
            if self.telemetry_data['iha_kilitlenme'] == 1:
                import random
                self.telemetry_data['hedef_merkez_x'] = random.randint(200, 600)
                self.telemetry_data['hedef_merkez_y'] = random.randint(150, 450)
                self.telemetry_data['hedef_genislik'] = random.randint(80, 150)
                self.telemetry_data['hedef_yukseklik'] = random.randint(60, 120)
                self.log_widget.add_log(
                    f"Manuel Hedef KİLİTLENDİ - X:{self.telemetry_data['hedef_merkez_x']} "
                    f"Y:{self.telemetry_data['hedef_merkez_y']}", 
                    "SUCCESS"
                )
            else:
                self.telemetry_data['hedef_merkez_x'] = 0
                self.telemetry_data['hedef_merkez_y'] = 0
                self.telemetry_data['hedef_genislik'] = 0
                self.telemetry_data['hedef_yukseklik'] = 0
                self.log_widget.add_log("Hedef kilidi KALDIRILDI", "WARNING")
        
        elif key == Qt.Key_B:
            self.telemetry_data['iha_batarya'] = max(0, self.telemetry_data['iha_batarya'] - 5)
            self.log_widget.add_log(f"Batarya: %{self.telemetry_data['iha_batarya']}", "DEBUG")
        
        if not self.mavlink_connected and not self.yolo_active and self.telemetry_data['iha_hiz'] > 0:
            rad = math.radians(self.telemetry_data['iha_yonelme'])
            delta = self.telemetry_data['iha_hiz'] * 0.00001
            
            self.telemetry_data['iha_enlem'] += delta * math.cos(rad)
            self.telemetry_data['iha_boylam'] += delta * math.sin(rad)
    
    def closeEvent(self, event):
        """Uygulama kapatılırken"""
        if self.yolo_active:
            self.yolo_detector.stop_detection()
        
        if self.mavlink_connected:
            self.mavlink.disconnect()
        
        if self.connected:
            reply = QMessageBox.question(
                self, 
                'Çıkış', 
                'Sunucu bağlantısı aktif. Çıkmak istediğinizden emin misiniz?',
                QMessageBox.Yes | QMessageBox.No, 
                QMessageBox.No
            )
            
            if reply == QMessageBox.Yes:
                self.log_widget.add_log("Uygulama kapatılıyor...", "WARNING")
                event.accept()
            else:
                event.ignore()
        else:
            event.accept()


def main():
    app = QApplication(sys.argv)
    
    app.setStyle('Fusion')
    
    font = QFont("Segoe UI", 9)
    app.setFont(font)
    
    window = BurkutVTOL()
    window.show()
    
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()