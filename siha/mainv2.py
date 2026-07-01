import sys
from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from datetime import datetime
import math
import json
import threading
import time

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

class MAVLinkConnection(QObject):
    """Pixhawk MAVLink bağlantı yöneticisi"""
    
    # Sinyal tanımlamaları
    telemetry_received = pyqtSignal(dict)
    connection_status = pyqtSignal(bool, str)
    heartbeat_received = pyqtSignal()
    
    def __init__(self):
        super().__init__()
        self.connection = None
        self.connected = False
        self.running = False
        self.thread = None
        
        # Son alınan veriler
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
        """
        Pixhawk'a bağlan
        connection_string örnekleri:
        - '/dev/ttyACM0' (Linux USB)
        - 'COM3' (Windows USB)
        - 'udp:127.0.0.1:14550' (UDP - SITL/MAVProxy)
        - 'tcp:127.0.0.1:5760' (TCP)
        """
        if not MAVLINK_AVAILABLE:
            self.connection_status.emit(False, "pymavlink modülü yüklü değil")
            return False
        
        try:
            # Bağlantı kur
            self.connection = mavutil.mavlink_connection(connection_string)
            
            # İlk heartbeat'i bekle
            self.connection_status.emit(False, "Heartbeat bekleniyor...")
            msg = self.connection.wait_heartbeat(timeout=5)
            
            if msg:
                self.connected = True
                self.running = True
                
                # Veri okuma thread'ini başlat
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
        """Bağlantıyı kes"""
        self.running = False
        self.connected = False
        if self.connection:
            self.connection.close()
        self.connection_status.emit(False, "Bağlantı kesildi")
    
    def _read_loop(self):
        """MAVLink mesajlarını oku (ayrı thread'de çalışır)"""
        while self.running:
            try:
                msg = self.connection.recv_match(blocking=True, timeout=1)
                if msg:
                    self._process_message(msg)
            except Exception as e:
                print(f"MAVLink okuma hatası: {e}")
                time.sleep(0.1)
    
    def _process_message(self, msg):
        """MAVLink mesajını işle"""
        msg_type = msg.get_type()
        
        # HEARTBEAT
        if msg_type == 'HEARTBEAT':
            self.heartbeat_received.emit()
            self.last_data['armed'] = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            self.last_data['mode'] = mavutil.mode_string_v10(msg)
        
        # GPS pozisyonu
        elif msg_type == 'GLOBAL_POSITION_INT':
            self.last_data['lat'] = msg.lat / 1e7  # derece
            self.last_data['lon'] = msg.lon / 1e7  # derece
            self.last_data['alt'] = msg.relative_alt / 1000.0  # metre
            self.last_data['heading'] = msg.hdg / 100.0  # derece
            self.last_data['groundspeed'] = math.sqrt(msg.vx**2 + msg.vy**2) / 100.0  # m/s
            
        # Attitude (açılar)
        elif msg_type == 'ATTITUDE':
            self.last_data['roll'] = math.degrees(msg.roll)
            self.last_data['pitch'] = math.degrees(msg.pitch)
            self.last_data['yaw'] = math.degrees(msg.yaw)
        
        # Batarya durumu
        elif msg_type == 'SYS_STATUS':
            self.last_data['battery_voltage'] = msg.voltage_battery / 1000.0  # volt
            self.last_data['battery_remaining'] = msg.battery_remaining  # yüzde
        
        # Telemetri sinyali gönder
        self.telemetry_received.emit(self.last_data.copy())
    
    def arm(self):
        """İHA'yı arm et"""
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def disarm(self):
        """İHA'yı disarm et"""
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def set_mode(self, mode_name):
        """Uçuş modunu değiştir"""
        if not self.connected:
            return False
        
        # Modu ID'ye çevir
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
        """Kalkış komutu gönder"""
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0, altitude
        )
        return True
    
    def goto_position(self, lat, lon, alt):
        """Belirtilen pozisyona git"""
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
        """İniş komutu gönder"""
        if not self.connected:
            return False
        
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,
            0, 0, 0, 0, 0, 0, 0
        )
        return True
    
    def return_to_launch(self):
        """RTL (Return to Launch) modu"""
        return self.set_mode('RTL')
    
    def get_available_modes(self):
        """Kullanılabilir uçuş modlarını al"""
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
        
        # Boyutlar
        width = self.width()
        height = self.height()
        side = min(width, height)
        
        painter.translate(width / 2, height / 2)
        painter.scale(side / 200.0, side / 200.0)
        
        # Arka plan daire
        painter.setPen(QPen(QColor(60, 70, 80), 2))
        painter.setBrush(QBrush(QColor(40, 50, 60)))
        painter.drawEllipse(-80, -80, 160, 160)
        
        # Ölçek çizgileri
        painter.setPen(QPen(QColor(200, 200, 200), 2))
        for i in range(0, 240, 20):
            painter.save()
            painter.rotate(-120 + i)
            if i % 40 == 0:
                painter.drawLine(0, -70, 0, -60)
            else:
                painter.drawLine(0, -70, 0, -65)
            painter.restore()
        
        # Değer yazıları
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
        
        # İbre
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
        
        # Merkez nokta
        painter.setBrush(QBrush(QColor(100, 100, 100)))
        painter.drawEllipse(-8, -8, 16, 16)

class Gyroscope(QWidget):
    """3D Jiroskop göstergesi - Pitch, Roll, Yaw"""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.pitch = 0  # Dikilme (önden arkaya)
        self.roll = 0   # Yatış (yandan yana)
        self.yaw = 0    # Yönelme (dönme)
        self.setMinimumSize(150, 150)
        
    def setAngles(self, pitch, roll, yaw):
        """Açıları ayarla"""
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
        
        # Arka plan daire
        painter.setPen(QPen(QColor(30, 30, 40), 2))
        painter.setBrush(QBrush(QColor(20, 25, 35)))
        painter.drawEllipse(-85, -85, 170, 170)
        
        # Dış çerçeve
        painter.setPen(QPen(QColor(100, 150, 200), 3))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(-80, -80, 160, 160)
        
        # Ufuk çizgisi (pitch'e göre hareket eder)
        painter.save()
        painter.rotate(self.roll)  # Roll'a göre eğilme
        
        # Gökyüzü (mavi gradient)
        sky_rect = QRectF(-80, -80 - self.pitch * 0.5, 160, 80 + self.pitch * 0.5)
        sky_gradient = QLinearGradient(0, -80, 0, 0)
        sky_gradient.setColorAt(0, QColor(50, 100, 200))
        sky_gradient.setColorAt(1, QColor(100, 150, 255))
        
        painter.setBrush(QBrush(sky_gradient))
        painter.setPen(Qt.NoPen)
        painter.drawRect(sky_rect)
        
        # Yer (kahverengi gradient)
        ground_rect = QRectF(-80, -self.pitch * 0.5, 160, 80 + self.pitch * 0.5)
        ground_gradient = QLinearGradient(0, 0, 0, 80)
        ground_gradient.setColorAt(0, QColor(139, 90, 43))
        ground_gradient.setColorAt(1, QColor(101, 67, 33))
        
        painter.setBrush(QBrush(ground_gradient))
        painter.setPen(Qt.NoPen)
        painter.drawRect(ground_rect)
        
        # Ufuk çizgisi
        painter.setPen(QPen(QColor(255, 255, 255), 2))
        painter.drawLine(-80, int(-self.pitch * 0.5), 80, int(-self.pitch * 0.5))
        
        # Pitch ölçeği
        painter.setPen(QPen(QColor(255, 255, 255), 1))
        painter.setFont(QFont('Arial', 6))
        
        for i in range(-4, 5):
            if i == 0:
                continue
            y = int(-self.pitch * 0.5 + i * 15)
            if -75 < y < 75:
                # Çizgiler
                if i % 2 == 0:
                    painter.drawLine(-30, y, 30, y)
                    # Derece yazısı
                    painter.drawText(-50, y + 3, f"{-i*10}°")
                else:
                    painter.drawLine(-15, y, 15, y)
        
        painter.restore()
        
        # Merkez uçak simgesi (sabit kalır)
        painter.setPen(QPen(QColor(255, 200, 0), 3))
        painter.setBrush(Qt.NoBrush)
        
        # Uçak gövdesi
        painter.drawLine(-40, 0, -10, 0)
        painter.drawLine(10, 0, 40, 0)
        painter.drawEllipse(-8, -8, 16, 16)
        
        # Uçak kanatları
        painter.drawLine(0, 0, 0, -5)
        
        # Roll açısı göstergesi (üstte)
        painter.save()
        painter.setPen(QPen(QColor(255, 100, 100), 2))
        
        # Roll açı çizgileri
        for angle in [-60, -30, 0, 30, 60]:
            painter.save()
            painter.rotate(angle)
            if angle == 0:
                painter.drawLine(0, -75, 0, -85)
                # Üçgen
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
        
        # Roll göstergesi (hareketli)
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
        
        # Yaw (pusula) göstergesi - alt kısımda
        painter.save()
        painter.setPen(QPen(QColor(100, 255, 100), 2))
        painter.setFont(QFont('Arial', 8, QFont.Bold))
        
        # Pusula çemberi
        painter.drawArc(-70, 50, 140, 60, 0, 180 * 16)
        
        # Yön işaretleri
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
        
        # Merkez ok (sabit)
        painter.setPen(QPen(QColor(255, 200, 0), 3))
        painter.setBrush(QBrush(QColor(255, 200, 0)))
        arrow = QPolygon([
            QPoint(0, 75),
            QPoint(-5, 85),
            QPoint(5, 85)
        ])
        painter.drawPolygon(arrow)
        
        painter.restore()
        
        # Bilgi yazıları
        painter.setPen(QColor(200, 200, 200))
        painter.setFont(QFont('Arial', 7))
        painter.drawText(-85, -90, f"P: {self.pitch:.1f}°")
        painter.drawText(-85, -75, f"R: {self.roll:.1f}°")
        painter.drawText(-85, -60, f"Y: {self.yaw:.1f}°")

class RadarDisplay(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.targets = []
        self.scan_angle = 0
        self.setMinimumSize(400, 400)
        
        # Timer
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_scan)
        self.timer.start(50)
        
    def update_scan(self):
        self.scan_angle = (self.scan_angle + 3) % 360
        self.update()
        
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        width = self.width()
        height = self.height()
        center_x = width // 2
        center_y = height // 2
        radius = min(width, height) // 2 - 10
        
        # Arka plan
        painter.fillRect(self.rect(), QColor(20, 30, 40))
        
        # Radar daireleri
        painter.setPen(QPen(QColor(0, 150, 100), 1))
        for i in range(1, 5):
            r = radius * i // 4
            painter.drawEllipse(center_x - r, center_y - r, r * 2, r * 2)
        
        # Eksen çizgileri
        painter.setPen(QPen(QColor(0, 100, 70), 1))
        painter.drawLine(center_x, 0, center_x, height)
        painter.drawLine(0, center_y, width, center_y)
        
        # Tarayıcı
        gradient = QConicalGradient(center_x, center_y, self.scan_angle)
        gradient.setColorAt(0, QColor(0, 255, 150, 0))
        gradient.setColorAt(0.2, QColor(0, 255, 150, 150))
        gradient.setColorAt(0.4, QColor(0, 255, 150, 0))
        
        painter.setBrush(QBrush(gradient))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(center_x - radius, center_y - radius, radius * 2, radius * 2)
        
        # Hedefler
        for x, y in self.targets:
            painter.setBrush(QBrush(QColor(255, 50, 50)))
            painter.drawEllipse(int(x - 5), int(y - 5), 10, 10)

class LogWidget(QWidget):
    """Gelişmiş log görüntüleyici"""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()
        
    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        
        # Log text area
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
        
        # Control buttons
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
        """Log mesajı ekle"""
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        # Renk kodları
        colors = {
            "INFO": "#4ec9b0",
            "SUCCESS": "#4caf50",
            "WARNING": "#ff9800",
            "ERROR": "#f44336",
            "DEBUG": "#9cdcfe",
            "TELEMETRY": "#ce9178",
            "MAVLINK": "#ce78ce"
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
        """Telemetri verisini formatlı olarak ekle"""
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
        """Sunucu cevabını formatlı olarak ekle"""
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
            
            for i, team in enumerate(teams[:3]):  # İlk 3 takımı göster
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
        """Logları temizle"""
        self.log_text.clear()
        self.add_log("Loglar temizlendi", "INFO")
    
    def export_logs(self):
        """Logları dosyaya aktar"""
        filename, _ = QFileDialog.getSaveFileName(
            self, "Logları Kaydet", 
            f"burkut_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt",
            "Text Files (*.txt);;All Files (*)"
        )
        
        if filename:
            try:
                with open(filename, 'w', encoding='utf-8') as f:
                    # HTML etiketlerini kaldır
                    plain_text = self.log_text.toPlainText()
                    f.write(plain_text)
                self.add_log(f"Loglar kaydedildi: {filename}", "SUCCESS")
            except Exception as e:
                self.add_log(f"Log kaydetme hatası: {str(e)}", "ERROR")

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
        
        # Ana timer - telemetri gönderimi (1 Hz)
        self.telemetry_timer = QTimer()
        self.telemetry_timer.timeout.connect(self.send_telemetry)
        self.telemetry_timer.start(1000)
        
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_data)
        self.timer.start(100)
        
    def on_mavlink_telemetry(self, data):
        """MAVLink'ten telemetri geldiğinde"""
        # Telemetri verilerini güncelle
        self.telemetry_data['iha_enlem'] = data['lat']
        self.telemetry_data['iha_boylam'] = data['lon']
        self.telemetry_data['iha_irtifa'] = data['alt']
        self.telemetry_data['iha_yonelme'] = int(data['heading'])
        self.telemetry_data['iha_hiz'] = data['groundspeed']
        self.telemetry_data['iha_batarya'] = int(data['battery_remaining'])
        self.telemetry_data['iha_dikilme'] = data['pitch']
        self.telemetry_data['iha_yatis'] = data['roll']
        
        # Mode bilgisini güncelle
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
            
            # Kontrol butonlarını aktif et
            self.arm_btn.setEnabled(True)
            self.disarm_btn.setEnabled(True)
            self.takeoff_btn.setEnabled(True)
            self.land_btn.setEnabled(True)
            self.rtl_btn.setEnabled(True)
            
            # Modları yükle
            modes = self.mavlink.get_available_modes()
            self.mode_combo.clear()
            self.mode_combo.addItems(modes)
            self.mode_combo.setEnabled(True)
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
            
            # Kontrol butonlarını deaktif et
            self.arm_btn.setEnabled(False)
            self.disarm_btn.setEnabled(False)
            self.takeoff_btn.setEnabled(False)
            self.land_btn.setEnabled(False)
            self.rtl_btn.setEnabled(False)
            self.mode_combo.setEnabled(False)
    
    def on_mavlink_heartbeat(self):
        """MAVLink heartbeat alındığında"""
        self.heartbeat_count += 1
        if self.heartbeat_count % 10 == 0:  # Her 10 heartbeat'te bir log
            self.log_widget.add_log(f"Heartbeat OK ({self.heartbeat_count})", "DEBUG")
        
    def initUI(self):
        self.setWindowTitle('BÜRKÜT-VTOL - Uzaktan Kumanda Görev Kontrol İstasyonu')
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
        
        # 1. Harita Görünümü (Sol Üst)
        self.create_map_view(grid_layout)
        
        # 2. Kilitlenme Kamerası (Sağ Üst)
        self.create_lock_camera(grid_layout)
        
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
        splitter.setSizes([1000, 400])  # Sol panel daha geniş
        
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
        
        # Başlık
        title = QLabel("📡 BÜRKÜT-VTOL Uzaktan Kumanda Görev Kontrol İstasyonu")
        title.setStyleSheet("""
            color: white;
            font-size: 14px;
            font-weight: bold;
        """)
        top_layout.addWidget(title)
        
        # Bağlantı durumu göstergeleri
        # Sunucu göstergesi
        self.connection_indicator = QLabel("🔴 Sunucu: Bağlı Değil")
        self.connection_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        top_layout.addWidget(self.connection_indicator)
        
        # MAVLink göstergesi
        self.mavlink_indicator = QLabel("🔴 Pixhawk: Bağlı Değil")
        self.mavlink_indicator.setStyleSheet("""
            color: #ff6666;
            font-weight: bold;
            background-color: #404040;
            padding: 5px 10px;
            border-radius: 3px;
        """)
        top_layout.addWidget(self.mavlink_indicator)
        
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
        
        # Minimize, Maximize, Close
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
        
    def create_map_view(self, layout):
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
        
        tab1 = QPushButton("Harita")
        tab2 = QPushButton("QR")
        
        for tab in [tab1, tab2]:
            tab.setFixedHeight(25)
            tab.setStyleSheet("""
                QPushButton {
                    background-color: white;
                    border: 1px solid #ccc;
                    padding: 3px 15px;
                }
                QPushButton:hover {
                    background-color: #e8e8e8;
                }
            """)
            header_layout.addWidget(tab)
        
        header_layout.addStretch()
        
        label = QLabel("1")
        label.setStyleSheet("color: blue; font-size: 20px; font-weight: bold;")
        header_layout.addWidget(label)
        
        panel_layout.addWidget(header)
        
        # Map area
        map_area = QLabel()
        map_area.setStyleSheet("background-color: #e8e8e8; border: 1px solid #ccc;")
        map_area.setAlignment(Qt.AlignCenter)
        
        # Harita simülasyonu
        map_layout = QVBoxLayout()
        map_label = QLabel("🗺️\n[Uydu Harita Görünümü]")
        map_label.setStyleSheet("color: #666; font-size: 14px;")
        map_label.setAlignment(Qt.AlignCenter)
        
        # Uçak işareti
        plane_indicator = QLabel("✈️")
        plane_indicator.setStyleSheet("font-size: 30px;")
        plane_indicator.setAlignment(Qt.AlignCenter)
        
        map_layout.addStretch()
        map_layout.addWidget(plane_indicator)
        map_layout.addWidget(map_label)
        map_layout.addStretch()
        
        map_area.setLayout(map_layout)
        panel_layout.addWidget(map_area)
        
        layout.addWidget(panel, 0, 0)
        
    def create_lock_camera(self, layout):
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
        
        title = QLabel("Kilitlenme Kamerası")
        title.setStyleSheet("font-weight: bold;")
        header_layout.addWidget(title)
        
        header_layout.addStretch()
        
        self.time_label = QLabel("12:50:59:139")
        self.time_label.setStyleSheet("color: #666;")
        header_layout.addWidget(self.time_label)
        
        self.auto_label = QLabel("Otonom: False")
        self.auto_label.setStyleSheet("color: red; font-weight: bold;")
        header_layout.addWidget(self.auto_label)
        
        # MAVLink mode label
        self.mode_label = QLabel("MANUAL | DISARMED")
        self.mode_label.setStyleSheet("color: red; font-weight: bold;")
        header_layout.addWidget(self.mode_label)
        
        number_label = QLabel("2")
        number_label.setStyleSheet("color: red; font-size: 20px; font-weight: bold;")
        header_layout.addWidget(number_label)
        
        panel_layout.addWidget(header)
        
        # Camera view
        camera = QLabel()
        camera.setStyleSheet("background-color: #b0c4de; border: 1px solid #999;")
        camera.setAlignment(Qt.AlignCenter)
        
        # Target tracking overlay
        camera_layout = QVBoxLayout()
        
        # Blue box (outer)
        blue_box = QLabel()
        blue_box.setFixedSize(400, 250)
        blue_box.setStyleSheet("border: 3px solid #0066ff; background-color: transparent;")
        
        blue_layout = QVBoxLayout(blue_box)
        
        # Green box (inner - target)
        self.green_box = QLabel()
        self.green_box.setFixedSize(200, 80)
        self.green_box.setStyleSheet("border: 3px solid #00ff00; background-color: transparent;")
        self.green_box.setAlignment(Qt.AlignCenter)
        self.green_box.hide()  # Başlangıçta gizli
        
        # 3D axis in green box
        axis_label = QLabel("📐")
        axis_label.setStyleSheet("font-size: 30px; border: none;")
        
        green_layout = QVBoxLayout(self.green_box)
        green_layout.addWidget(axis_label, alignment=Qt.AlignCenter)
        
        blue_layout.addWidget(self.green_box, alignment=Qt.AlignCenter)
        
        camera_layout.addStretch()
        camera_layout.addWidget(blue_box, alignment=Qt.AlignCenter)
        camera_layout.addStretch()
        
        camera.setLayout(camera_layout)
        panel_layout.addWidget(camera)
        
        # Footer buttons
        footer = QWidget()
        footer.setFixedHeight(35)
        footer_layout = QHBoxLayout(footer)
        footer_layout.setContentsMargins(0, 0, 0, 0)
        
        btn1 = QPushButton("Kilitlenme Gönder")
        btn2 = QPushButton("Kamikaze Gönder")
        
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
        
        # Header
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
        
        # Örnek bağlantı bilgileri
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
        
        # Bağlantı butonları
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
        
        # Kontrol butonları
        control_group = QGroupBox("Uçuş Kontrolleri")
        control_layout = QVBoxLayout()
        
        # Mod seçimi
        mode_layout = QHBoxLayout()
        mode_layout.addWidget(QLabel("Mod:"))
        self.mode_combo = QComboBox()
        self.mode_combo.setEnabled(False)
        self.mode_combo.currentTextChanged.connect(self.change_flight_mode)
        mode_layout.addWidget(self.mode_combo)
        control_layout.addLayout(mode_layout)
        
        # ARM/DISARM butonları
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
        
        # Kalkış buton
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
        
        # İniş/RTL butonları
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
        
        # Tab 3: Test Kontrolleri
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
            "L: Hedef kilitle\n"
            "B: Batarya azalt (test)"
        )
        test_info.setStyleSheet("color: #666; font-size: 10px;")
        test_layout.addWidget(test_info)
        test_layout.addStretch()
        
        tabs.addTab(test_tab, "Test")
        
        panel_layout.addWidget(tabs)
        
        layout.addWidget(panel, 1, 0)
    
    def connect_mavlink(self):
        """MAVLink bağlantısı kur"""
        connection_string = self.mavlink_connection_string.text()
        
        if not MAVLINK_AVAILABLE:
            QMessageBox.warning(self, "Uyarı", "pymavlink modülü yüklü değil!\n\nYüklemek için:\npip install pymavlink")
            return
        
        self.log_widget.add_log(f"Pixhawk'a bağlanılıyor: {connection_string}", "MAVLINK")
        
        # Thread'de bağlan (UI donmasını önlemek için)
        thread = threading.Thread(target=lambda: self.mavlink.connect(connection_string), daemon=True)
        thread.start()
    
    def disconnect_mavlink(self):
        """MAVLink bağlantısını kes"""
        self.mavlink.disconnect()
        self.log_widget.add_log("Pixhawk bağlantısı kapatıldı", "MAVLINK")
    
    def arm_vehicle(self):
        """İHA'yı arm et"""
        if self.mavlink.arm():
            self.log_widget.add_log("ARM komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("ARM komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def disarm_vehicle(self):
        """İHA'yı disarm et"""
        if self.mavlink.disarm():
            self.log_widget.add_log("DISARM komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("DISARM komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def takeoff_vehicle(self, altitude):
        """Kalkış komutu"""
        if self.mavlink.takeoff(altitude):
            self.log_widget.add_log(f"Kalkış komutu gönderildi: {altitude}m", "MAVLINK")
        else:
            self.log_widget.add_log("Kalkış komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def land_vehicle(self):
        """İniş komutu"""
        if self.mavlink.land():
            self.log_widget.add_log("İniş komutu gönderildi", "MAVLINK")
        else:
            self.log_widget.add_log("İniş komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def rtl_vehicle(self):
        """RTL (Return to Launch) komutu"""
        if self.mavlink.return_to_launch():
            self.log_widget.add_log("RTL modu aktif edildi", "MAVLINK")
        else:
            self.log_widget.add_log("RTL komutu gönderilemedi - bağlantı yok", "ERROR")
    
    def change_flight_mode(self, mode):
        """Uçuş modunu değiştir"""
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
        
        # Header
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
        
        # Content area
        content = QWidget()
        content_layout = QHBoxLayout(content)
        content_layout.setSpacing(10)
        
        # Analog gauges
        gauges_layout = QHBoxLayout()
        
        self.speed_gauge = AnalogGauge("Hız", 0, 120)
        self.speed_gauge.setValue(0)
        
        self.alt_gauge = AnalogGauge("İrtifa", 0, 500)
        self.alt_gauge.setValue(0)
        
        self.throttle_gauge = AnalogGauge("Batarya", 0, 100)
        self.throttle_gauge.setValue(100)
        
        # Jiroskop
        self.gyroscope = Gyroscope()
        
        for gauge in [self.speed_gauge, self.alt_gauge, self.throttle_gauge, self.gyroscope]:
            gauges_layout.addWidget(gauge)
        
        content_layout.addLayout(gauges_layout)
        
        # Info table
        info_widget = QWidget()
        info_layout = QVBoxLayout(info_widget)
        info_layout.setSpacing(3)
        
        # Dinamik etiketler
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
        
        # Durum etiketi
        self.status_label = QLabel("Hazır")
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
            # Telemetri paketi oluştur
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
            
            # Loga ekle
            self.log_widget.add_telemetry_log(self.telemetry_data)
            
            # Gönder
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
        # Saat güncelleme
        current_time = datetime.now()
        time_str = current_time.strftime("%H:%M:%S:%f")[:-3]
        self.time_label.setText(time_str)
        
        # Otonom durum güncelleme
        otonom_status = "True" if self.telemetry_data['iha_otonom'] == 1 else "False"
        otonom_color = "green" if self.telemetry_data['iha_otonom'] == 1 else "red"
        self.auto_label.setText(f"Otonom: {otonom_status}")
        self.auto_label.setStyleSheet(f"color: {otonom_color}; font-weight: bold;")
        
        # Kilitlenme kutusu göster/gizle
        if self.telemetry_data['iha_kilitlenme'] == 1:
            self.green_box.show()
        else:
            self.green_box.hide()
        
        # Analog göstergeler güncelleme
        self.speed_gauge.setValue(self.telemetry_data['iha_hiz'])
        self.alt_gauge.setValue(self.telemetry_data['iha_irtifa'])
        self.throttle_gauge.setValue(self.telemetry_data['iha_batarya'])
        
        # Jiroskop güncelleme
        self.gyroscope.setAngles(
            self.telemetry_data['iha_dikilme'],
            self.telemetry_data['iha_yatis'],
            self.telemetry_data['iha_yonelme']
        )
        
        # Bilgi tablosu güncelleme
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
        
        # Batarya rengi
        if self.telemetry_data['iha_batarya'] < 20:
            self.info_labels['iha_batarya'].setStyleSheet("color: red; font-weight: bold; font-size: 11px;")
        elif self.telemetry_data['iha_batarya'] < 50:
            self.info_labels['iha_batarya'].setStyleSheet("color: orange; font-weight: bold; font-size: 11px;")
        else:
            self.info_labels['iha_batarya'].setStyleSheet("color: green; font-weight: bold; font-size: 11px;")
        
        # Kilitlenme rengi
        lock_color = "green" if self.telemetry_data['iha_kilitlenme'] == 1 else "red"
        self.info_labels['iha_kilitlenme'].setStyleSheet(f"color: {lock_color}; font-weight: bold; font-size: 11px;")
        
        # Otonom rengi
        auto_color = "green" if self.telemetry_data['iha_otonom'] == 1 else "red"
        self.info_labels['iha_otonom'].setStyleSheet(f"color: {auto_color}; font-weight: bold; font-size: 11px;")
    
    def keyPressEvent(self, event):
        """Klavye kontrolleri"""
        key = event.key()
        
        # MAVLink bağlıysa manuel kontrolleri engelle
        if self.mavlink_connected:
            return
        
        # Hız kontrolleri
        if key == Qt.Key_Up:
            self.telemetry_data['iha_hiz'] = min(120, self.telemetry_data['iha_hiz'] + 5)
            self.log_widget.add_log(f"Hız artırıldı: {self.telemetry_data['iha_hiz']:.1f}m/s", "DEBUG")
        
        elif key == Qt.Key_Down:
            self.telemetry_data['iha_hiz'] = max(0, self.telemetry_data['iha_hiz'] - 5)
            self.log_widget.add_log(f"Hız azaltıldı: {self.telemetry_data['iha_hiz']:.1f}m/s", "DEBUG")
        
        # İrtifa kontrolleri
        elif key == Qt.Key_W:
            self.telemetry_data['iha_irtifa'] = min(500, self.telemetry_data['iha_irtifa'] + 10)
            self.log_widget.add_log(f"İrtifa artırıldı: {self.telemetry_data['iha_irtifa']:.1f}m", "DEBUG")
        
        elif key == Qt.Key_S:
            self.telemetry_data['iha_irtifa'] = max(0, self.telemetry_data['iha_irtifa'] - 10)
            self.log_widget.add_log(f"İrtifa azaltıldı: {self.telemetry_data['iha_irtifa']:.1f}m", "DEBUG")
        
        # Yönelme kontrolleri
        elif key == Qt.Key_A:
            self.telemetry_data['iha_yonelme'] = (self.telemetry_data['iha_yonelme'] - 10) % 360
            self.log_widget.add_log(f"Sola dönüş: {self.telemetry_data['iha_yonelme']}°", "DEBUG")
        
        elif key == Qt.Key_D:
            self.telemetry_data['iha_yonelme'] = (self.telemetry_data['iha_yonelme'] + 10) % 360
            self.log_widget.add_log(f"Sağa dönüş: {self.telemetry_data['iha_yonelme']}°", "DEBUG")
        
        # Roll kontrolleri (Yatış)
        elif key == Qt.Key_Q:
            self.telemetry_data['iha_yatis'] = max(-45, self.telemetry_data['iha_yatis'] - 5)
            self.log_widget.add_log(f"Sola yatış: {self.telemetry_data['iha_yatis']}°", "DEBUG")
        
        elif key == Qt.Key_E:
            self.telemetry_data['iha_yatis'] = min(45, self.telemetry_data['iha_yatis'] + 5)
            self.log_widget.add_log(f"Sağa yatış: {self.telemetry_data['iha_yatis']}°", "DEBUG")
        
        # Pitch kontrolleri (Dikilme)
        elif key == Qt.Key_R:
            self.telemetry_data['iha_dikilme'] = min(45, self.telemetry_data['iha_dikilme'] + 5)
            self.log_widget.add_log(f"Yukarı dikilme: {self.telemetry_data['iha_dikilme']}°", "DEBUG")
        
        elif key == Qt.Key_F:
            self.telemetry_data['iha_dikilme'] = max(-45, self.telemetry_data['iha_dikilme'] - 5)
            self.log_widget.add_log(f"Aşağı dikilme: {self.telemetry_data['iha_dikilme']}°", "DEBUG")
        
        # Otonom mod
        elif key == Qt.Key_O:
            self.telemetry_data['iha_otonom'] = 1 - self.telemetry_data['iha_otonom']
            status = "AKTİF" if self.telemetry_data['iha_otonom'] == 1 else "PASİF"
            self.log_widget.add_log(f"Otonom mod: {status}", "WARNING")
        
        # Kilitlenme modu
        elif key == Qt.Key_L:
            self.telemetry_data['iha_kilitlenme'] = 1 - self.telemetry_data['iha_kilitlenme']
            
            if self.telemetry_data['iha_kilitlenme'] == 1:
                # Rastgele hedef değerleri
                import random
                self.telemetry_data['hedef_merkez_x'] = random.randint(200, 600)
                self.telemetry_data['hedef_merkez_y'] = random.randint(150, 450)
                self.telemetry_data['hedef_genislik'] = random.randint(80, 150)
                self.telemetry_data['hedef_yukseklik'] = random.randint(60, 120)
                self.log_widget.add_log(
                    f"Hedef KİLİTLENDİ - X:{self.telemetry_data['hedef_merkez_x']} "
                    f"Y:{self.telemetry_data['hedef_merkez_y']}", 
                    "SUCCESS"
                )
            else:
                self.telemetry_data['hedef_merkez_x'] = 0
                self.telemetry_data['hedef_merkez_y'] = 0
                self.telemetry_data['hedef_genislik'] = 0
                self.telemetry_data['hedef_yukseklik'] = 0
                self.log_widget.add_log("Hedef kilidi KALDIRILDI", "WARNING")
        
        # Batarya test (azaltma)
        elif key == Qt.Key_B:
            self.telemetry_data['iha_batarya'] = max(0, self.telemetry_data['iha_batarya'] - 5)
            self.log_widget.add_log(f"Batarya: %{self.telemetry_data['iha_batarya']}", "DEBUG")
        
        # Konum güncellemeleri (simülasyon) - sadece MAVLink bağlı değilse
        if not self.mavlink_connected and self.telemetry_data['iha_hiz'] > 0:
            # Yönelmeye göre koordinat değişimi
            rad = math.radians(self.telemetry_data['iha_yonelme'])
            
            # Her m/s hız için ~0.00001 derece hareket (yaklaşık)
            delta = self.telemetry_data['iha_hiz'] * 0.00001
            
            self.telemetry_data['iha_enlem'] += delta * math.cos(rad)
            self.telemetry_data['iha_boylam'] += delta * math.sin(rad)
    
    def closeEvent(self, event):
        """Uygulama kapatılırken"""
        # MAVLink bağlantısını kapat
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
    
    # Uygulama stili
    app.setStyle('Fusion')
    
    # Font ayarları
    font = QFont("Segoe UI", 9)
    app.setFont(font)
    
    # Pencereyi oluştur ve göster
    window = BurkutVTOL()
    window.show()
    
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()