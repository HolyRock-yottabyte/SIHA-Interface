import sys
from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from datetime import datetime
import math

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

class BurkutVTOL(QMainWindow):
    def __init__(self):
        super().__init__()
        self.initUI()
        
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_data)
        self.timer.start(1000)
        
    def initUI(self):
        self.setWindowTitle('BÜRKÜT-VTOL - Uzaktan Kumanda Görev Kontrol İstasyonu')
        self.setGeometry(50, 50, 1400, 850)
        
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
        
        # Ana Grid Layout (2x2)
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
        
        main_layout.addLayout(grid_layout)
        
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
        
        time_label = QLabel("12:50:59:139")
        time_label.setStyleSheet("color: #666;")
        header_layout.addWidget(time_label)
        
        auto_label = QLabel("Otonom: True")
        auto_label.setStyleSheet("color: green; font-weight: bold;")
        header_layout.addWidget(auto_label)
        
        number_label = QLabel("5")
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
        green_box = QLabel()
        green_box.setFixedSize(200, 80)
        green_box.setStyleSheet("border: 3px solid #00ff00; background-color: transparent;")
        green_box.setAlignment(Qt.AlignCenter)
        
        # 3D axis in green box
        axis_label = QLabel("📐")
        axis_label.setStyleSheet("font-size: 30px; border: none;")
        
        green_layout = QVBoxLayout(green_box)
        green_layout.addWidget(axis_label, alignment=Qt.AlignCenter)
        
        blue_layout.addWidget(green_box, alignment=Qt.AlignCenter)
        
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
        
        btn1 = QPushButton("Kayıtları Görüntüle")
        btn2 = QPushButton("Son Kaydı İndir")
        
        for btn in [btn1, btn2]:
            btn.setStyleSheet("""
                QPushButton {
                    background-color: #f0f0f0;
                    border: 1px solid #999;
                    padding: 5px 10px;
                }
                QPushButton:hover {
                    background-color: #e0e0e0;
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
        
        # Control buttons (2x4 grid)
        buttons_grid = QGridLayout()
        buttons_grid.setSpacing(5)
        
        buttons = [
            ("Sunucu Bağlı", "#ff6600"),
            ("RTL On", "#ff6600"),
            ("Görev Durdu", "#ff6600"),
            ("Off", "#cccccc"),
            ("Görev Durdu", "#ff6600"),
            ("Off", "#cccccc"),
            ("İniş Yap", "#ff6600"),
        ]
        
        row, col = 0, 0
        for i, (text, color) in enumerate(buttons):
            btn = QPushButton(text)
            btn.setFixedHeight(40)
            btn.setStyleSheet(f"""
                QPushButton {{
                    background-color: {color};
                    color: white;
                    border: 1px solid #999;
                    font-weight: bold;
                    font-size: 11px;
                }}
                QPushButton:hover {{
                    opacity: 0.8;
                }}
            """)
            buttons_grid.addWidget(btn, row, col)
            
            col += 1
            if col > 1:
                col = 0
                row += 1
        
        panel_layout.addLayout(buttons_grid)
        
        panel_layout.addSpacing(10)
        
        # Guided and Gönder buttons
        bottom_btns = QHBoxLayout()
        
        guided = QPushButton("Guided")
        gonder = QPushButton("Gönder")
        
        for btn in [guided, gonder]:
            btn.setFixedHeight(35)
            btn.setStyleSheet("""
                QPushButton {
                    background-color: white;
                    border: 2px solid #999;
                    font-weight: bold;
                }
                QPushButton:hover {
                    background-color: #f0f0f0;
                }
            """)
            bottom_btns.addWidget(btn)
        
        panel_layout.addLayout(bottom_btns)
        
        layout.addWidget(panel, 1, 0)
        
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
        self.speed_gauge.setValue(45)
        
        self.alt_gauge = AnalogGauge("İrtifa", 0, 500)
        self.alt_gauge.setValue(280)
        
        self.throttle_gauge = AnalogGauge("Gaz", 0, 100)
        self.throttle_gauge.setValue(65)
        
        self.compass_gauge = AnalogGauge("Pusula", 0, 360)
        self.compass_gauge.setValue(180)
        
        for gauge in [self.speed_gauge, self.alt_gauge, self.throttle_gauge, self.compass_gauge]:
            gauges_layout.addWidget(gauge)
        
        content_layout.addLayout(gauges_layout)
        
        # Info table
        info_widget = QWidget()
        info_layout = QVBoxLayout(info_widget)
        info_layout.setSpacing(3)
        
        info_data = [
            ("Takım Numarası:", "4155", "Kilitlenme:", "1"),
            ("Enlem:", "40.991569", "Gps Saati:", "12:E:15.200"),
            ("Boylam:", "28.83202", "Hedef Merkezi X:", "4"),
            ("İrtifa:", "12", "Hedef Merkezi Y:", "6"),
            ("Batarya:", "%74", "Hedef Yükseklik:", "452"),
            ("Otonom:", "1", "Hedef Genişlik:", "125"),
        ]
        
        for label1, value1, label2, value2 in info_data:
            row = QWidget()
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(0, 2, 0, 2)
            row_layout.setSpacing(10)
            
            l1 = QLabel(label1)
            l1.setStyleSheet("color: #333; font-size: 11px;")
            v1 = QLabel(value1)
            v1.setStyleSheet("color: #000; font-weight: bold; font-size: 11px;")
            
            l2 = QLabel(label2)
            l2.setStyleSheet("color: #333; font-size: 11px;")
            v2 = QLabel(value2)
            v2.setStyleSheet("color: #000; font-weight: bold; font-size: 11px;")
            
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
        
    def update_data(self):
        # Gerçek zamanlı veri güncellemeleri
        pass

def main():
    app = QApplication(sys.argv)
    app.setFont(QFont("Segoe UI", 9))
    
    window = BurkutVTOL()
    window.show()
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()