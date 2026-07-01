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

from transmit import SavasanIHAClient, TelemetriPaketi

try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    MAVLINK_AVAILABLE = False

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False

try:
    from pyzbar.pyzbar import decode as qr_decode
    QR_AVAILABLE = True
except ImportError:
    QR_AVAILABLE = False

# ============================================================
#  GLOBAL RENK PALETİ
# ============================================================
COLORS = {
    'bg_dark':       '#0A0E1A',
    'bg_panel':      '#0F1628',
    'bg_card':       '#141D35',
    'bg_card2':      '#1A2540',
    'accent':        '#00D4FF',
    'accent2':       '#7B2FFF',
    'accent3':       '#FF6B35',
    'success':       '#00FF88',
    'warning':       '#FFB800',
    'danger':        '#FF3B5C',
    'text_primary':  '#E8F4FD',
    'text_secondary':'#7A8BA8',
    'text_dim':      '#3D5170',
    'border':        '#1E2D4A',
    'border_bright': '#2A4080',
    'glow_blue':     '#00D4FF',
    'glow_purple':   '#7B2FFF',
}

STYLE_SHEET = f"""
QMainWindow {{
    background-color: {COLORS['bg_dark']};
}}
QWidget {{
    background-color: transparent;
    color: {COLORS['text_primary']};
    font-family: 'Segoe UI', 'Arial', sans-serif;
}}
QTabWidget::pane {{
    border: 1px solid {COLORS['border_bright']};
    background-color: {COLORS['bg_card']};
    border-radius: 4px;
}}
QTabBar::tab {{
    background-color: {COLORS['bg_panel']};
    color: {COLORS['text_secondary']};
    padding: 8px 16px;
    border: 1px solid {COLORS['border']};
    border-bottom: none;
    font-size: 11px;
    font-weight: bold;
    min-width: 70px;
}}
QTabBar::tab:selected {{
    background-color: {COLORS['bg_card']};
    color: {COLORS['accent']};
    border-top: 2px solid {COLORS['accent']};
}}
QTabBar::tab:hover {{
    background-color: {COLORS['bg_card2']};
    color: {COLORS['text_primary']};
}}
QScrollBar:vertical {{
    background: {COLORS['bg_panel']};
    width: 8px;
    border-radius: 4px;
}}
QScrollBar::handle:vertical {{
    background: {COLORS['border_bright']};
    border-radius: 4px;
    min-height: 20px;
}}
QScrollBar::handle:vertical:hover {{
    background: {COLORS['accent']};
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0px;
}}
QLineEdit {{
    background-color: {COLORS['bg_panel']};
    border: 1px solid {COLORS['border_bright']};
    border-radius: 6px;
    color: {COLORS['text_primary']};
    padding: 6px 10px;
    font-size: 11px;
}}
QLineEdit:focus {{
    border: 1px solid {COLORS['accent']};
    background-color: {COLORS['bg_card2']};
}}
QComboBox {{
    background-color: {COLORS['bg_panel']};
    border: 1px solid {COLORS['border_bright']};
    border-radius: 6px;
    color: {COLORS['text_primary']};
    padding: 5px 10px;
    font-size: 11px;
    min-width: 80px;
}}
QComboBox:focus {{ border: 1px solid {COLORS['accent']}; }}
QComboBox::drop-down {{ border: none; width: 20px; }}
QComboBox::down-arrow {{
    image: none;
    border-left: 4px solid transparent;
    border-right: 4px solid transparent;
    border-top: 6px solid {COLORS['accent']};
    margin-right: 5px;
}}
QComboBox QAbstractItemView {{
    background-color: {COLORS['bg_card']};
    border: 1px solid {COLORS['border_bright']};
    color: {COLORS['text_primary']};
    selection-background-color: {COLORS['accent']};
    selection-color: {COLORS['bg_dark']};
}}
QSpinBox, QDoubleSpinBox {{
    background-color: {COLORS['bg_panel']};
    border: 1px solid {COLORS['border_bright']};
    border-radius: 6px;
    color: {COLORS['text_primary']};
    padding: 5px 8px;
    font-size: 11px;
}}
QSpinBox:focus, QDoubleSpinBox:focus {{ border: 1px solid {COLORS['accent']}; }}
QSpinBox::up-button, QDoubleSpinBox::up-button,
QSpinBox::down-button, QDoubleSpinBox::down-button {{
    background-color: {COLORS['border_bright']};
    border: none;
    width: 16px;
}}
QGroupBox {{
    border: 1px solid {COLORS['border_bright']};
    border-radius: 8px;
    margin-top: 12px;
    padding-top: 8px;
    font-size: 11px;
    font-weight: bold;
    color: {COLORS['accent']};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 0 8px;
    color: {COLORS['accent']};
}}
QCheckBox {{
    color: {COLORS['text_secondary']};
    font-size: 11px;
    spacing: 6px;
}}
QCheckBox::indicator {{
    width: 14px; height: 14px;
    border: 1px solid {COLORS['border_bright']};
    border-radius: 3px;
    background-color: {COLORS['bg_panel']};
}}
QCheckBox::indicator:checked {{
    background-color: {COLORS['accent']};
    border-color: {COLORS['accent']};
}}
QTextEdit {{
    background-color: {COLORS['bg_panel']};
    color: #A8D8EA;
    font-family: 'Consolas', 'Courier New', monospace;
    font-size: 11px;
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
}}
QSplitter::handle {{ background-color: {COLORS['border']}; width: 3px; }}
QSplitter::handle:hover {{ background-color: {COLORS['accent']}; }}
QLabel {{ background: transparent; }}
QMessageBox {{ background-color: {COLORS['bg_card']}; color: {COLORS['text_primary']}; }}
"""

def make_btn(text, color=None, hover=None, text_color='white',
             min_w=None, min_h=32, bold=True, radius=8):
    btn = QPushButton(text)
    c   = color or COLORS['accent']
    h   = hover or c
    style = f"""
        QPushButton {{
            background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                stop:0 {c}DD, stop:1 {c}99);
            color: {text_color};
            border: 1px solid {c}88;
            border-radius: {radius}px;
            padding: 6px 14px;
            font-size: 11px;
            font-weight: {'bold' if bold else 'normal'};
            min-height: {min_h}px;
        }}
        QPushButton:hover {{
            background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                stop:0 {h}FF, stop:1 {h}CC);
            border: 1px solid {h};
        }}
        QPushButton:pressed {{ background: {c}66; border: 1px solid {c}; }}
        QPushButton:disabled {{
            background: {COLORS['bg_panel']};
            color: {COLORS['text_dim']};
            border: 1px solid {COLORS['border']};
        }}
    """
    btn.setStyleSheet(style)
    if min_w:
        btn.setMinimumWidth(min_w)
    return btn


class GlowLabel(QLabel):
    def __init__(self, text, color=None, size=13, parent=None):
        super().__init__(text, parent)
        c = color or COLORS['accent']
        self.setStyleSheet(f"color:{c};font-size:{size}px;font-weight:bold;background:transparent;")


class SectionCard(QFrame):
    def __init__(self, title='', accent=None, parent=None):
        super().__init__(parent)
        self._accent = accent or COLORS['accent']
        self.setStyleSheet(f"""
            QFrame {{
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                    stop:0 {COLORS['bg_card']}F0, stop:1 {COLORS['bg_panel']}F0);
                border: 1px solid {COLORS['border_bright']};
                border-top: 2px solid {self._accent};
                border-radius: 10px;
            }}
        """)
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(10, 8, 10, 10)
        self._layout.setSpacing(6)
        if title:
            hdr = QWidget()
            hdr.setStyleSheet('background: transparent; border: none;')
            hl  = QHBoxLayout(hdr)
            hl.setContentsMargins(0, 0, 0, 4)
            dot = QLabel('●')
            dot.setStyleSheet(f'color:{self._accent};font-size:8px;background:transparent;border:none;')
            lbl = GlowLabel(title, color=self._accent, size=11)
            hl.addWidget(dot); hl.addWidget(lbl); hl.addStretch()
            self._layout.addWidget(hdr)

    def inner_layout(self):
        return self._layout


# ============================================================
#  HARİTA WİDGET
# ============================================================
class MapWidget(QWebEngineView):
    def __init__(self):
        super().__init__()
        self.current_lat     = 41.508775
        self.current_lon     = 36.118335
        self.current_heading = 0
        self.waypoints       = []
        self.home_position   = None
        self.geofence        = []
        self.air_defense_zones = []
        self.qr_marker       = None
        self.init_map()

    def init_map(self):
        html = """<!DOCTYPE html><html><head>
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8" />
<title>BÜRKÜT-SİHA Harita Paneli - Rapor Ekranı</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
  html, body { margin:0; padding:0; width:100%; height:100%; background:#0A0E1A; font-family:'Segoe UI', Arial, sans-serif; }
  #map { width:100%; height:100vh; background:#0A0E1A; }
  .top-title {
    position:absolute; top:12px; left:12px; z-index:900;
    background:rgba(10,14,26,.88); color:#E8F4FD;
    border:1px solid rgba(0,212,255,.45); border-left:4px solid #00D4FF;
    padding:10px 14px; border-radius:8px; box-shadow:0 8px 24px rgba(0,0,0,.35);
  }
  .top-title .main { font-size:13px; font-weight:800; letter-spacing:.4px; }
  .top-title .sub { margin-top:4px; font-size:10px; color:#7A8BA8; }
  .info-box{
    position:absolute; bottom:14px; left:12px; z-index:900;
    background:rgba(10,14,26,.88); color:#E8F4FD;
    border:1px solid rgba(42,64,128,.9); border-left:4px solid #00D4FF;
    padding:9px 12px; font-size:11px; border-radius:8px;
    box-shadow:0 8px 24px rgba(0,0,0,.35);
  }
  .legend{
    position:absolute; right:12px; bottom:14px; z-index:900;
    background:rgba(10,14,26,.9); color:#E8F4FD;
    border:1px solid rgba(42,64,128,.9); border-radius:8px;
    padding:10px 12px; font-size:11px; min-width:220px;
    box-shadow:0 8px 24px rgba(0,0,0,.35);
  }
  .legend-title { font-weight:800; color:#00D4FF; margin-bottom:7px; }
  .row { display:flex; align-items:center; gap:7px; margin:5px 0; }
  .sw { width:14px; height:10px; border-radius:2px; display:inline-block; }
  .boundary-sw { background:rgba(0,212,255,.22); border:2px solid #00D4FF; }
  .hss-sw { background:rgba(255,59,92,.35); border:2px solid #FF3B5C; }
  .jam-sw { background:rgba(123,47,255,.35); border:2px dashed #7B2FFF; }
  .rival-sw { background:#FFB800; border:2px solid #0A0E1A; border-radius:50%; }
  .qr-sw { background:#00FF88; border:2px solid #0A0E1A; border-radius:50%; }
  .leaflet-popup-content-wrapper { background:#0F1628; color:#E8F4FD; border:1px solid #2A4080; }
  .leaflet-popup-tip { background:#0F1628; }
  .drone-icon { font-size:28px; filter: drop-shadow(0 0 8px #00D4FF); }
  .rival-icon {
    width:24px; height:24px; border-radius:50%; background:#FFB800; color:#0A0E1A;
    border:2px solid #0A0E1A; display:flex; align-items:center; justify-content:center;
    font-size:13px; font-weight:900; box-shadow:0 0 10px rgba(255,184,0,.8);
  }
  .qr-icon {
    width:24px; height:24px; border-radius:6px; background:#00FF88; color:#0A0E1A;
    border:2px solid #0A0E1A; display:flex; align-items:center; justify-content:center;
    font-size:13px; font-weight:900; box-shadow:0 0 10px rgba(0,255,136,.75);
  }
  .home-icon {
    width:22px; height:22px; border-radius:50%; background:#00D4FF; color:#0A0E1A;
    border:2px solid #0A0E1A; display:flex; align-items:center; justify-content:center;
    font-size:12px; font-weight:900; box-shadow:0 0 10px rgba(0,212,255,.75);
  }
</style>
</head>
<body>
<div id="map"></div>
<div class="top-title">
  <div class="main">BÜRKÜT-SİHA | YKİ HARİTA PANELİ</div>
  <div class="sub">KTR rapor görseli — yarışma sınırı, rakip İHA, HSS ve sinyal karıştırma bölgeleri</div>
</div>
<div class="info-box">
  LAT: <span id="lat">--</span> | LON: <span id="lon">--</span><br>
  ALT: <span id="alt">--</span> m | SPD: <span id="spd">--</span> m/s<br>
  DURUM: <span style="color:#00FF88;font-weight:700">SINIR İÇİ</span>
</div>
<div class="legend">
  <div class="legend-title">Harita Katmanları</div>
  <div class="row"><span class="sw boundary-sw"></span> Yarışma / uçuş sınırı</div>
  <div class="row"><span class="sw hss-sw"></span> Hava Savunma Sistemi bölgesi</div>
  <div class="row"><span class="sw jam-sw"></span> Sinyal Karıştırma bölgesi</div>
  <div class="row"><span class="sw rival-sw"></span> Rakip hava aracı</div>
  <div class="row"><span class="sw qr-sw"></span> QR hedef noktası</div>
</div>
<script>
const ORIGIN = { lat: 36.7872, lon: 34.6055 };
let streetLayer = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom:20, attribution:'' });
let satelliteLayer = L.tileLayer('https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}', { maxZoom:20, attribution:'' });
let map = L.map('map', { zoomControl:true, attributionControl:false }).setView([ORIGIN.lat, ORIGIN.lon], 16);
satelliteLayer.addTo(map);

let droneMarker, homeMarker, pathLine;
let pathCoords = [];
let rivalLayer = L.layerGroup().addTo(map);
let adLayer = L.layerGroup().addTo(map);
let boundaryLayer = L.layerGroup().addTo(map);
let waypointLayer = L.layerGroup().addTo(map);
let qrLayer = L.layerGroup().addTo(map);
let geofenceLayer = L.layerGroup().addTo(map);

function mkDroneIcon(hdg){
  return L.divIcon({ className:'', iconSize:[42,42], iconAnchor:[21,21], html:`<div class="drone-icon" style="transform:rotate(${hdg}deg)">✈️</div>` });
}
function mkRivalIcon(teamNo){
  return L.divIcon({ className:'', iconSize:[28,28], iconAnchor:[14,14], html:`<div class="rival-icon">${teamNo || 'R'}</div>` });
}
function mkQRIcon(){
  return L.divIcon({ className:'', iconSize:[28,28], iconAnchor:[14,14], html:`<div class="qr-icon">QR</div>` });
}
function mkHomeIcon(){
  return L.divIcon({ className:'', iconSize:[26,26], iconAnchor:[13,13], html:`<div class="home-icon">H</div>` });
}

function initBase(){
  droneMarker = L.marker([ORIGIN.lat, ORIGIN.lon], { icon: mkDroneIcon(0), zIndexOffset:1000 }).addTo(map).bindPopup('Kendi İHA');
  homeMarker = L.marker([ORIGIN.lat, ORIGIN.lon], { icon: mkHomeIcon(), zIndexOffset:900 }).addTo(map).bindPopup('HOME');
  pathCoords = [[ORIGIN.lat, ORIGIN.lon]];
  pathLine = L.polyline(pathCoords, { color:'#00D4FF', weight:3, opacity:.9 }).addTo(map);
}
initBase();

function setMapType(type){
  map.removeLayer(streetLayer); map.removeLayer(satelliteLayer);
  if(type === 'street') streetLayer.addTo(map); else satelliteLayer.addTo(map);
}

function updateDronePosition(lat, lon, hdg, alt, spd){
  lat = lat || ORIGIN.lat; lon = lon || ORIGIN.lon; hdg = hdg || 0;
  droneMarker.setLatLng([lat, lon]);
  droneMarker.setIcon(mkDroneIcon(hdg));
  pathCoords.push([lat, lon]);
  if(pathCoords.length > 120) pathCoords.shift();
  pathLine.setLatLngs(pathCoords);
  document.getElementById('lat').textContent = Number(lat).toFixed(6);
  document.getElementById('lon').textContent = Number(lon).toFixed(6);
  document.getElementById('alt').textContent = Number(alt || 0).toFixed(1);
  document.getElementById('spd').textContent = Number(spd || 0).toFixed(1);
}

function updateRivalPositions(rivals){
  rivalLayer.clearLayers();
  (rivals || []).forEach((r, idx) => {
    let lat = r.iha_enlem ?? r.enlem ?? r.lat;
    let lon = r.iha_boylam ?? r.boylam ?? r.lon;
    if(!lat || !lon) return;
    let team = r.takim_numarasi ?? r.takimNo ?? r.team ?? (idx + 2);
    L.marker([lat, lon], { icon: mkRivalIcon(team), zIndexOffset:800 })
      .bindPopup(`<b>Rakip Hava Aracı</b><br>Takım: ${team}<br>Lat: ${Number(lat).toFixed(6)}<br>Lon: ${Number(lon).toFixed(6)}`)
      .addTo(rivalLayer);
  });
}

function updateAirDefenseZones(zones){
  adLayer.clearLayers();
  (zones || []).forEach((z, idx) => {
    let lat = z.hssEnlem ?? z.enlem ?? z.lat;
    let lon = z.hssBoylam ?? z.boylam ?? z.lon;
    let radius = z.hssYaricap ?? z.yaricap ?? z.radius ?? 200;
    let type = z.tur ?? z.type ?? 'Hava Savunma';
    if(!lat || !lon) return;
    let isJam = String(type).toLowerCase().includes('karıştır') || String(type).toLowerCase().includes('jam');
    let color = isJam ? '#7B2FFF' : '#FF3B5C';
    let fillColor = isJam ? '#7B2FFF' : '#FF3B5C';
    L.circle([lat, lon], {
      radius: radius,
      color: color,
      weight: 3,
      dashArray: isJam ? '8 6' : null,
      fillColor: fillColor,
      fillOpacity: .26
    }).bindPopup(`<b>${type}</b><br>Yarıçap: ${radius} m<br>Lat: ${Number(lat).toFixed(6)}<br>Lon: ${Number(lon).toFixed(6)}`)
      .addTo(adLayer);
  });
}

function setQRTarget(lat, lon){
  qrLayer.clearLayers();
  if(!lat || !lon) return;
  L.marker([lat, lon], { icon: mkQRIcon(), zIndexOffset:850 })
    .bindPopup(`<b>QR Hedef Noktası</b><br>Lat: ${Number(lat).toFixed(6)}<br>Lon: ${Number(lon).toFixed(6)}`)
    .addTo(qrLayer);
}

function setFlightBoundary(coords){
  boundaryLayer.clearLayers();
  if(!coords || coords.length < 3) return;
  let poly = L.polygon(coords, {
    color:'#00D4FF', weight:4, opacity:.95,
    fillColor:'#00D4FF', fillOpacity:.15
  }).bindPopup(`<b>Yarışma / Uçuş Sınırı</b><br>${coords.length} köşe koordinatı`)
    .addTo(boundaryLayer);
  map.fitBounds(poly.getBounds(), { padding:[35,35] });
}

function centerOnDrone(){ map.setView(droneMarker.getLatLng(), 17); }
function setHomePosition(lat, lon){ if(lat && lon) homeMarker.setLatLng([lat, lon]); }
function addWaypoint(lat, lon, alt, idx){
  if(!lat || !lon) return;
  L.marker([lat, lon]).bindPopup(`WP-${idx + 1}<br>Alt: ${alt} m`).addTo(waypointLayer);
}
function clearWaypoints(){ waypointLayer.clearLayers(); }
function setGeofence(coords){
  geofenceLayer.clearLayers();
  if(coords && coords.length >= 3){ L.polygon(coords, { color:'#FFB800', weight:2, fillOpacity:.08 }).addTo(geofenceLayer); }
}
function clearPath(){ pathCoords = [droneMarker.getLatLng()]; pathLine.setLatLngs(pathCoords); }
function zoomIn(){ map.zoomIn(); }
function zoomOut(){ map.zoomOut(); }

// Rapor ekran görüntüsü için farazi KTR test verisi
function loadReportDemoData(){
  setFlightBoundary([
    [36.79015, 34.60070],
    [36.79035, 34.61005],
    [36.78455, 34.61025],
    [36.78435, 34.60095]
  ]);
  updateDronePosition(36.78720, 34.60550, 62, 86.4, 23.1);
  pathCoords = [
    [36.78605,34.60220], [36.78645,34.60310], [36.78680,34.60420],
    [36.78720,34.60550]
  ];
  pathLine.setLatLngs(pathCoords);
  setHomePosition(36.78605, 34.60220);
  updateRivalPositions([
    { takim_numarasi: 7, iha_enlem:36.78835, iha_boylam:34.60705, iha_irtifa:92 },
    { takim_numarasi: 12, iha_enlem:36.78565, iha_boylam:34.60670, iha_irtifa:78 }
  ]);
  updateAirDefenseZones([
    { lat:36.78870, lon:34.60295, radius:185, type:'Hava Savunma Sistemi' },
    { lat:36.78575, lon:34.60875, radius:150, type:'Sinyal Karıştırma Bölgesi' }
  ]);
  setQRTarget(36.78685, 34.60895);
}
setTimeout(loadReportDemoData, 250);
</script>
</body>
</html>
"""
        tmp = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'temp_map.html')
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(html)
        self.setUrl(QUrl.fromLocalFile(tmp))

    def update_position(self, lat, lon, heading, alt, speed):
        self.current_lat = lat; self.current_lon = lon
        self.current_heading = heading
        self.page().runJavaScript(f"updateDronePosition({lat},{lon},{heading},{alt},{speed});")

    def update_rival_positions(self, rivals):
        js_data = json.dumps(rivals)
        self.page().runJavaScript(f"updateRivalPositions({js_data});")

    def update_air_defense_zones(self, zones):
        self.air_defense_zones = zones
        js_data = json.dumps(zones)
        self.page().runJavaScript(f"updateAirDefenseZones({js_data});")

    def set_qr_target(self, lat, lon):
        """QR hedef konumunu haritada göster"""
        self.page().runJavaScript(f"setQRTarget({lat},{lon});")

    def set_flight_boundary(self, coords):
        self.page().runJavaScript(f"setFlightBoundary({json.dumps(coords)});")

    def center_on_drone(self):
        self.page().runJavaScript("centerOnDrone();")

    def set_home_position(self, lat, lon):
        self.home_position = (lat, lon)
        self.page().runJavaScript(f"setHomePosition({lat},{lon});")

    def add_waypoint(self, lat, lon, alt):
        idx = len(self.waypoints)
        self.waypoints.append((lat, lon, alt))
        self.page().runJavaScript(f"addWaypoint({lat},{lon},{alt},{idx});")

    def clear_waypoints(self):
        self.waypoints = []
        self.page().runJavaScript("clearWaypoints();")

    def set_geofence(self, coords):
        self.geofence = coords
        self.page().runJavaScript(f"setGeofence({json.dumps(coords)});")

    def clear_path(self):
        self.page().runJavaScript("clearPath();")

    def zoom_in(self):
        self.page().runJavaScript("zoomIn();")

    def zoom_out(self):
        self.page().runJavaScript("zoomOut();")


# ============================================================
#  YOLO DEDEKTÖR
# ============================================================
class YOLODetector(QObject):
    detection_signal = pyqtSignal(np.ndarray, list)
    target_locked    = pyqtSignal(dict)
    target_lost      = pyqtSignal()
    fps_update       = pyqtSignal(float)
    qr_detected      = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.model = None; self.camera = None
        self.running = False; self.thread = None
        self.locked_target = None; self.target_history = []
        self.max_history = 10; self.lost_frame_count = 0
        self.max_lost_frames = 15; self.camera_index = 0
        self.frame_width = 640; self.frame_height = 480
        self.fps = 0; self.frame_count = 0
        self.start_time = time.time()
        self.confidence_threshold = 0.5; self.iou_threshold = 0.45
        self.target_classes = ['person','car','truck','bus','motorcycle','bicycle','UAV']

        # Şartname: kilitlenme dörtgeni kırmızı #FF0000 = BGR(0,0,255)
        self.lock_rect_color  = (0, 0, 255)
        self.other_rect_color = (0, 180, 255)

        # Sunucu saati overlay
        self.server_time_str = "--:--:--.---"

        # Kamikaze modu
        self.kamikaze_mode = False
        self.last_qr_text  = None

        self._fw = 640; self._fh = 480

    def set_server_time(self, ts: str):
        self.server_time_str = ts

    def set_kamikaze_mode(self, active: bool):
        self.kamikaze_mode = active
        if not active:
            self.last_qr_text = None

    def load_model(self, model_path='yolov8n.pt'):
        if not YOLO_AVAILABLE: return False
        try:
            self.model = YOLO(model_path); return True
        except Exception as e:
            print(f"Model yükleme: {e}"); return False

    def start_camera(self, idx=1):
        """Gerçek kamera veya OBS Virtual Camera'yı başlatır.

        Windows'ta OBS Virtual Camera çoğunlukla 1, 2 veya 3 numaralı
        kamera olarak görünür. CAP_DSHOW kullanmak OpenCV tarafında
        siyah ekran / kamera açılamadı sorunlarını azaltır.
        """
        try:
            # Önceden açık kamera varsa kapat
            if self.camera is not None:
                self.camera.release()
                self.camera = None

            self.camera_index = idx

            # Windows için DirectShow, diğer sistemlerde varsayılan backend
            backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
            self.camera = cv2.VideoCapture(idx, backend)

            # Nadiren CAP_DSHOW başarısız olursa bir de varsayılan backend dene
            if not self.camera.isOpened() and backend != cv2.CAP_ANY:
                self.camera.release()
                self.camera = cv2.VideoCapture(idx)

            if not self.camera.isOpened():
                print(f"Kamera açılamadı. Denenen index: {idx}")
                return False

            self.camera.set(cv2.CAP_PROP_FRAME_WIDTH,  self.frame_width)
            self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
            self.camera.set(cv2.CAP_PROP_FPS, 30)

            # OBS Virtual Camera bazen ilk birkaç frame'de boş dönebilir.
            # Bu yüzden kısa bir warm-up okuması yapıyoruz.
            ok = False
            for _ in range(10):
                ret, _ = self.camera.read()
                if ret:
                    ok = True
                    break
                time.sleep(0.05)

            if not ok:
                print(f"Kamera açıldı ama görüntü okunamadı. Index: {idx}")
                self.camera.release()
                self.camera = None
                return False

            print(f"Kamera başarıyla açıldı. Kullanılan index: {idx}")
            return True

        except Exception as e:
            print(f"Kamera: {e}")
            return False

    def find_available_cameras(self, max_index=10):
        """Kullanılabilir kamera indexlerini listeler. OBS'yi bulmak için yardımcıdır."""
        available = []
        backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY

        for idx in range(max_index + 1):
            cap = cv2.VideoCapture(idx, backend)
            ret, _ = cap.read()
            if ret:
                available.append(idx)
            cap.release()

        return available

    def start_detection(self):
        if not self.model or not self.camera: return False
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start(); return True

    def stop_detection(self):
        self.running = False
        if self.camera: self.camera.release()
        self.locked_target = None

    def _check_size_rule(self, bbox, fw, fh):
        """Şartname 6.1.1: hedef görüntünün en az %5'ini kaplamalı (yatay VEYA dikey)"""
        x1, y1, x2, y2 = bbox
        w = x2 - x1; h = y2 - y1
        pct_w = w / fw * 100
        pct_h = h / fh * 100
        return pct_w >= 5.0 or pct_h >= 5.0, pct_w, pct_h

    def _check_in_target_zone(self, bbox, fw, fh):
        """
        Şartname Şekil 2:
        AV (Hedef Vuruş Alanı): yatay %25–%75, dikey %10–%90
        Hem kilitlenme dörtgeni MERKEZİ hem de hedef merkezi AV içinde olmalı.
        """
        x1, y1, x2, y2 = bbox
        cx = (x1 + x2) / 2; cy = (y1 + y2) / 2
        in_x = (fw * 0.25) <= cx <= (fw * 0.75)
        in_y = (fh * 0.10) <= cy <= (fh * 0.90)
        return in_x and in_y

    def _loop(self):
        while self.running:
            ret, frame = self.camera.read()
            if not ret: time.sleep(0.01); continue

            fh, fw = frame.shape[:2]
            self._fw = fw; self._fh = fh

            results = self.model(frame,
                conf=self.confidence_threshold,
                iou=self.iou_threshold, verbose=False)

            detections = []
            for r in results:
                for box in r.boxes:
                    cid = int(box.cls[0])
                    cn  = self.model.names[cid]
                    if cn in self.target_classes:
                        x1,y1,x2,y2 = box.xyxy[0].cpu().numpy()
                        conf = float(box.conf[0])
                        size_ok, pct_w, pct_h = self._check_size_rule(
                            [int(x1),int(y1),int(x2),int(y2)], fw, fh)
                        in_zone = self._check_in_target_zone(
                            [int(x1),int(y1),int(x2),int(y2)], fw, fh)
                        detections.append({
                            'class': cn, 'confidence': conf,
                            'bbox': [int(x1),int(y1),int(x2),int(y2)],
                            'center': [int((x1+x2)/2), int((y1+y2)/2)],
                            'center_x': int((x1+x2)/2),
                            'center_y': int((y1+y2)/2),
                            'width':  int(x2-x1),
                            'height': int(y2-y1),
                            'size_ok': size_ok,
                            'pct_w': pct_w, 'pct_h': pct_h,
                            'in_zone': in_zone})

            self._track(detections)

            if self.kamikaze_mode and QR_AVAILABLE:
                self._scan_qr(frame)

            ann = self._draw(frame.copy(), detections, fw, fh)
            self.detection_signal.emit(ann, detections)

            self.frame_count += 1
            if self.frame_count % 30 == 0:
                self.fps = self.frame_count / (time.time() - self.start_time)
                self.fps_update.emit(self.fps)

    def _scan_qr(self, frame):
        try:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            codes = qr_decode(gray)
            for code in codes:
                text = code.data.decode('utf-8', errors='ignore')
                if text and text != self.last_qr_text:
                    self.last_qr_text = text
                    self.qr_detected.emit(text)
        except Exception:
            pass

    def _track(self, detections):
        if not detections:
            if self.locked_target:
                self.lost_frame_count += 1
                if self.lost_frame_count > self.max_lost_frames:
                    self.locked_target = None
                    self.target_history.clear()
                    self.target_lost.emit()
            return

        valid = [d for d in detections if d['size_ok'] and d['in_zone']]
        if not valid:
            if self.locked_target:
                self.lost_frame_count += 1
                if self.lost_frame_count > self.max_lost_frames:
                    self.locked_target = None
                    self.target_history.clear()
                    self.target_lost.emit()
            return

        if self.locked_target is None:
            best = max(valid, key=lambda x: x['confidence'])
            self.locked_target = best
            self.target_history = [best]
            self.lost_frame_count = 0
            self.target_locked.emit(best)
        else:
            lc = self.locked_target['center']
            best_match = None; min_d = float('inf')
            for d in valid:
                dc = d['center']
                dist = math.sqrt((lc[0]-dc[0])**2+(lc[1]-dc[1])**2)
                sdiff = abs(self.locked_target['width']-d['width']) + \
                        abs(self.locked_target['height']-d['height'])
                score = dist + sdiff*0.5
                if score < min_d and dist < 150:
                    min_d = score; best_match = d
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

    def _draw(self, frame, detections, fw, fh):
        # AV çerçevesi — turuncu (şartname Şekil 2)
        av_x1 = int(fw * 0.25); av_y1 = int(fh * 0.10)
        av_x2 = int(fw * 0.75); av_y2 = int(fh * 0.90)
        cv2.rectangle(frame, (av_x1, av_y1), (av_x2, av_y2), (0, 180, 255), 1)
        cv2.putText(frame, "AV", (av_x1+4, av_y1+14),
                    cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 180, 255), 1)

        # Diğer tespitler
        for d in detections:
            x1,y1,x2,y2 = d['bbox']
            color = (0, 180, 255)
            cv2.rectangle(frame, (x1,y1), (x2,y2), color, 1)
            size_txt = "✓" if d['size_ok'] else "✗<5%"
            cv2.putText(frame, f"{d['class']} {d['confidence']:.2f} {size_txt}",
                        (x1, y1-8), cv2.FONT_HERSHEY_SIMPLEX, .4, color, 1)

        # Kilitlenme — ŞARTNAME: KIRMIZI #FF0000 = BGR(0,0,255), kalınlık max 3px
        if self.locked_target:
            x1,y1,x2,y2 = self.locked_target['bbox']
            cx,cy = self.locked_target['center']

            cv2.rectangle(frame, (x1,y1), (x2,y2), (0, 0, 255), 3)  # max 3px şartname

            # Nişangah
            sz = 18
            cv2.line(frame, (cx-sz, cy), (cx+sz, cy), (0, 0, 255), 2)
            cv2.line(frame, (cx, cy-sz), (cx, cy+sz), (0, 0, 255), 2)
            cv2.circle(frame, (cx, cy), sz-4, (0, 0, 255), 1)

            cv2.putText(frame, f"LOCKED: {self.locked_target['class']}",
                        (x1, y1-12), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)

            pct_w = self.locked_target.get('pct_w', 0)
            pct_h = self.locked_target.get('pct_h', 0)
            cv2.putText(frame, f"W:{pct_w:.1f}% H:{pct_h:.1f}%",
                        (x1, y2+14), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 0, 255), 1)

            for i in range(1, len(self.target_history)):
                p1 = tuple(self.target_history[i-1]['center'])
                p2 = tuple(self.target_history[i]['center'])
                cv2.line(frame, p1, p2, (0, 255, 255), 1)

        # FPS
        cv2.putText(frame, f"FPS:{self.fps:.1f}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 212, 255), 2)

        # Durum
        st = "LOCKED" if self.locked_target else "SEARCHING"
        cl = (0, 0, 255) if self.locked_target else (92, 59, 255)
        cv2.putText(frame, st, (10, 52), cv2.FONT_HERSHEY_SIMPLEX, .65, cl, 2)

        # === SUNUCU SAATİ OVERLAY — sağ üst köşe, ms hassasiyeti (şartname zorunlu) ===
        ts = self.server_time_str
        ts_size = cv2.getTextSize(ts, cv2.FONT_HERSHEY_SIMPLEX, .5, 1)[0]
        ts_x = fw - ts_size[0] - 8
        ts_y = 22
        cv2.rectangle(frame, (ts_x-4, ts_y-16), (fw-4, ts_y+4), (0, 0, 0), -1)
        cv2.putText(frame, ts, (ts_x, ts_y),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1)

        # Kamikaze modu göstergesi
        if self.kamikaze_mode:
            cv2.putText(frame, "KAMİKAZE MODU",
                        (10, fh - 30), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 69, 255), 2)
            if self.last_qr_text:
                cv2.putText(frame, f"QR: {self.last_qr_text[:30]}",
                            (10, fh - 10), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 0), 1)

        return frame


class VideoWidget(QLabel):
    clicked = pyqtSignal(int, int)
    def __init__(self):
        super().__init__()
        self.setScaledContents(True)
        self.setMinimumSize(320, 240)
        self.setAlignment(Qt.AlignCenter)
        self.setText("📷  Kamera Bekleniyor")
        self.setStyleSheet(f"""
            color: {COLORS['text_dim']};
            background: {COLORS['bg_dark']};
            font-size: 14px;
            border: 1px solid {COLORS['border']};
            border-radius: 6px;
        """)

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.clicked.emit(e.x(), e.y())


class MAVLinkConnection(QObject):
    telemetry_received = pyqtSignal(dict)
    connection_status  = pyqtSignal(bool, str)
    heartbeat_received = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.connection = None
        self.connected  = False
        self.running    = False
        self.thread     = None
        self.last_data  = {
            'lat':0,'lon':0,'alt':0,'heading':0,'groundspeed':0,
            'battery_voltage':0,'battery_remaining':100,
            'roll':0,'pitch':0,'yaw':0,'armed':False,'mode':'UNKNOWN'
        }

    def connect(self, cs):
        if not MAVLINK_AVAILABLE:
            self.connection_status.emit(False,"pymavlink yüklü değil"); return False
        try:
            self.connection = mavutil.mavlink_connection(cs)
            self.connection_status.emit(False,"Heartbeat bekleniyor...")
            msg = self.connection.wait_heartbeat(timeout=5)
            if msg:
                self.connected = self.running = True
                self.thread = threading.Thread(target=self._read, daemon=True)
                self.thread.start()
                self.connection_status.emit(True, f"Bağlandı: SysID={msg.get_srcSystem()}")
                return True
            self.connection_status.emit(False,"Heartbeat alınamadı")
        except Exception as e:
            self.connection_status.emit(False,f"Hata: {e}")
        return False

    def disconnect(self):
        self.running = self.connected = False
        if self.connection: self.connection.close()
        self.connection_status.emit(False,"Bağlantı kesildi")

    def _read(self):
        while self.running:
            try:
                msg = self.connection.recv_match(blocking=True, timeout=1)
                if msg: self._proc(msg)
            except Exception as e:
                print(f"MAVLink: {e}"); time.sleep(.1)

    def _proc(self, msg):
        t = msg.get_type()
        if t == 'HEARTBEAT':
            self.heartbeat_received.emit()
            self.last_data['armed'] = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.last_data['mode'] = mavutil.mode_string_v10(msg)
        elif t == 'GLOBAL_POSITION_INT':
            self.last_data.update({
                'lat': msg.lat/1e7, 'lon': msg.lon/1e7,
                'alt': msg.relative_alt/1000.,
                'heading': msg.hdg/100.,
                'groundspeed': math.sqrt(msg.vx**2+msg.vy**2)/100.})
        elif t == 'ATTITUDE':
            self.last_data.update({
                'roll':  math.degrees(msg.roll),
                'pitch': math.degrees(msg.pitch),
                'yaw':   math.degrees(msg.yaw)})
        elif t == 'SYS_STATUS':
            self.last_data['battery_voltage']  = msg.voltage_battery/1000.
            self.last_data['battery_remaining'] = msg.battery_remaining
        self.telemetry_received.emit(self.last_data.copy())

    def _cmd(self, *args):
        if not self.connected: return False
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component, *args); return True

    def arm(self):   return self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,0,1,0,0,0,0,0,0)
    def disarm(self):return self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,0,0,0,0,0,0,0,0)
    def takeoff(self, alt): return self._cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,0,alt)
    def land(self):  return self._cmd(mavutil.mavlink.MAV_CMD_NAV_LAND,0,0,0,0,0,0,0,0)
    def return_to_launch(self): return self.set_mode('RTL')

    def set_mode(self, name):
        if not self.connected: return False
        mid = self.connection.mode_mapping().get(name.upper())
        if mid is None: return False
        self.connection.mav.set_mode_send(
            self.connection.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid)
        return True

    def get_available_modes(self):
        if not self.connected: return []
        return list(self.connection.mode_mapping().keys())


# ─────────────────────────────────────────────────────────────
#  GÖSTERGELER
# ─────────────────────────────────────────────────────────────
class AnalogGauge(QWidget):
    def __init__(self, title='', min_val=0, max_val=100, unit='', color=None, parent=None):
        super().__init__(parent)
        self.title = title; self.min_val = min_val; self.max_val = max_val
        self.unit = unit; self.value = 0; self.color = color or COLORS['accent']
        self.setMinimumSize(120, 120)

    def setValue(self, v):
        self.value = max(self.min_val, min(self.max_val, v)); self.update()

    def paintEvent(self, event):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height(); S = min(W, H)
        p.translate(W/2, H/2); p.scale(S/200, S/200)
        p.setPen(QPen(QColor(self.color+'44'), 3))
        p.setBrush(QBrush(QColor(COLORS['bg_dark'])))
        p.drawEllipse(-88,-88,176,176)
        p.setPen(QPen(QColor(COLORS['border_bright']), 8, Qt.SolidLine, Qt.RoundCap))
        p.setBrush(Qt.NoBrush)
        rect = QRectF(-72,-72,144,144)
        p.drawArc(rect, (-210)*16, -300*16)
        pct = (self.value-self.min_val)/(self.max_val-self.min_val)
        sweep = int(-300*pct)
        grad = QConicalGradient(0, 0, -120)
        grad.setColorAt(0.0, QColor(self.color))
        grad.setColorAt(0.5, QColor(self.color+'AA'))
        grad.setColorAt(1.0, QColor(self.color+'33'))
        p.setPen(QPen(QBrush(grad), 8, Qt.SolidLine, Qt.RoundCap))
        p.drawArc(rect, (-210)*16, sweep*16)
        for i in range(11):
            ang = math.radians(-210+i*30)
            r1, r2 = (60,70) if i%5==0 else (65,70)
            p.setPen(QPen(QColor(COLORS['text_dim']), 1.5))
            p.drawLine(int(r1*math.cos(ang)), int(r1*math.sin(ang)),
                       int(r2*math.cos(ang)), int(r2*math.sin(ang)))
        p.setPen(QColor(self.color))
        p.setFont(QFont('Segoe UI', 18, QFont.Bold))
        p.drawText(QRectF(-50,-25,100,50), Qt.AlignCenter, f"{self.value:.0f}")
        p.setPen(QColor(COLORS['text_secondary']))
        p.setFont(QFont('Segoe UI', 8))
        p.drawText(QRectF(-50,15,100,20), Qt.AlignCenter, self.unit)
        p.setPen(QColor(COLORS['text_dim']))
        p.setFont(QFont('Segoe UI', 8, QFont.Bold))
        p.drawText(QRectF(-60,62,120,20), Qt.AlignCenter, self.title)


class AttitudeWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.pitch = 0; self.roll = 0; self.yaw = 0
        self.setMinimumSize(160, 160)

    def setAngles(self, pitch, roll, yaw):
        self.pitch = pitch; self.roll = roll; self.yaw = yaw; self.update()

    def paintEvent(self, event):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height(); S = min(W, H)
        cx, cy = W/2, H/2; r = S/2 - 6
        clip = QPainterPath(); clip.addEllipse(cx-r, cy-r, r*2, r*2); p.setClipPath(clip)
        p.save(); p.translate(cx, cy); p.rotate(self.roll)
        ph = self.pitch * r / 90
        sky = QLinearGradient(0, -r, 0, ph); sky.setColorAt(0, QColor('#0A2A6E')); sky.setColorAt(1, QColor('#1A5296'))
        p.setBrush(QBrush(sky)); p.setPen(Qt.NoPen)
        p.drawRect(int(-r), int(-r), int(r*2), int(r+ph))
        gnd = QLinearGradient(0, ph, 0, r); gnd.setColorAt(0, QColor('#5C3A0A')); gnd.setColorAt(1, QColor('#3A2206'))
        p.setBrush(QBrush(gnd)); p.drawRect(int(-r), int(ph), int(r*2), int(r))
        p.setPen(QPen(QColor('#FFFFFF'), 1.5)); p.drawLine(int(-r), int(ph), int(r), int(ph))
        p.setFont(QFont('Segoe UI', 6))
        for i in [-3,-2,-1,1,2,3]:
            y = ph + i*15
            if -r < y < r:
                hw = 20 if abs(i)%2==0 else 12
                p.setPen(QPen(QColor('#FFFFFF88'), 1)); p.drawLine(-hw, int(y), hw, int(y))
                if abs(i)%2==0:
                    p.setPen(QColor('#FFFFFF88')); p.drawText(int(hw+3), int(y+4), f"{-i*10}°")
        p.restore()
        p.setClipping(False)
        p.setPen(QPen(QColor(COLORS['border_bright']), 2)); p.setBrush(Qt.NoBrush)
        p.drawEllipse(int(cx-r), int(cy-r), int(r*2), int(r*2))
        p.setPen(QPen(QColor(COLORS['warning']), 2.5))
        hw = r*0.35
        p.drawLine(int(cx-hw), int(cy), int(cx-6), int(cy))
        p.drawLine(int(cx+6), int(cy), int(cx+hw), int(cy))
        p.drawLine(int(cx-6), int(cy), int(cx+6), int(cy))
        p.drawEllipse(int(cx-4), int(cy-4), 8, 8)
        p.setPen(QPen(QColor(COLORS['accent']), 1)); p.setBrush(Qt.NoBrush)
        ar = r - 10
        p.drawArc(int(cx-ar), int(cy-ar), int(ar*2), int(ar*2), 30*16, 120*16)
        p.save(); p.translate(cx, cy); p.rotate(self.roll)
        p.setPen(QPen(QColor(COLORS['warning']), 2)); p.setBrush(QBrush(QColor(COLORS['warning'])))
        tri = QPolygon([QPoint(0,int(-ar)),QPoint(-5,int(-ar+10)),QPoint(5,int(-ar+10))])
        p.drawPolygon(tri); p.restore()
        p.setPen(QColor(COLORS['text_dim'])); p.setFont(QFont('Segoe UI', 8, QFont.Bold))
        p.drawText(QRectF(cx-40, cy+r-16, 80, 14), Qt.AlignCenter, "ATTITUDE")


class HeadingWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.heading = 0; self.setMinimumSize(120, 40); self.setMaximumHeight(55)

    def setHeading(self, h):
        self.heading = h % 360; self.update()

    def paintEvent(self, event):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        p.fillRect(0,0,W,H, QColor(COLORS['bg_dark']))
        p.setPen(QColor(COLORS['border_bright'])); p.drawRect(0,0,W-1,H-1)
        dirs = {0:'N',45:'NE',90:'E',135:'SE',180:'S',225:'SW',270:'W',315:'NW'}
        px_per_deg = W/90.0; cx = W/2
        for deg in range(-90, 91):
            angle = (self.heading+deg) % 360; x = cx + deg*px_per_deg
            if angle % 45 == 0:
                txt = dirs.get(angle, str(angle))
                col = (COLORS['danger'] if txt=='N' else COLORS['accent'])
                p.setPen(QPen(QColor(col), 1))
                p.drawLine(int(x), H-14, int(x), H-4)
                p.setFont(QFont('Segoe UI', 8, QFont.Bold))
                p.setPen(QColor(col))
                p.drawText(int(x)-10, 0, 20, H-16, Qt.AlignCenter, txt)
            elif angle % 10 == 0:
                p.setPen(QPen(QColor(COLORS['text_dim']), 1))
                p.drawLine(int(x), H-10, int(x), H-4)
        p.setPen(QPen(QColor(COLORS['warning']), 2))
        p.setBrush(QBrush(QColor(COLORS['warning'])))
        tri = QPolygon([QPoint(int(cx),H-2),QPoint(int(cx)-5,H-12),QPoint(int(cx)+5,H-12)])
        p.drawPolygon(tri)
        p.setPen(QColor(COLORS['text_primary'])); p.setFont(QFont('Segoe UI', 9, QFont.Bold))
        p.drawText(QRectF(cx-25, 0, 50, 16), Qt.AlignCenter, f"{int(self.heading):03d}°")


class LogWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent); self.init_ui()

    def init_ui(self):
        lay = QVBoxLayout(self); lay.setContentsMargins(0,0,0,0); lay.setSpacing(4)
        self.log_text = QTextEdit(); self.log_text.setReadOnly(True)
        lay.addWidget(self.log_text)
        bar = QWidget(); bar.setStyleSheet(f"background:{COLORS['bg_panel']};")
        bl  = QHBoxLayout(bar); bl.setContentsMargins(6,4,6,4); bl.setSpacing(6)
        self.auto_scroll = QCheckBox("Oto-kaydır"); self.auto_scroll.setChecked(True)
        bl.addWidget(self.auto_scroll); bl.addStretch()
        clr = make_btn("🗑 Temizle", COLORS['text_dim'], COLORS['danger'], min_h=24, min_w=80)
        clr.clicked.connect(self.clear_logs)
        exp = make_btn("💾 Dışa Aktar", COLORS['text_dim'], COLORS['accent2'], min_h=24, min_w=90)
        exp.clicked.connect(self.export_logs)
        bl.addWidget(clr); bl.addWidget(exp); lay.addWidget(bar)

    def _scroll(self):
        if self.auto_scroll.isChecked():
            sb = self.log_text.verticalScrollBar(); sb.setValue(sb.maximum())

    def add_log(self, msg, level="INFO"):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        lc = {"INFO":COLORS['accent'],"SUCCESS":COLORS['success'],
              "WARNING":COLORS['warning'],"ERROR":COLORS['danger'],
              "DEBUG":'#9CDCFE',"TELEMETRY":'#CE9178',
              "MAVLINK":'#C678DD',"YOLO":COLORS['warning'],
              "QR":'#00FF88',"KAMIKAZE":COLORS['danger']
              }.get(level, COLORS['text_secondary'])
        html = (f'<span style="color:{COLORS["text_dim"]}">[{ts}]</span> '
                f'<span style="color:{lc};font-weight:bold">[{level}]</span> '
                f'<span style="color:{COLORS["text_primary"]}">{msg}</span>')
        self.log_text.append(html); self._scroll()

    def add_telemetry_log(self, d):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        kl = self._lock_html(d)
        html = (
            f'<div style="background:{COLORS["bg_card2"]};'
            f'border-left:3px solid {COLORS["accent3"]};'
            f'padding:4px 8px;margin:2px 0;border-radius:3px">'
            f'<span style="color:{COLORS["text_dim"]}">[{ts}]</span> '
            f'<span style="color:{COLORS["accent3"]};font-weight:bold">[TELEMETRY]</span><br>'
            f'<span style="color:{COLORS["text_secondary"]}">Konum</span> '
            f'<span style="color:{COLORS["success"]}">{d["iha_enlem"]:.6f}, {d["iha_boylam"]:.6f}</span> &nbsp; '
            f'<span style="color:{COLORS["text_secondary"]}">Alt</span> '
            f'<span style="color:{COLORS["accent"]}">{d["iha_irtifa"]:.1f}m</span> &nbsp; '
            f'<span style="color:{COLORS["text_secondary"]}">Hız</span> '
            f'<span style="color:{COLORS["accent"]}">{d["iha_hiz"]:.1f}m/s</span><br>'
            f'{kl}</div>'
        )
        self.log_text.append(html); self._scroll()

    def _lock_html(self, d):
        if d["iha_kilitlenme"]:
            return (f'<span style="color:{COLORS["warning"]}">🎯 KİLİT '
                    f'X:{d["hedef_merkez_x"]} Y:{d["hedef_merkez_y"]} '
                    f'W:{d["hedef_genislik"]} H:{d["hedef_yukseklik"]}</span>')
        ot = "Aktif" if d["iha_otonom"] else "Pasif"
        oc = COLORS['success'] if d["iha_otonom"] else COLORS['danger']
        return (f'<span style="color:{COLORS["text_secondary"]}">Otonom</span> '
                f'<span style="color:{oc}">{ot}</span>')

    def add_response_log(self, r):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        st = r.get('sunucusaati', {})
        tc = len(r.get('konumBilgileri', []))
        html = (
            f'<div style="background:{COLORS["bg_card"]};'
            f'border-left:3px solid {COLORS["success"]};'
            f'padding:4px 8px;margin:2px 0;border-radius:3px">'
            f'<span style="color:{COLORS["text_dim"]}">[{ts}]</span> '
            f'<span style="color:{COLORS["success"]};font-weight:bold">[RESPONSE]</span> &nbsp; '
            f'<span style="color:{COLORS["text_secondary"]}">Sunucu:</span> '
            f'<span style="color:{COLORS["accent"]}">'
            f'{st.get("saat",0):02d}:{st.get("dakika",0):02d}:{st.get("saniye",0):02d}</span> &nbsp; '
            f'<span style="color:{COLORS["text_secondary"]}">Takım:</span> '
            f'<span style="color:{COLORS["warning"]};font-weight:bold">{tc}</span></div>'
        )
        self.log_text.append(html); self._scroll()

    def clear_logs(self):
        self.log_text.clear(); self.add_log("Loglar temizlendi", "INFO")

    def export_logs(self):
        fn, _ = QFileDialog.getSaveFileName(self, "Logları Kaydet",
            f"burkut_{datetime.now():%Y%m%d_%H%M%S}.txt","Text (*.txt)")
        if fn:
            try:
                with open(fn,'w',encoding='utf-8') as f:
                    f.write(self.log_text.toPlainText())
                self.add_log(f"Kaydedildi: {fn}", "SUCCESS")
            except Exception as e:
                self.add_log(f"Kayıt hatası: {e}", "ERROR")


class StatusLed(QWidget):
    def __init__(self, label, parent=None):
        super().__init__(parent)
        self._on = False; self._color = COLORS['danger']; self._label = label
        self.setFixedHeight(28)
        lay = QHBoxLayout(self); lay.setContentsMargins(8,2,10,2); lay.setSpacing(6)
        self._dot = QLabel(); self._dot.setFixedSize(10,10)
        self._txt = QLabel(label)
        self._txt.setStyleSheet(f"color:{COLORS['text_secondary']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self._dot); lay.addWidget(self._txt); self._refresh()

    def _refresh(self):
        c = self._color if self._on else COLORS['text_dim']
        self._dot.setStyleSheet(f"background:{c};border-radius:5px;")
        tc = COLORS['text_primary'] if self._on else COLORS['text_secondary']
        self._txt.setStyleSheet(f"color:{tc};font-size:11px;font-weight:bold;background:transparent;")

    def set_state(self, on, color=None, label=None):
        self._on = on; self._color = color or (COLORS['success'] if on else COLORS['danger'])
        if label: self._txt.setText(label); self._refresh()


class TelCard(QWidget):
    def __init__(self, label, unit='', color=None, parent=None):
        super().__init__(parent)
        self._color = color or COLORS['accent']
        self.setStyleSheet(f"""
            background: {COLORS['bg_card']};
            border: 1px solid {COLORS['border']};
            border-bottom: 2px solid {self._color};
            border-radius: 6px;
        """)
        lay = QVBoxLayout(self); lay.setContentsMargins(8,6,8,6); lay.setSpacing(2)
        self._val = QLabel("--")
        self._val.setStyleSheet(f"color:{self._color};font-size:20px;font-weight:bold;background:transparent;border:none;")
        self._val.setAlignment(Qt.AlignCenter)
        self._lbl = QLabel(f"{label} {unit}")
        self._lbl.setStyleSheet(f"color:{COLORS['text_secondary']};font-size:9px;background:transparent;border:none;")
        self._lbl.setAlignment(Qt.AlignCenter)
        lay.addWidget(self._val); lay.addWidget(self._lbl)

    def setValue(self, v): self._val.setText(str(v))
    def setColor(self, c):
        self._color = c
        self._val.setStyleSheet(f"color:{c};font-size:20px;font-weight:bold;background:transparent;border:none;")


# ═══════════════════════════════════════════════════════════════
#  ANA PENCERE
# ═══════════════════════════════════════════════════════════════
class BurkutVTOL(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowFlags(Qt.FramelessWindowHint)
        self._drag_pos = None
        self.client    = None
        self.connected = False

        self.mavlink = MAVLinkConnection()
        self.mavlink.telemetry_received.connect(self.on_mavlink_telemetry)
        self.mavlink.connection_status.connect(self.on_mavlink_connection_status)
        self.mavlink.heartbeat_received.connect(self.on_mavlink_heartbeat)
        self.mavlink_connected = False

        self.yolo_detector = YOLODetector()
        self.yolo_detector.detection_signal.connect(self.on_yolo_detection)
        self.yolo_detector.target_locked.connect(self.on_target_locked)
        self.yolo_detector.target_lost.connect(self.on_target_lost)
        self.yolo_detector.fps_update.connect(self.on_fps_update)
        self.yolo_detector.qr_detected.connect(self.on_qr_detected)
        self.yolo_active = False

        self.heartbeat_count    = 0
        self.server_time        = {}
        self.air_defense_active = False

        # ── Kamikaze zaman takibi ──────────────────────────────
        self.kamikaze_start_time = None   # dalış başlangıç sunucu zamanı
        self.last_qr_text        = None   # okunan QR metni

        self.telemetry_data = {
            'takim_numarasi': 1,
            'iha_enlem': 41.508775, 'iha_boylam': 36.118335,
            'iha_irtifa': 0, 'iha_dikilme': 0, 'iha_yonelme': 0,
            'iha_yatis': 0, 'iha_hiz': 0, 'iha_batarya': 100,
            'iha_otonom': 0, 'iha_kilitlenme': 0,
            'hedef_merkez_x': 0, 'hedef_merkez_y': 0,
            'hedef_genislik': 0, 'hedef_yukseklik': 0
        }

        self.initUI()

        self.log_widget.add_log("BÜRKÜT-SİHA Kontrol İstasyonu başlatıldı", "SUCCESS")
        for avail, name, pkg in [
            (MAVLINK_AVAILABLE, "MAVLink", "pymavlink"),
            (YOLO_AVAILABLE, "YOLO", "ultralytics"),
            (QR_AVAILABLE, "QR Okuma", "pyzbar")]:
            level = "SUCCESS" if avail else "WARNING"
            msg = f"{name} desteği {'aktif' if avail else f'yok – pip install {pkg}'}"
            self.log_widget.add_log(msg, level)

        # Telemetri: 1 Hz (şartname: en az 1 Hz, en fazla 2 Hz)
        self.telemetry_timer = QTimer()
        self.telemetry_timer.timeout.connect(self.send_telemetry)
        self.telemetry_timer.start(1000)

        # HSS koordinatları: 5 saniyede bir çek
        self.hss_timer = QTimer()
        self.hss_timer.timeout.connect(self.fetch_hss_and_qr)
        self.hss_timer.start(5000)

        self.map_timer = QTimer()
        self.map_timer.timeout.connect(self.update_map)
        self.map_timer.start(100)

        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.update_ui)
        self.ui_timer.start(80)

        self.server_clock_timer = QTimer()
        self.server_clock_timer.timeout.connect(self._sync_server_time_to_yolo)
        self.server_clock_timer.start(200)

    # ──────────────────────────────────────────────────────────
    #  YARDIMCI
    # ──────────────────────────────────────────────────────────
    def _current_server_time_dict(self):
        """Anlık sunucu saatini dict olarak döndürür."""
        if self.server_time:
            return self.server_time.copy()
        now = datetime.now()
        return {
            "saat": now.hour, "dakika": now.minute,
            "saniye": now.second, "milisaniye": now.microsecond // 1000
        }

    def _sync_server_time_to_yolo(self):
        if self.server_time:
            ms = self.server_time.get('milisaniye', 0)
            ts = (f"{self.server_time.get('saat',0):02d}:"
                  f"{self.server_time.get('dakika',0):02d}:"
                  f"{self.server_time.get('saniye',0):02d}."
                  f"{ms:03d}")
        else:
            now = datetime.now()
            ts = now.strftime("%H:%M:%S.") + f"{now.microsecond//1000:03d}"
        self.yolo_detector.set_server_time(ts)

    # ──────────────────────────────────────────────────────────
    #  SÜRÜKLEME
    # ──────────────────────────────────────────────────────────
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self._drag_pos = e.globalPos() - self.frameGeometry().topLeft()

    def mouseMoveEvent(self, e):
        if e.buttons() == Qt.LeftButton and self._drag_pos:
            self.move(e.globalPos() - self._drag_pos)

    def mouseReleaseEvent(self, e):
        self._drag_pos = None

    # ──────────────────────────────────────────────────────────
    #  UI İNŞASI
    # ──────────────────────────────────────────────────────────
    def initUI(self):
        self.setWindowTitle('BÜRKÜT-SİHA')
        self.setGeometry(40, 40, 1680, 940)
        self.setStyleSheet(STYLE_SHEET)

        root = QWidget(); root.setStyleSheet(f"background:{COLORS['bg_dark']};")
        self.setCentralWidget(root)
        vlay = QVBoxLayout(root); vlay.setContentsMargins(0,0,0,0); vlay.setSpacing(0)
        vlay.addWidget(self._build_titlebar())
        vlay.addWidget(self._build_statusbar())

        body = QWidget(); body.setStyleSheet(f"background:{COLORS['bg_dark']};")
        blay = QHBoxLayout(body); blay.setContentsMargins(6,6,6,6); blay.setSpacing(6)

        mid = QWidget(); mlay = QVBoxLayout(mid)
        mlay.setContentsMargins(0,0,0,0); mlay.setSpacing(6)

        top_row = QWidget(); tlay = QHBoxLayout(top_row)
        tlay.setContentsMargins(0,0,0,0); tlay.setSpacing(6)
        tlay.addWidget(self._build_map_panel(), 3)
        tlay.addWidget(self._build_camera_panel(), 2)
        mlay.addWidget(top_row, 3)
        mlay.addWidget(self._build_instruments(), 2)

        right = QWidget(); right.setMaximumWidth(370)
        rlay = QVBoxLayout(right); rlay.setContentsMargins(0,0,0,0); rlay.setSpacing(6)
        rlay.addWidget(self._build_control_panel())
        rlay.addWidget(self._build_log_panel(), 2)

        blay.addWidget(mid, 1); blay.addWidget(right)
        vlay.addWidget(body, 1)
        vlay.addWidget(self._build_footer())

    def _build_titlebar(self):
        bar = QWidget(); bar.setFixedHeight(40)
        bar.setStyleSheet(f"""
            background: qlineargradient(x1:0,y1:0,x2:1,y2:0,
              stop:0 {COLORS['bg_panel']}, stop:0.5 {COLORS['bg_card']},
              stop:1 {COLORS['bg_panel']});
            border-bottom: 1px solid {COLORS['border_bright']};
        """)
        lay = QHBoxLayout(bar); lay.setContentsMargins(12,0,8,0)
        logo = QLabel("⬡"); logo.setStyleSheet(f"color:{COLORS['accent']};font-size:20px;background:transparent;")
        lay.addWidget(logo)
        title = QLabel("BÜRKÜT-SİHA  <span style='color:#3D5170;font-size:10px'>KONTROL İSTASYONU</span>")
        title.setStyleSheet(f"color:{COLORS['text_primary']};font-size:14px;font-weight:bold;background:transparent;")
        lay.addWidget(title); lay.addStretch()

        self.led_server   = StatusLed("SUNUCU")
        self.led_mavlink  = StatusLed("PIXHAWK")
        self.led_yolo     = StatusLed("YOLO")
        self.led_kamikaze = StatusLed("KAMİKAZE")
        self.led_ad_zone  = StatusLed("HAV.SAV")
        for w in [self.led_server, self.led_mavlink, self.led_yolo,
                  self.led_kamikaze, self.led_ad_zone]:
            w.setStyleSheet(f"background:{COLORS['bg_card']};border:1px solid {COLORS['border']};border-radius:4px;")
            lay.addWidget(w)
        lay.addSpacing(12)

        for sym, slot, hover in [
            ('—', self.showMinimized, COLORS['warning']),
            ('⊡', self.toggle_max,   COLORS['accent']),
            ('✕', self.close,        COLORS['danger'])]:
            b = QPushButton(sym); b.setFixedSize(28,28)
            b.setStyleSheet(f"""
                QPushButton {{background:{COLORS['bg_card2']};color:{COLORS['text_secondary']};
                border:none;border-radius:4px;font-size:13px;}}
                QPushButton:hover {{background:{hover};color:white;}}""")
            b.clicked.connect(slot); lay.addWidget(b)
        return bar

    def toggle_max(self):
        self.showNormal() if self.isMaximized() else self.showMaximized()

    def _build_statusbar(self):
        bar = QWidget(); bar.setFixedHeight(28)
        bar.setStyleSheet(f"background:{COLORS['bg_panel']};border-bottom:1px solid {COLORS['border']};")
        lay = QHBoxLayout(bar); lay.setContentsMargins(12,0,12,0); lay.setSpacing(20)
        self.time_label = QLabel("--:--:--")
        self.time_label.setStyleSheet(f"color:{COLORS['accent']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self.time_label)
        self.status_label = QLabel("Sistem hazır")
        self.status_label.setStyleSheet(f"color:{COLORS['text_secondary']};font-size:11px;background:transparent;")
        lay.addWidget(self.status_label); lay.addStretch()
        self.fps_label = QLabel("FPS: --")
        self.fps_label.setStyleSheet(f"color:{COLORS['text_dim']};font-size:10px;background:transparent;")
        lay.addWidget(self.fps_label)
        self.mode_label = QLabel("MANUAL | DISARMED")
        self.mode_label.setStyleSheet(f"color:{COLORS['warning']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self.mode_label)
        self.auto_label = QLabel("OTONOM: KAPALI")
        self.auto_label.setStyleSheet(f"color:{COLORS['danger']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self.auto_label)
        self.ad_warn_label = QLabel("")
        self.ad_warn_label.setStyleSheet(f"color:{COLORS['danger']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self.ad_warn_label)
        return bar

    def _build_map_panel(self):
        card = SectionCard("🗺  GPS HARİTA", accent=COLORS['accent'])
        lay  = card.inner_layout()
        tb = QWidget(); tb.setStyleSheet("background:transparent;")
        tl = QHBoxLayout(tb); tl.setContentsMargins(0,0,0,0); tl.setSpacing(6)
        self.map_type_combo = QComboBox()
        self.map_type_combo.addItems(["Street", "Satellite"])
        self.map_type_combo.currentTextChanged.connect(self.change_map_type)
        tl.addWidget(self.map_type_combo)
        for txt, slot, col in [
            ("🎯 Ortala",   self.center_map_on_drone, COLORS['accent']),
            ("🧹 Yolu Sil", self.clear_map_path,      COLORS['accent2']),
            ("➕",          self.zoom_in_map,          COLORS['bg_card2']),
            ("➖",          self.zoom_out_map,         COLORS['bg_card2'])]:
            b = make_btn(txt, col, min_h=24)
            if txt in ("➕","➖"): b.setFixedSize(28,28)
            b.clicked.connect(slot); tl.addWidget(b)
        lay.addWidget(tb)
        self.map_widget = MapWidget()
        self.map_widget.setStyleSheet(f"border:1px solid {COLORS['border']};border-radius:6px;")
        lay.addWidget(self.map_widget)
        return card

    def _build_camera_panel(self):
        card = SectionCard("🎯  YOLO HEDEF TAKİP", accent=COLORS['accent3'])
        lay  = card.inner_layout()
        self.video_widget = VideoWidget()
        lay.addWidget(self.video_widget, 1)

        self.qr_label = QLabel("QR: —")
        self.qr_label.setStyleSheet(f"color:{COLORS['success']};font-size:11px;font-weight:bold;background:transparent;")
        lay.addWidget(self.qr_label)

        bb = QWidget(); bl = QHBoxLayout(bb)
        bl.setContentsMargins(0,0,0,0); bl.setSpacing(6)
        bb.setStyleSheet("background:transparent;")
        b_lock = make_btn("📤 Kilitlenme Gönder", COLORS['success'], min_h=28)
        b_lock.clicked.connect(self.send_lock_info)
        b_kami = make_btn("💥 Kamikaze Gönder", COLORS['danger'], min_h=28)
        b_kami.clicked.connect(self.send_kamikaze_info)
        self.b_kami_mode = make_btn("🎯 Kamikaze Modu", COLORS['accent2'], min_h=28)
        self.b_kami_mode.setCheckable(True)
        self.b_kami_mode.clicked.connect(self.toggle_kamikaze_mode)
        bl.addWidget(b_lock); bl.addWidget(b_kami); bl.addWidget(self.b_kami_mode)
        lay.addWidget(bb)
        return card

    def _build_instruments(self):
        card = SectionCard("📊  UÇUŞ BİLGİLERİ", accent=COLORS['accent2'])
        lay  = card.inner_layout()
        row = QHBoxLayout(); row.setSpacing(8)
        self.speed_gauge   = AnalogGauge("HIZ",    0, 120, "m/s", COLORS['accent'])
        self.alt_gauge     = AnalogGauge("İRTİFA", 0, 500, "m",   COLORS['success'])
        self.battery_gauge = AnalogGauge("BATARYA",0, 100, "%",   COLORS['warning'])
        for g in [self.speed_gauge, self.alt_gauge, self.battery_gauge]:
            g.setMinimumSize(130, 130); row.addWidget(g)
        self.attitude_widget = AttitudeWidget()
        self.attitude_widget.setMinimumSize(160, 160)
        row.addWidget(self.attitude_widget)
        right_col = QVBoxLayout(); right_col.setSpacing(6)
        self.heading_widget = HeadingWidget()
        right_col.addWidget(self.heading_widget)
        cards_grid = QGridLayout(); cards_grid.setSpacing(4)
        self.tel_cards = {}
        fields = [
            ("ENLEM",   "iha_enlem",   "",    COLORS['accent'],   0,0),
            ("BOYLAM",  "iha_boylam",  "",    COLORS['accent'],   0,1),
            ("YÖNELME", "iha_yonelme", "°",   COLORS['accent2'],  1,0),
            ("KİLİTLENME","iha_kilitlenme","",COLORS['danger'],   1,1),
            ("HEDEF X", "hedef_merkez_x","px",COLORS['warning'],  2,0),
            ("HEDEF Y", "hedef_merkez_y","px",COLORS['warning'],  2,1)]
        for lbl, key, unit, col, r, c in fields:
            tc = TelCard(lbl, unit, col); tc.setMinimumWidth(80)
            cards_grid.addWidget(tc, r, c); self.tel_cards[key] = tc
        right_col.addLayout(cards_grid); right_col.addStretch()
        row.addLayout(right_col)
        lay.addLayout(row)
        return card

    def _build_control_panel(self):
        card = SectionCard("⚙  KONTROL", accent=COLORS['accent2'])
        lay  = card.inner_layout()
        tabs = QTabWidget()
        tabs.addTab(self._tab_server(),    "🌐 Sunucu")
        tabs.addTab(self._tab_mavlink(),   "🔗 MAVLink")
        tabs.addTab(self._tab_yolo(),      "🎯 YOLO")
        tabs.addTab(self._tab_map_tools(), "🗺 Harita")
        tabs.addTab(self._tab_ad_zones(),  "⚠ Hava Sav")
        tabs.addTab(self._tab_keys(),      "⌨ Tuşlar")
        lay.addWidget(tabs)
        return card

    def _tab_server(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QFormLayout(w); lay.setContentsMargins(10,10,10,10); lay.setSpacing(8)
        self.server_url = QLineEdit("http://127.0.0.1:5000")
        self.team_no    = QSpinBox(); self.team_no.setRange(1, 99); self.team_no.setValue(1)
        self.username   = QLineEdit("takimkadi")
        self.password   = QLineEdit("takimsifresi")
        self.password.setEchoMode(QLineEdit.Password)
        ls = f"color:{COLORS['text_secondary']};font-size:11px;background:transparent;"
        for lbl, w2 in [("Sunucu:", self.server_url), ("Takım No:", self.team_no),
                         ("Kullanıcı:", self.username), ("Şifre:", self.password)]:
            l = QLabel(lbl); l.setStyleSheet(ls); lay.addRow(l, w2)
        self.connect_btn = make_btn("🔌  Bağlan", COLORS['accent'], min_h=34)
        self.connect_btn.clicked.connect(self.connect_server)
        lay.addRow("", self.connect_btn)
        return w

    def _tab_mavlink(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QVBoxLayout(w); lay.setContentsMargins(10,10,10,10); lay.setSpacing(8)
        frm = QFormLayout(); frm.setSpacing(6)
        self.mavlink_conn_str = QLineEdit("udp:127.0.0.1:14550")
        lbl = QLabel("Bağlantı:"); lbl.setStyleSheet(f"color:{COLORS['text_secondary']};background:transparent;")
        frm.addRow(lbl, self.mavlink_conn_str); lay.addLayout(frm)
        hint = QLabel("UDP: udp:IP:PORT  |  USB: /dev/ttyACM0  |  COM3")
        hint.setStyleSheet(f"color:{COLORS['text_dim']};font-size:9px;background:transparent;")
        lay.addWidget(hint)
        brow = QHBoxLayout(); brow.setSpacing(6)
        self.mavlink_connect_btn = make_btn("🔗 Bağlan", COLORS['accent2'], min_h=30)
        self.mavlink_connect_btn.clicked.connect(self.connect_mavlink)
        self.mavlink_disconnect_btn = make_btn("✖ Kes", COLORS['danger'], min_h=30)
        self.mavlink_disconnect_btn.clicked.connect(self.disconnect_mavlink)
        self.mavlink_disconnect_btn.setEnabled(False)
        brow.addWidget(self.mavlink_connect_btn); brow.addWidget(self.mavlink_disconnect_btn)
        lay.addLayout(brow)
        grp = QGroupBox("Uçuş Kontrolleri"); gl = QVBoxLayout(grp); gl.setSpacing(6)
        mrow = QHBoxLayout(); mrow.addWidget(QLabel("Mod:"))
        self.mode_combo = QComboBox(); self.mode_combo.setEnabled(False)
        self.mode_combo.currentTextChanged.connect(self.change_flight_mode)
        mrow.addWidget(self.mode_combo); gl.addLayout(mrow)
        self.arm_btn     = make_btn("⚡ ARM",    COLORS['success'], min_h=28)
        self.disarm_btn  = make_btn("🔌 DISARM", COLORS['warning'], min_h=28)
        self.takeoff_btn = make_btn("🚁 Kalkış", COLORS['accent'],  min_h=28)
        self.land_btn    = make_btn("🛬 İniş",   COLORS['accent3'], min_h=28)
        self.rtl_btn     = make_btn("🏠 RTL",    COLORS['accent2'], min_h=28)
        self.arm_btn.clicked.connect(self.arm_vehicle)
        self.disarm_btn.clicked.connect(self.disarm_vehicle)
        self.takeoff_btn.clicked.connect(lambda: self.takeoff_vehicle(10))
        self.land_btn.clicked.connect(self.land_vehicle)
        self.rtl_btn.clicked.connect(self.rtl_vehicle)
        for b in [self.arm_btn, self.disarm_btn, self.takeoff_btn, self.land_btn, self.rtl_btn]:
            b.setEnabled(False); gl.addWidget(b)
        lay.addWidget(grp); lay.addStretch()
        return w

    def _tab_yolo(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QVBoxLayout(w); lay.setContentsMargins(10,10,10,10); lay.setSpacing(8)
        frm = QFormLayout(); frm.setSpacing(6)
        self.model_path = QLineEdit("yolov8n.pt")
        self.camera_index = QSpinBox(); self.camera_index.setRange(0,10); self.camera_index.setValue(1)
        self.confidence_spin = QDoubleSpinBox()
        self.confidence_spin.setRange(.1,1.); self.confidence_spin.setValue(.5); self.confidence_spin.setSingleStep(.05)
        self.iou_spin = QDoubleSpinBox()
        self.iou_spin.setRange(.1,1.); self.iou_spin.setValue(.45); self.iou_spin.setSingleStep(.05)
        for lbl, ww in [("Model:", self.model_path),("Kamera ID:", self.camera_index),
                         ("Güven:", self.confidence_spin),("IOU:", self.iou_spin)]:
            l = QLabel(lbl); l.setStyleSheet(f"color:{COLORS['text_secondary']};background:transparent;")
            frm.addRow(l, ww)
        lay.addLayout(frm)
        self.yolo_start_btn = make_btn("▶  YOLO Başlat", COLORS['success'], min_h=34)
        self.yolo_start_btn.clicked.connect(self.start_yolo)
        self.yolo_stop_btn = make_btn("■  YOLO Durdur", COLORS['danger'], min_h=34)
        self.yolo_stop_btn.clicked.connect(self.stop_yolo)
        self.yolo_stop_btn.setEnabled(False)
        lay.addWidget(self.yolo_start_btn); lay.addWidget(self.yolo_stop_btn)
        info = QLabel("OBS kullanımı: OBS > Start Virtual Camera açık olmalı.\n"
                      "Kamera ID genelde 1, 2 veya 3 olur.\n"
                      "Kırmızı dörtgen = Kilitlenme (#FF0000)\n"
                      "%5 boyut kuralı otomatik kontrol\n"
                      "Sunucu saati sağ üst köşede (ms hassasiyeti)\n"
                      "Paket gönderme eşiği: %6+ tavsiye edilir")
        info.setStyleSheet(f"color:{COLORS['text_dim']};font-size:9px;background:transparent;")
        lay.addWidget(info); lay.addStretch()
        return w

    def _tab_map_tools(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QVBoxLayout(w); lay.setContentsMargins(10,10,10,10); lay.setSpacing(8)
        grp1 = QGroupBox("Waypoint Ekle"); g1l = QFormLayout(grp1); g1l.setSpacing(5)
        self.wp_lat = QDoubleSpinBox(); self.wp_lat.setRange(-90,90); self.wp_lat.setDecimals(6)
        self.wp_lat.setValue(41.508775); self.wp_lat.setSingleStep(1e-6)
        self.wp_lon = QDoubleSpinBox(); self.wp_lon.setRange(-180,180); self.wp_lon.setDecimals(6)
        self.wp_lon.setValue(36.118335); self.wp_lon.setSingleStep(1e-6)
        self.wp_alt = QSpinBox(); self.wp_alt.setRange(0,500); self.wp_alt.setValue(50)
        for lbl, ww in [("Enlem:", self.wp_lat),("Boylam:", self.wp_lon),("İrtifa:", self.wp_alt)]:
            l = QLabel(lbl); l.setStyleSheet(f"color:{COLORS['text_secondary']};background:transparent;")
            g1l.addRow(l, ww)
        b_wp = make_btn("➕ Waypoint Ekle", COLORS['accent'], min_h=28)
        b_wp.clicked.connect(self.add_waypoint_to_map)
        g1l.addRow("", b_wp); lay.addWidget(grp1)

        # Uçuş sınırı — koordinat girişi (teknik kontrolde verilecek)
        grp2 = QGroupBox("Uçuş Sınırı (Koordinat Gir)"); g2l = QVBoxLayout(grp2)
        sınır_hint = QLabel("Teknik kontrolde verilen köşe koordinatlarını\ngirin ve 'Uçuş Sınırı Çiz' butonuna basın.")
        sınır_hint.setStyleSheet(f"color:{COLORS['text_dim']};font-size:9px;background:transparent;")
        g2l.addWidget(sınır_hint)
        self.boundary_input = QTextEdit()
        self.boundary_input.setPlaceholderText(
            "Her satıra: lat,lon\nÖrnek:\n41.510,36.115\n41.510,36.122\n41.505,36.122\n41.505,36.115")
        self.boundary_input.setMaximumHeight(90)
        g2l.addWidget(self.boundary_input)
        b_boundary = make_btn("📏 Uçuş Sınırı Çiz", COLORS['warning'], min_h=28)
        b_boundary.clicked.connect(self.draw_flight_boundary_from_input)
        g2l.addWidget(b_boundary); lay.addWidget(grp2)

        b_clr = make_btn("🧹 Haritayı Temizle", COLORS['accent2'], min_h=28)
        b_clr.clicked.connect(self.clear_all_map_items); lay.addWidget(b_clr)
        lay.addStretch()
        return w

    def _tab_ad_zones(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QVBoxLayout(w); lay.setContentsMargins(10,10,10,10); lay.setSpacing(8)
        info = QLabel("Sunucudan HSS bölgeleri otomatik çekilir (5 sn).\n"
                      "Manuel test için aşağıyı kullanın:")
        info.setStyleSheet(f"color:{COLORS['text_secondary']};font-size:10px;background:transparent;")
        lay.addWidget(info)
        grp = QGroupBox("Manuel Test Bölgesi"); gl = QFormLayout(grp); gl.setSpacing(5)
        self.ad_lat    = QDoubleSpinBox(); self.ad_lat.setRange(-90,90); self.ad_lat.setDecimals(5); self.ad_lat.setValue(41.508775)
        self.ad_lon    = QDoubleSpinBox(); self.ad_lon.setRange(-180,180); self.ad_lon.setDecimals(5); self.ad_lon.setValue(36.118335)
        self.ad_radius = QSpinBox(); self.ad_radius.setRange(10, 5000); self.ad_radius.setValue(200)
        self.ad_type   = QComboBox(); self.ad_type.addItems(["Hava Savunma", "Sinyal Karıştırma"])
        for lbl, ww in [("Enlem:", self.ad_lat),("Boylam:", self.ad_lon),
                         ("Yarıçap (m):", self.ad_radius),("Tür:", self.ad_type)]:
            l = QLabel(lbl); l.setStyleSheet(f"color:{COLORS['text_secondary']};background:transparent;")
            gl.addRow(l, ww)
        lay.addWidget(grp)
        b_add = make_btn("⚠ Bölge Ekle", COLORS['danger'], min_h=28)
        b_add.clicked.connect(self.add_manual_ad_zone)
        b_clr = make_btn("🧹 Bölgeleri Temizle", COLORS['accent2'], min_h=28)
        b_clr.clicked.connect(self.clear_ad_zones)
        b_fetch = make_btn("🔄 HSS Şimdi Çek", COLORS['accent'], min_h=28)
        b_fetch.clicked.connect(self.fetch_hss_and_qr)
        lay.addWidget(b_add); lay.addWidget(b_clr); lay.addWidget(b_fetch)
        lay.addStretch()
        return w

    def _tab_keys(self):
        w = QWidget(); w.setStyleSheet(f"background:{COLORS['bg_card']};")
        lay = QVBoxLayout(w); lay.setContentsMargins(10,10,10,10)
        keys = [
            ("↑ / ↓",  "Hız artır / azalt"),
            ("W / S",   "İrtifa artır / azalt"),
            ("A / D",   "Yön sola / sağa"),
            ("Q / E",   "Roll sola / sağa"),
            ("R / F",   "Pitch yukarı / aşağı"),
            ("O",       "Otonom mod geçiş"),
            ("L",       "Manuel hedef kilitle"),
            ("K",       "Kamikaze modu toggle"),
            ("B",       "Batarya azalt (test)")]
        for k, v in keys:
            row = QWidget(); rl = QHBoxLayout(row); rl.setContentsMargins(0,2,0,2)
            kl = QLabel(k)
            kl.setStyleSheet(f"color:{COLORS['accent']};font-weight:bold;font-size:11px;"
                             f"background:{COLORS['bg_card2']};border-radius:3px;padding:2px 6px;")
            kl.setFixedWidth(60)
            vl = QLabel(v); vl.setStyleSheet(f"color:{COLORS['text_secondary']};font-size:11px;background:transparent;")
            rl.addWidget(kl); rl.addWidget(vl); lay.addWidget(row)
        lay.addStretch()
        return w

    def _build_log_panel(self):
        card = SectionCard("📋  SİSTEM LOGLARI", accent=COLORS['text_dim'])
        lay  = card.inner_layout()
        self.log_widget = LogWidget()
        lay.addWidget(self.log_widget)
        return card

    def _build_footer(self):
        bar = QWidget(); bar.setFixedHeight(28)
        bar.setStyleSheet(f"background:{COLORS['bg_panel']};border-top:1px solid {COLORS['border']};")
        lay = QHBoxLayout(bar); lay.setContentsMargins(12,0,12,0)
        lbl = QLabel("BÜRKÜT-SİHA v2.2  |  GPS + YOLO + MAVLink + QR + HSS + Kilitlenme Paketi")
        lbl.setStyleSheet(f"color:{COLORS['text_dim']};font-size:10px;background:transparent;")
        lay.addWidget(lbl); lay.addStretch()
        self.coord_label = QLabel("LAT: --  LON: --")
        self.coord_label.setStyleSheet(f"color:{COLORS['text_dim']};font-size:10px;background:transparent;")
        lay.addWidget(self.coord_label)
        return bar

    # ═══════════════════════════════════════════════════════════
    #  SİNYAL SLOTLARI
    # ═══════════════════════════════════════════════════════════
    def on_yolo_detection(self, frame, detections):
        h, w, ch = frame.shape
        qi = QImage(frame.data, w, h, 3*w, QImage.Format_RGB888).rgbSwapped()
        self.video_widget.setPixmap(QPixmap.fromImage(qi))

    def on_target_locked(self, info):
        td = self.telemetry_data
        td['iha_kilitlenme']  = 1
        td['hedef_merkez_x']  = info.get('center_x', 0)
        td['hedef_merkez_y']  = info.get('center_y', 0)
        td['hedef_genislik']  = info.get('width', 0)
        td['hedef_yukseklik'] = info.get('height', 0)
        pct_info = f" (%W:{info.get('pct_w',0):.1f} %H:{info.get('pct_h',0):.1f})"
        self.log_widget.add_log(
            f"🎯 KİLİTLENDİ: {info['class']} ({info['confidence']:.2f})"
            f" X:{td['hedef_merkez_x']} Y:{td['hedef_merkez_y']}{pct_info}", "YOLO")

    def on_target_lost(self):
        for k in ['iha_kilitlenme','hedef_merkez_x','hedef_merkez_y','hedef_genislik','hedef_yukseklik']:
            self.telemetry_data[k] = 0
        self.log_widget.add_log("❌ Hedef KAYBEDİLDİ", "WARNING")

    def on_fps_update(self, fps):
        self.fps_label.setText(f"FPS: {fps:.1f}")

    def on_qr_detected(self, text):
        """QR kod okundu — kamikaze paketi gönder."""
        self.last_qr_text = text
        self.qr_label.setText(f"QR: {text[:40]}")
        self.log_widget.add_log(f"📷 QR Okundu: {text}", "QR")

        if self.connected and self.client and self.kamikaze_start_time:
            bitis = self._current_server_time_dict()
            threading.Thread(
                target=self._send_kamikaze_packet,
                args=(self.kamikaze_start_time, bitis, text),
                daemon=True
            ).start()

    def on_mavlink_telemetry(self, data):
        td = self.telemetry_data
        td['iha_enlem']   = data['lat']
        td['iha_boylam']  = data['lon']
        td['iha_irtifa']  = data['alt']
        td['iha_yonelme'] = int(data['heading'])
        td['iha_hiz']     = data['groundspeed']
        td['iha_batarya'] = int(data['battery_remaining'])
        td['iha_dikilme'] = data['pitch']
        td['iha_yatis']   = data['roll']
        arm = "ARMED" if data['armed'] else "DISARMED"
        col = COLORS['success'] if data['armed'] else COLORS['danger']
        self.mode_label.setText(f"{data['mode']} | {arm}")
        self.mode_label.setStyleSheet(f"color:{col};font-size:11px;font-weight:bold;background:transparent;")

    def on_mavlink_connection_status(self, connected, msg):
        self.mavlink_connected = connected
        self.led_mavlink.set_state(connected, COLORS['success'] if connected else COLORS['danger'], "PIXHAWK")
        self.log_widget.add_log(msg, "MAVLINK")
        self.mavlink_connect_btn.setEnabled(not connected)
        self.mavlink_disconnect_btn.setEnabled(connected)
        for b in [self.arm_btn, self.disarm_btn, self.takeoff_btn, self.land_btn, self.rtl_btn]:
            b.setEnabled(connected)
        self.mode_combo.setEnabled(connected)
        if connected:
            modes = self.mavlink.get_available_modes()
            self.mode_combo.clear(); self.mode_combo.addItems(modes)
            self.map_widget.set_home_position(
                self.telemetry_data['iha_enlem'], self.telemetry_data['iha_boylam'])

    def on_mavlink_heartbeat(self):
        self.heartbeat_count += 1
        if self.heartbeat_count % 10 == 0:
            self.log_widget.add_log(f"Heartbeat #{self.heartbeat_count}", "DEBUG")

    # ═══════════════════════════════════════════════════════════
    #  UI GÜNCELLEME
    # ═══════════════════════════════════════════════════════════
    def update_map(self):
        td = self.telemetry_data
        self.map_widget.update_position(
            td['iha_enlem'], td['iha_boylam'],
            td['iha_yonelme'], td['iha_irtifa'], td['iha_hiz'])

    def update_ui(self):
        td = self.telemetry_data
        self.time_label.setText(datetime.now().strftime("%H:%M:%S"))
        on = td['iha_otonom'] == 1
        self.auto_label.setText(f"OTONOM: {'AKTİF' if on else 'KAPALI'}")
        self.auto_label.setStyleSheet(
            f"color:{COLORS['success'] if on else COLORS['danger']};"
            "font-size:11px;font-weight:bold;background:transparent;")
        self.speed_gauge.setValue(td['iha_hiz'])
        self.alt_gauge.setValue(td['iha_irtifa'])
        bat = td['iha_batarya']
        self.battery_gauge.setValue(bat)
        self.battery_gauge.color = (COLORS['danger'] if bat<20 else
                                    COLORS['warning'] if bat<50 else COLORS['success'])
        self.attitude_widget.setAngles(td['iha_dikilme'], td['iha_yatis'], td['iha_yonelme'])
        self.heading_widget.setHeading(td['iha_yonelme'])
        self.tel_cards['iha_enlem'].setValue(f"{td['iha_enlem']:.4f}")
        self.tel_cards['iha_boylam'].setValue(f"{td['iha_boylam']:.4f}")
        self.tel_cards['iha_yonelme'].setValue(f"{td['iha_yonelme']}°")
        lock = td['iha_kilitlenme']
        self.tel_cards['iha_kilitlenme'].setValue("AKTİF" if lock else "PASİF")
        self.tel_cards['iha_kilitlenme'].setColor(COLORS['success'] if lock else COLORS['danger'])
        self.tel_cards['hedef_merkez_x'].setValue(td['hedef_merkez_x'])
        self.tel_cards['hedef_merkez_y'].setValue(td['hedef_merkez_y'])
        self.coord_label.setText(
            f"LAT: {td['iha_enlem']:.5f}  LON: {td['iha_boylam']:.5f}  ALT: {td['iha_irtifa']:.1f}m")

    # ═══════════════════════════════════════════════════════════
    #  KONTROL AKSIYONLARI
    # ═══════════════════════════════════════════════════════════
    def connect_server(self):
        try:
            self.log_widget.add_log("Sunucuya bağlanılıyor...", "INFO")
            self.client = SavasanIHAClient(
                self.server_url.text(), self.username.text(), self.password.text())
            if self.client.giris_yap():
                # Takım numarasını arayüzden al
                self.telemetry_data['takim_numarasi'] = self.team_no.value()
                self.connected = True
                self.led_server.set_state(True, COLORS['success'], "SUNUCU")
                self.connect_btn.setText("✓ Bağlandı"); self.connect_btn.setEnabled(False)
                self.log_widget.add_log(
                    f"Sunucu bağlantısı OK | Takım #{self.team_no.value()}", "SUCCESS")
                self.status_label.setText("Bağlantı kuruldu")
                # İlk bağlantıda HSS ve QR bilgisini hemen çek
                self.fetch_hss_and_qr()
            else:
                self.log_widget.add_log("Kimlik doğrulama hatası", "ERROR")
        except Exception as e:
            self.log_widget.add_log(f"Bağlantı hatası: {e}", "ERROR")

    def send_telemetry(self):
        if not self.connected or not self.client: return
        try:
            td  = self.telemetry_data
            tel = TelemetriPaketi.olustur(**td)
            self.log_widget.add_telemetry_log(td)
            resp = self.client.telemetri_gonder(tel)
            if resp:
                self.log_widget.add_response_log(resp)
                tc = len(resp.get('konumBilgileri', []))
                self.status_label.setText(f"Telemetri gönderildi – {tc} takım")

                if 'sunucusaati' in resp:
                    self.server_time = resp['sunucusaati']

                rivals = resp.get('konumBilgileri', [])
                if rivals:
                    self.map_widget.update_rival_positions(rivals)

                # HSS bölgelerini telemetri cevabından da işle
                ad_zones = resp.get('hava_savunma_bölgeleri',
                           resp.get('havaSavunmaBolgeleri', []))
                if ad_zones:
                    self._process_server_ad_zones(ad_zones)

        except Exception as e:
            self.log_widget.add_log(f"Telemetri hatası: {e}", "ERROR")

    def fetch_hss_and_qr(self):
        """
        Sunucudan HSS koordinatlarını ve QR hedef konumunu çeker.
        5 saniyede bir otomatik çağrılır; ayrıca manuel butonla da tetiklenebilir.
        """
        if not self.connected or not self.client:
            return

        def _fetch():
            # HSS
            try:
                hss_resp = self.client.hss_koordinatlari_al()
                if hss_resp:
                    zones_raw = hss_resp.get('hss_koordinat_bilgileri', [])
                    if zones_raw:
                        zones = []
                        for z in zones_raw:
                            zones.append({
                                'lat':    z.get('hssEnlem', 0),
                                'lon':    z.get('hssBoylam', 0),
                                'radius': z.get('hssYaricap', 100),
                                'type':   'Hava Savunma'
                            })
                        # GUI güncellemeleri ana thread'de yapılmalı
                        QMetaObject.invokeMethod(
                            self, "_apply_hss_zones",
                            Qt.QueuedConnection,
                            Q_ARG(str, json.dumps(zones)))
            except Exception as e:
                print(f"HSS fetch hatası: {e}")

            # QR koordinatı
            try:
                qr_resp = self.client.qr_koordinati_al()
                if qr_resp:
                    lat = qr_resp.get('qrEnlem', 0)
                    lon = qr_resp.get('qrBoylam', 0)
                    if lat and lon:
                        QMetaObject.invokeMethod(
                            self, "_apply_qr_target",
                            Qt.QueuedConnection,
                            Q_ARG(float, lat),
                            Q_ARG(float, lon))
            except Exception as e:
                print(f"QR fetch hatası: {e}")

        threading.Thread(target=_fetch, daemon=True).start()

    @pyqtSlot(str)
    def _apply_hss_zones(self, zones_json: str):
        """Ana thread'de HSS bölgelerini uygula."""
        zones = json.loads(zones_json)
        self._process_server_ad_zones(zones)

    @pyqtSlot(float, float)
    def _apply_qr_target(self, lat: float, lon: float):
        """Ana thread'de QR hedef konumunu haritaya ekle."""
        self.map_widget.set_qr_target(lat, lon)
        self.log_widget.add_log(f"📦 QR Hedef: {lat:.6f}, {lon:.6f}", "INFO")

    def _process_server_ad_zones(self, zones_raw):
        zones = []
        for z in zones_raw:
            zones.append({
                'lat':    z.get('hssEnlem', z.get('enlem', z.get('lat', 0))),
                'lon':    z.get('hssBoylam', z.get('boylam', z.get('lon', 0))),
                'radius': z.get('hssYaricap', z.get('yaricap', z.get('radius', 200))),
                'type':   z.get('tur', z.get('type', 'Hava Savunma'))
            })
        if zones:
            self.map_widget.update_air_defense_zones(zones)
            self.air_defense_active = True
            self.led_ad_zone.set_state(True, COLORS['danger'], "HAV.SAV")
            self.ad_warn_label.setText(f"⚠ {len(zones)} HAV.SAV AKTİF")
            self.log_widget.add_log(f"⚠ {len(zones)} hava savunma bölgesi aktif!", "WARNING")
        else:
            # Sunucu boş liste döndürdüyse bölgeleri temizle
            self.map_widget.update_air_defense_zones([])
            self.led_ad_zone.set_state(False, color=COLORS['text_dim'], label="HAV.SAV")
            self.ad_warn_label.setText("")

    def add_manual_ad_zone(self):
        zone = [{
            'lat': self.ad_lat.value(),
            'lon': self.ad_lon.value(),
            'radius': self.ad_radius.value(),
            'type': self.ad_type.currentText()
        }]
        self.map_widget.update_air_defense_zones(zone)
        self.led_ad_zone.set_state(True, COLORS['danger'], "HAV.SAV")
        self.ad_warn_label.setText("⚠ HAV.SAV AKTİF")
        self.log_widget.add_log(
            f"⚠ Manuel HSS: {self.ad_lat.value():.5f}, "
            f"{self.ad_lon.value():.5f}, r={self.ad_radius.value()}m", "WARNING")

    def clear_ad_zones(self):
        self.map_widget.update_air_defense_zones([])
        self.led_ad_zone.set_state(False, color=COLORS['text_dim'], label="HAV.SAV")
        self.ad_warn_label.setText("")
        self.log_widget.add_log("Hava savunma bölgeleri temizlendi", "INFO")

    def send_lock_info(self):
        """
        Kilitlenme paketini sunucuya gönderir.
        Şartname: kilitlenme bitişinden en geç 2 saniye içinde gönderilmeli.
        """
        if not self.connected:
            QMessageBox.warning(self, "Uyarı", "Önce sunucuya bağlanın!"); return
        if not self.telemetry_data['iha_kilitlenme']:
            QMessageBox.information(self, "Bilgi", "Aktif kilitlenme yok!"); return

        otonom = bool(self.telemetry_data.get('iha_otonom', 0))
        bitis  = self._current_server_time_dict()

        def _send():
            ok = self.client.kilitlenme_bilgisi_gonder(bitis, otonom)
            level = "SUCCESS" if ok else "ERROR"
            msg   = (f"✅ Kilitlenme paketi gönderildi ({'Otonom' if otonom else 'Manuel'})"
                     if ok else "❌ Kilitlenme paketi gönderilemedi")
            QMetaObject.invokeMethod(
                self.log_widget, "add_log",
                Qt.QueuedConnection,
                Q_ARG(str, msg), Q_ARG(str, level))

        threading.Thread(target=_send, daemon=True).start()

    def send_kamikaze_info(self):
        """Manuel kamikaze paketi gönder butonu."""
        if not self.connected:
            QMessageBox.warning(self, "Uyarı", "Önce sunucuya bağlanın!"); return
        if not self.last_qr_text:
            QMessageBox.information(self, "Bilgi", "Önce QR kod okuyun!"); return

        r = QMessageBox.question(self, "Kamikaze",
            f"QR: '{self.last_qr_text}'\nKamikaze paketi gönderilsin mi?",
            QMessageBox.Yes|QMessageBox.No, QMessageBox.No)
        if r == QMessageBox.Yes:
            bitis = self._current_server_time_dict()
            start = self.kamikaze_start_time or bitis
            threading.Thread(
                target=self._send_kamikaze_packet,
                args=(start, bitis, self.last_qr_text),
                daemon=True
            ).start()

    def _send_kamikaze_packet(self, baslangic, bitis, qr_text):
        """Arka planda kamikaze paketi gönderir."""
        ok = self.client.kamikaze_bilgisi_gonder(baslangic, bitis, qr_text)
        level = "SUCCESS" if ok else "ERROR"
        msg   = (f"✅ Kamikaze paketi gönderildi (QR: {qr_text[:20]})"
                 if ok else "❌ Kamikaze paketi gönderilemedi")
        QMetaObject.invokeMethod(
            self.log_widget, "add_log",
            Qt.QueuedConnection,
            Q_ARG(str, msg), Q_ARG(str, level))
        if ok:
            self.kamikaze_start_time = None  # sıfırla

    def toggle_kamikaze_mode(self):
        active = self.b_kami_mode.isChecked()
        self.yolo_detector.set_kamikaze_mode(active)
        self.led_kamikaze.set_state(active, COLORS['danger'] if active else COLORS['text_dim'], "KAMİKAZE")
        if active:
            # Dalış başlangıç zamanını kaydet
            self.kamikaze_start_time = self._current_server_time_dict()
            self.last_qr_text = None
            if not QR_AVAILABLE:
                self.log_widget.add_log("pyzbar yüklü değil! pip install pyzbar", "WARNING")
            self.log_widget.add_log(
                f"🎯 Kamikaze QR tarama modu AKTİF | Dalış başlangıç: "
                f"{self.kamikaze_start_time.get('saat',0):02d}:"
                f"{self.kamikaze_start_time.get('dakika',0):02d}:"
                f"{self.kamikaze_start_time.get('saniye',0):02d}", "KAMIKAZE")
        else:
            self.qr_label.setText("QR: —")
            self.log_widget.add_log("Kamikaze QR tarama modu kapatıldı", "INFO")

    def connect_mavlink(self):
        if not MAVLINK_AVAILABLE:
            QMessageBox.warning(self, "Uyarı", "pymavlink yüklü değil!\npip install pymavlink"); return
        cs = self.mavlink_conn_str.text()
        self.log_widget.add_log(f"Pixhawk bağlantısı: {cs}", "MAVLINK")
        threading.Thread(target=lambda: self.mavlink.connect(cs), daemon=True).start()

    def disconnect_mavlink(self):
        self.mavlink.disconnect()
        self.log_widget.add_log("Pixhawk bağlantısı kesildi", "MAVLINK")

    def arm_vehicle(self):
        ok = self.mavlink.arm()
        self.log_widget.add_log("ARM komutu gönderildi" if ok else "ARM hatası","MAVLINK" if ok else "ERROR")

    def disarm_vehicle(self):
        ok = self.mavlink.disarm()
        self.log_widget.add_log("DISARM komutu gönderildi" if ok else "DISARM hatası","MAVLINK" if ok else "ERROR")

    def takeoff_vehicle(self, alt):
        ok = self.mavlink.takeoff(alt)
        self.log_widget.add_log(f"Kalkış: {alt}m" if ok else "Kalkış hatası","MAVLINK" if ok else "ERROR")

    def land_vehicle(self):
        ok = self.mavlink.land()
        self.log_widget.add_log("İniş komutu" if ok else "İniş hatası","MAVLINK" if ok else "ERROR")

    def rtl_vehicle(self):
        ok = self.mavlink.return_to_launch()
        self.log_widget.add_log("RTL aktif" if ok else "RTL hatası","MAVLINK" if ok else "ERROR")

    def change_flight_mode(self, mode):
        if mode and self.mavlink_connected:
            ok = self.mavlink.set_mode(mode)
            self.log_widget.add_log(f"Mod: {mode}" if ok else f"Mod hatası: {mode}","MAVLINK" if ok else "ERROR")

    def start_yolo(self):
        if not YOLO_AVAILABLE:
            QMessageBox.warning(self, "Uyarı", "ultralytics yüklü değil!\npip install ultralytics"); return

        mp = self.model_path.text().strip()
        self.log_widget.add_log(f"Model yükleniyor: {mp}", "YOLO")

        if not self.yolo_detector.load_model(mp):
            self.log_widget.add_log(f"Model yükleme hatası: {mp}", "ERROR"); return

        self.yolo_detector.confidence_threshold = self.confidence_spin.value()
        self.yolo_detector.iou_threshold        = self.iou_spin.value()

        cam = self.camera_index.value()
        self.log_widget.add_log(
            f"Kamera açılıyor: ID={cam} | OBS Virtual Camera için genelde 1/2/3 denenir",
            "YOLO"
        )

        if not self.yolo_detector.start_camera(cam):
            available = self.yolo_detector.find_available_cameras(10)
            self.log_widget.add_log(
                f"Kamera hatası: {cam}. Bulunan kamera ID'leri: {available}. "
                "OBS'de Start Virtual Camera açık mı kontrol edin.",
                "ERROR"
            )
            return

        if not self.yolo_detector.start_detection():
            self.log_widget.add_log("Algılama başlatılamadı", "ERROR"); return

        self.yolo_active = True
        self.led_yolo.set_state(True, COLORS['success'], "YOLO")
        self.yolo_start_btn.setEnabled(False); self.yolo_stop_btn.setEnabled(True)
        self.log_widget.add_log(
            f"YOLO hedef takip aktif — kamera ID={cam}, kırmızı dörtgen, %5 kural, sunucu saati overlay",
            "SUCCESS"
        )

    def stop_yolo(self):
        self.yolo_detector.stop_detection()
        self.yolo_active = False
        self.led_yolo.set_state(False, color=COLORS['danger'], label="YOLO")
        self.yolo_start_btn.setEnabled(True); self.yolo_stop_btn.setEnabled(False)
        self.video_widget.clear(); self.video_widget.setText("📷  Kamera Bekleniyor")
        self.log_widget.add_log("YOLO durduruldu", "WARNING")

    def change_map_type(self, t):
        self.map_widget.page().runJavaScript(
            f"setMapType('{'satellite' if t=='Satellite' else 'street'}');")

    def center_map_on_drone(self): self.map_widget.center_on_drone()
    def clear_map_path(self):      self.map_widget.clear_path()
    def zoom_in_map(self):         self.map_widget.zoom_in()
    def zoom_out_map(self):        self.map_widget.zoom_out()

    def add_waypoint_to_map(self):
        lat, lon, alt = self.wp_lat.value(), self.wp_lon.value(), self.wp_alt.value()
        self.map_widget.add_waypoint(lat, lon, alt)
        self.log_widget.add_log(f"WP eklendi: {lat:.6f},{lon:.6f} @{alt}m", "SUCCESS")

    def draw_flight_boundary_from_input(self):
        """
        Uçuş sınırı koordinat kutusundan polygon çizer.
        Teknik kontrolde verilen gerçek koordinatları buraya girin.
        """
        text = self.boundary_input.toPlainText().strip()
        if not text:
            self.log_widget.add_log("Uçuş sınırı koordinatları boş!", "WARNING"); return
        coords = []
        try:
            for line in text.splitlines():
                line = line.strip()
                if not line: continue
                lat_str, lon_str = line.split(',')
                coords.append([float(lat_str.strip()), float(lon_str.strip())])
        except Exception as e:
            self.log_widget.add_log(f"Koordinat parse hatası: {e}", "ERROR"); return
        if len(coords) < 3:
            self.log_widget.add_log("En az 3 köşe noktası gerekli!", "WARNING"); return
        self.map_widget.set_flight_boundary(coords)
        self.log_widget.add_log(f"Uçuş sınırı çizildi ({len(coords)} köşe)", "SUCCESS")

    def draw_sample_geofence(self):
        lat = self.telemetry_data['iha_enlem']; lon = self.telemetry_data['iha_boylam']
        d = 0.001
        self.map_widget.set_geofence([
            [lat+d,lon+d],[lat+d,lon-d],[lat-d,lon-d],[lat-d,lon+d]])
        self.log_widget.add_log("Geofence çizildi", "SUCCESS")

    def clear_all_map_items(self):
        self.map_widget.clear_waypoints()
        self.map_widget.clear_path()
        self.map_widget.set_geofence([])
        self.map_widget.update_air_defense_zones([])
        self.log_widget.add_log("Harita temizlendi", "INFO")

    def keyPressEvent(self, event):
        if self.mavlink_connected or self.yolo_active: return
        td  = self.telemetry_data; key = event.key()
        step_map = {
            Qt.Key_T:   ('iha_hiz',      5, 0, 120),
            Qt.Key_Y: ('iha_hiz',     -5, 0, 120),
            Qt.Key_W:    ('iha_irtifa',  10, 0, 500),
            Qt.Key_S:    ('iha_irtifa', -10, 0, 500),
            Qt.Key_Q:    ('iha_yatis',   -5,-45, 45),
            Qt.Key_E:    ('iha_yatis',    5,-45, 45),
            Qt.Key_R:    ('iha_dikilme',  5,-45, 45),
            Qt.Key_F:    ('iha_dikilme', -5,-45, 45),
            Qt.Key_B:    ('iha_batarya', -5,  0, 100)}
        if key in step_map:
            k,d,mn,mx = step_map[key]
            td[k] = max(mn, min(mx, td[k]+d))
            self.log_widget.add_log(f"{k}: {td[k]}", "DEBUG")
        elif key in (Qt.Key_A, Qt.Key_D):
            td['iha_yonelme'] = (td['iha_yonelme'] + (-10 if key==Qt.Key_A else 10)) % 360
        elif key == Qt.Key_O:
            td['iha_otonom'] ^= 1
            self.log_widget.add_log(f"Otonom: {'AKTİF' if td['iha_otonom'] else 'PASİF'}", "WARNING")
        elif key == Qt.Key_L:
            td['iha_kilitlenme'] ^= 1
            if td['iha_kilitlenme']:
                import random
                td.update({'hedef_merkez_x': random.randint(200,600),
                           'hedef_merkez_y': random.randint(150,450),
                           'hedef_genislik': random.randint(80,150),
                           'hedef_yukseklik':random.randint(60,120)})
            else:
                for k in ['hedef_merkez_x','hedef_merkez_y','hedef_genislik','hedef_yukseklik']:
                    td[k] = 0
        elif key == Qt.Key_K:
            self.b_kami_mode.setChecked(not self.b_kami_mode.isChecked())
            self.toggle_kamikaze_mode()

        if td['iha_hiz'] > 0:
            rad = math.radians(td['iha_yonelme']); dlt = td['iha_hiz'] * 0.00001
            td['iha_enlem']  += dlt * math.cos(rad)
            td['iha_boylam'] += dlt * math.sin(rad)

    def closeEvent(self, event):
        if self.yolo_active: self.yolo_detector.stop_detection()
        if self.mavlink_connected: self.mavlink.disconnect()
        if self.connected:
            r = QMessageBox.question(self,'Çıkış',
                'Sunucu bağlantısı aktif. Çıkmak istiyor musunuz?',
                QMessageBox.Yes|QMessageBox.No, QMessageBox.No)
            if r != QMessageBox.Yes:
                event.ignore(); return
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setFont(QFont("Segoe UI", 9))
    w = BurkutVTOL()
    w.show()
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()