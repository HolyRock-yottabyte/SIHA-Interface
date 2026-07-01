#!/usr/bin/env python3
"""
BÜRKÜT-VTOL YER İSTASYONU
PC üzerinde çalışır - İHA'dan veri alır, görüntüler, komut gönderir
"""

import sys
import math
import json
import threading
import time
import socket
import struct
import cv2
import numpy as np
import os
from datetime import datetime

from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from PyQt5.QtWebEngineWidgets import QWebEngineView

try:
    from pymavlink import mavutil
    MAVLINK_OK = True
except ImportError:
    MAVLINK_OK = False

try:
    from transmit import SavasanIHAClient, TelemetriPaketi
    TRANSMIT_OK = True
except ImportError:
    TRANSMIT_OK = False

# ═══════════════════════════════════════════════════════════════
#  RENK PALETİ
# ═══════════════════════════════════════════════════════════════
C = {
    'bg':        '#070B14',
    'panel':     '#0C1220',
    'card':      '#111828',
    'card2':     '#162035',
    'border':    '#1C2B45',
    'border2':   '#243560',
    'accent':    '#00C8F0',
    'accent2':   '#6C25E8',
    'accent3':   '#F05A28',
    'ok':        '#00E87A',
    'warn':      '#F0A800',
    'danger':    '#F02848',
    'txt':       '#DCF0FF',
    'txt2':      '#6888A8',
    'txt3':      '#2A4060',
}

# ═══════════════════════════════════════════════════════════════
#  YARDIMCI FONKSİYONLAR
# ═══════════════════════════════════════════════════════════════
def btn(text, color, hover=None, h=30, w=None, r=6):
    b = QPushButton(text)
    hc = hover or color
    s = f"""
        QPushButton {{
            background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                stop:0 {color}CC, stop:1 {color}77);
            color: white; border: 1px solid {color}66;
            border-radius: {r}px; padding: 4px 12px;
            font-size: 11px; font-weight: bold;
            min-height: {h}px;
        }}
        QPushButton:hover {{
            background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                stop:0 {hc}FF, stop:1 {hc}BB);
            border: 1px solid {hc};
        }}
        QPushButton:pressed  {{ background: {color}44; }}
        QPushButton:disabled {{
            background: {C['panel']};
            color: {C['txt3']};
            border: 1px solid {C['border']};
        }}
    """
    b.setStyleSheet(s)
    if w: b.setFixedWidth(w)
    return b


def lbl(text, color=None, size=11, bold=False):
    l = QLabel(text)
    c = color or C['txt2']
    l.setStyleSheet(
        f"color:{c}; font-size:{size}px;"
        f"font-weight:{'bold' if bold else 'normal'};"
        "background:transparent;")
    return l


def sep():
    """Yatay ayraç"""
    w = QFrame()
    w.setFrameShape(QFrame.HLine)
    w.setStyleSheet(f"color:{C['border2']};")
    return w


def card(title='', accent=None):
    """Başlıklı kart widget'ı döndürür (frame, layout)"""
    ac  = accent or C['accent']
    frm = QFrame()
    frm.setStyleSheet(f"""
        QFrame {{
            background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                stop:0 {C['card']}F8, stop:1 {C['panel']}F8);
            border: 1px solid {C['border2']};
            border-top: 2px solid {ac};
            border-radius: 8px;
        }}
    """)
    lay = QVBoxLayout(frm)
    lay.setContentsMargins(8, 6, 8, 8)
    lay.setSpacing(5)
    if title:
        h = QWidget()
        h.setStyleSheet("background:transparent;border:none;")
        hl = QHBoxLayout(h)
        hl.setContentsMargins(0, 0, 0, 2)
        dot = QLabel("●")
        dot.setStyleSheet(
            f"color:{ac};font-size:7px;"
            "background:transparent;border:none;")
        tl = QLabel(title)
        tl.setStyleSheet(
            f"color:{ac};font-size:11px;"
            "font-weight:bold;background:transparent;"
            "border:none;")
        hl.addWidget(dot)
        hl.addWidget(tl)
        hl.addStretch()
        lay.addWidget(h)
    return frm, lay


# ═══════════════════════════════════════════════════════════════
#  VİDEO ALICI (UDP Stream)
# ═══════════════════════════════════════════════════════════════
class VideoAlici(QObject):
    """
    İHA'dan gelen UDP video stream'i alır.
    Her kareyi sinyal ile UI'ye iletir.
    """
    kare_geldi = pyqtSignal(np.ndarray)
    durum_degisti = pyqtSignal(bool, str)

    def __init__(self, port=5600):
        super().__init__()
        self.port     = port
        self.running  = False
        self._thread  = None
        self._sock    = None
        self.fps      = 0.0
        self._cnt     = 0
        self._t0      = time.time()

    def baslat(self):
        try:
            self._sock = socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(
                socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind(('0.0.0.0', self.port))
            self._sock.settimeout(2.0)
            self.running = True
            self._thread = threading.Thread(
                target=self._dongu,
                name="VideoAlici",
                daemon=True)
            self._thread.start()
            self.durum_degisti.emit(
                True, f"Video port {self.port} dinleniyor")
        except Exception as e:
            self.durum_degisti.emit(False, f"Video soketi hatası: {e}")

    def durdur(self):
        self.running = False
        if self._sock:
            self._sock.close()

    def _dongu(self):
        tampon = {}   # parçalı paket birleştirme

        while self.running:
            try:
                data, _ = self._sock.recvfrom(65535)

                # Parçasız tek paket (küçük kare)
                if len(data) < 6:
                    continue

                # Parçalı mı? (başlık: HHH = 6 byte)
                try:
                    idx, toplam, uzunluk = struct.unpack(
                        '!HHH', data[:6])
                    parca = data[6:]

                    if toplam == 1:
                        # Tek parça
                        kare = self._decode(data)
                    else:
                        # Birden fazla parça
                        anahtar = (idx, toplam)
                        tampon[idx] = parca
                        if len(tampon) == toplam:
                            tam = b''.join(
                                tampon[i]
                                for i in range(toplam))
                            kare = self._decode(tam)
                            tampon.clear()
                        else:
                            continue
                except struct.error:
                    # Başlıksız ham JPEG
                    kare = self._decode(data)

                if kare is not None:
                    self.kare_geldi.emit(kare)
                    self._cnt += 1
                    if self._cnt % 30 == 0:
                        self.fps = self._cnt / (
                            time.time() - self._t0)

            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"Video alım hatası: {e}")

    def _decode(self, data):
        try:
            buf = np.frombuffer(data, dtype=np.uint8)
            return cv2.imdecode(buf, cv2.IMREAD_COLOR)
        except:
            return None


# ═══════════════════════════════════════════════════════════════
#  MAVLink PROXY (İHA'ya komut ilet)
# ═══════════════════════════════════════════════════════════════
class MAVLinkProxy(QObject):
    """
    Yer istasyonundan İHA'daki Pixhawk'a
    UDP üzerinden MAVLink komutu gönderir.
    """
    durum_degisti = pyqtSignal(bool, str)
    telemetri_geldi = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.conn      = None
        self.running   = False
        self._thread   = None
        self.connected = False
        self.last_data = {
            'lat': 0, 'lon': 0, 'alt': 0,
            'heading': 0, 'groundspeed': 0,
            'roll': 0, 'pitch': 0, 'yaw': 0,
            'battery': 100, 'armed': False,
            'mode': 'UNKNOWN', 'gps_fix': 0,
            'satellites': 0,
        }

    def baglan(self, cs: str):
        if not MAVLINK_OK:
            self.durum_degisti.emit(
                False, "pymavlink yüklü değil")
            return
        threading.Thread(
            target=self._baglan_thread,
            args=(cs,), daemon=True).start()

    def _baglan_thread(self, cs):
        try:
            self.conn = mavutil.mavlink_connection(cs)
            self.durum_degisti.emit(
                False, "Heartbeat bekleniyor...")
            msg = self.conn.wait_heartbeat(timeout=8)
            if msg:
                self.connected = self.running = True
                self._thread = threading.Thread(
                    target=self._oku,
                    name="MAVProxy-Okuyucu",
                    daemon=True)
                self._thread.start()
                self.durum_degisti.emit(
                    True,
                    f"Bağlandı SysID="
                    f"{msg.get_srcSystem()}")
            else:
                self.durum_degisti.emit(
                    False, "Heartbeat alınamadı")
        except Exception as e:
            self.durum_degisti.emit(False, f"Hata: {e}")

    def _oku(self):
        while self.running:
            try:
                msg = self.conn.recv_match(
                    blocking=True, timeout=1)
                if msg:
                    self._isle(msg)
            except Exception as e:
                print(f"MAVProxy okuma: {e}")
                time.sleep(0.1)

    def _isle(self, msg):
        t = msg.get_type()
        if t == 'HEARTBEAT':
            self.last_data['armed'] = bool(
                msg.base_mode &
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.last_data['mode'] = \
                mavutil.mode_string_v10(msg)
        elif t == 'GLOBAL_POSITION_INT':
            self.last_data.update({
                'lat':         msg.lat / 1e7,
                'lon':         msg.lon / 1e7,
                'alt':         msg.relative_alt / 1000.,
                'heading':     msg.hdg / 100.,
                'groundspeed': math.sqrt(
                    msg.vx**2 + msg.vy**2) / 100.,
            })
        elif t == 'ATTITUDE':
            self.last_data.update({
                'roll':  math.degrees(msg.roll),
                'pitch': math.degrees(msg.pitch),
                'yaw':   math.degrees(msg.yaw),
            })
        elif t == 'SYS_STATUS':
            self.last_data['battery'] = \
                msg.battery_remaining
        elif t == 'GPS_RAW_INT':
            self.last_data['gps_fix']      = msg.fix_type
            self.last_data['satellites']   = \
                msg.satellites_visible
        self.telemetri_geldi.emit(self.last_data.copy())

    def _komut(self, cmd_id, *p):
        if not self.connected or not self.conn:
            return False
        try:
            pp = list(p) + [0]*(7-len(p))
            self.conn.mav.command_long_send(
                self.conn.target_system,
                self.conn.target_component,
                cmd_id, 0,
                pp[0],pp[1],pp[2],pp[3],
                pp[4],pp[5],pp[6])
            return True
        except Exception as e:
            print(f"Komut hatası: {e}")
            return False

    def arm(self):
        return self._komut(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,1)
    def disarm(self):
        return self._komut(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,0)
    def kalkat(self, alt):
        return self._komut(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,0,0,0,0,0,alt)
    def in_yap(self):
        return self._komut(
            mavutil.mavlink.MAV_CMD_NAV_LAND)
    def rtl(self):
        return self.mod_degistir('RTL')
    def mod_degistir(self, mod):
        if not self.connected: return False
        mid = self.conn.mode_mapping().get(mod.upper())
        if mid is None: return False
        self.conn.mav.set_mode_send(
            self.conn.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mid)
        return True
    def konuma_git(self, lat, lon, alt):
        if not self.connected: return False
        self.conn.mav.mission_item_send(
            self.conn.target_system,
            self.conn.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2,0,0,0,0,0, lat, lon, alt)
        return True
    def modlar(self):
        if not self.connected: return []
        return list(self.conn.mode_mapping().keys())
    def kes(self):
        self.running = self.connected = False
        if self.conn: self.conn.close()
        self.durum_degisti.emit(False, "Bağlantı kesildi")


# ═══════════════════════════════════════════════════════════════
#  SUNUCU İSTEMCİSİ (diğer takımları izle)
# ═══════════════════════════════════════════════════════════════
class SunucuIstemcisi(QObject):
    veri_geldi   = pyqtSignal(dict)
    durum_degisti= pyqtSignal(bool, str)

    def __init__(self):
        super().__init__()
        self.client   = None
        self.running  = False
        self._thread  = None
        self.connected= False

    def baglan(self, url, kadi, sifre):
        threading.Thread(
            target=self._baglan_thread,
            args=(url, kadi, sifre),
            daemon=True).start()

    def _baglan_thread(self, url, kadi, sifre):
        try:
            if not TRANSMIT_OK:
                self.durum_degisti.emit(
                    False, "transmit.py yok"); return
            self.client = SavasanIHAClient(url, kadi, sifre)
            if self.client.giris_yap():
                self.connected = True
                self.durum_degisti.emit(True, "Sunucu bağlı")
            else:
                self.durum_degisti.emit(
                    False, "Giriş başarısız")
        except Exception as e:
            self.durum_degisti.emit(False, str(e))

    def telemetri_gonder(self, paket):
        if not self.connected or not self.client:
            return None
        try:
            return self.client.telemetri_gonder(paket)
        except:
            return None


# ═══════════════════════════════════════════════════════════════
#  ÖZEL WİDGET'LAR
# ═══════════════════════════════════════════════════════════════
class VideoPanel(QLabel):
    """Video stream gösterici"""
    def __init__(self):
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(480, 360)
        self.setStyleSheet(f"""
            background: {C['bg']};
            border: 1px solid {C['border2']};
            border-radius: 6px;
            color: {C['txt3']};
            font-size: 14px;
        """)
        self._bos_ekran()
        self._fps   = 0.0
        self._durum = "Bağlantı yok"

    def _bos_ekran(self):
        self.setText(
            "📡  Video Stream Bekleniyor\n\n"
            "İHA'nın video adresini girin\n"
            "ve bağlanın")

    def kare_goster(self, frame: np.ndarray):
        h, w = frame.shape[:2]
        bpl  = 3 * w
        qi   = QImage(frame.data, w, h, bpl,
                      QImage.Format_BGR888)
        pm   = QPixmap.fromImage(qi).scaled(
            self.width(), self.height(),
            Qt.KeepAspectRatio,
            Qt.SmoothTransformation)
        self.setPixmap(pm)

    def resizeEvent(self, e):
        super().resizeEvent(e)


class AltimeterWidget(QWidget):
    """Dikey irtifa göstergesi"""
    def __init__(self):
        super().__init__()
        self.value = 0.0
        self.setMinimumSize(60, 200)
        self.setMaximumWidth(80)

    def setValue(self, v):
        self.value = v; self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()

        # Arka plan
        p.fillRect(0, 0, W, H, QColor(C['bg']))
        p.setPen(QPen(QColor(C['border2']), 1))
        p.drawRect(0, 0, W-1, H-1)

        # Değer bandı
        pct = min(1.0, self.value / 500.0)
        bar_h = int(H * pct)
        grad = QLinearGradient(0, H, 0, H - bar_h)
        grad.setColorAt(0.0, QColor(C['ok']+'AA'))
        grad.setColorAt(0.5, QColor(C['warn']+'AA'))
        grad.setColorAt(1.0, QColor(C['danger']+'AA'))
        p.setBrush(QBrush(grad))
        p.setPen(Qt.NoPen)
        p.drawRect(4, H - bar_h, W - 8, bar_h)

        # Tick'ler
        p.setPen(QPen(QColor(C['txt3']), 1))
        for i in range(0, 501, 50):
            y = H - int(H * i / 500)
            p.drawLine(W-12, y, W-4, y)
            if i % 100 == 0:
                p.setPen(QColor(C['txt2']))
                p.setFont(QFont('Segoe UI', 7))
                p.drawText(0, y-6, W-14, 12,
                           Qt.AlignRight, str(i))
                p.setPen(QPen(QColor(C['txt3']), 1))

        # Değer etiketi
        p.setPen(QColor(C['ok']))
        p.setFont(QFont('Segoe UI', 9, QFont.Bold))
        p.drawText(QRectF(0, H//2-12, W, 24),
                   Qt.AlignCenter,
                   f"{self.value:.0f}")
        p.setPen(QColor(C['txt3']))
        p.setFont(QFont('Segoe UI', 7))
        p.drawText(QRectF(0, H//2+10, W, 14),
                   Qt.AlignCenter, "m")


class SpeedTape(QWidget):
    """Yatay hız bandı"""
    def __init__(self):
        super().__init__()
        self.value = 0.0
        self.setMinimumSize(200, 50)
        self.setMaximumHeight(60)

    def setValue(self, v):
        self.value = v; self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        p.fillRect(0, 0, W, H, QColor(C['bg']))
        p.setPen(QPen(QColor(C['border2']), 1))
        p.drawRect(0, 0, W-1, H-1)

        # Hız bandı
        pct   = min(1.0, self.value / 120.0)
        bar_w = int(W * pct)
        grad  = QLinearGradient(0, 0, bar_w, 0)
        grad.setColorAt(0.0, QColor(C['ok']+'BB'))
        grad.setColorAt(0.6, QColor(C['warn']+'BB'))
        grad.setColorAt(1.0, QColor(C['danger']+'BB'))
        p.setBrush(QBrush(grad))
        p.setPen(Qt.NoPen)
        p.drawRect(2, 4, bar_w-4, H-8)

        # Tick'ler
        for i in range(0, 121, 20):
            x = int(W * i / 120)
            p.setPen(QPen(QColor(C['txt3']), 1))
            p.drawLine(x, H-10, x, H-3)
            p.setPen(QColor(C['txt3']))
            p.setFont(QFont('Segoe UI', 7))
            p.drawText(x-10, 2, 20, 14,
                       Qt.AlignCenter, str(i))

        # Değer
        p.setPen(QColor(C['accent']))
        p.setFont(QFont('Segoe UI', 12, QFont.Bold))
        p.drawText(QRectF(0, 10, W, H-10),
                   Qt.AlignCenter,
                   f"{self.value:.1f} m/s")


class AttitudeIndicator(QWidget):
    """Yapay ufuk göstergesi"""
    def __init__(self):
        super().__init__()
        self.pitch = 0.0
        self.roll  = 0.0
        self.setMinimumSize(180, 180)

    def setAngles(self, pitch, roll):
        self.pitch = pitch
        self.roll  = roll
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        cx, cy = W/2, H/2
        r = min(W, H)/2 - 8

        # Clip daire
        clip = QPainterPath()
        clip.addEllipse(cx-r, cy-r, r*2, r*2)
        p.setClipPath(clip)

        p.save()
        p.translate(cx, cy)
        p.rotate(self.roll)
        ph = self.pitch * r / 60

        # Gökyüzü
        sky = QLinearGradient(0, -r, 0, ph)
        sky.setColorAt(0, QColor('#0B2565'))
        sky.setColorAt(1, QColor('#1E4FA0'))
        p.setBrush(sky); p.setPen(Qt.NoPen)
        p.drawRect(int(-r), int(-r),
                   int(r*2), int(r + ph))

        # Zemin
        gnd = QLinearGradient(0, ph, 0, r)
        gnd.setColorAt(0, QColor('#6B3A0A'))
        gnd.setColorAt(1, QColor('#3D2008'))
        p.setBrush(gnd)
        p.drawRect(int(-r), int(ph),
                   int(r*2), int(r))

        # Ufuk çizgisi
        p.setPen(QPen(Qt.white, 1.5))
        p.drawLine(int(-r), int(ph), int(r), int(ph))

        # Pitch çizgileri
        p.setFont(QFont('Segoe UI', 6))
        for i in [-3,-2,-1,1,2,3]:
            y = ph + i * 14
            if -r < y < r:
                hw = 18 if abs(i) % 2 == 0 else 10
                p.setPen(QPen(
                    QColor('#FFFFFF88'), 1))
                p.drawLine(-hw, int(y), hw, int(y))
        p.restore()

        p.setClipping(False)

        # Dış halka
        p.setPen(QPen(QColor(C['border2']), 2))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(
            int(cx-r), int(cy-r),
            int(r*2), int(r*2))

        # Uçak sembolü
        p.setPen(QPen(QColor(C['warn']), 2.5))
        hw = r * 0.4
        p.drawLine(int(cx-hw), int(cy),
                   int(cx-6),  int(cy))
        p.drawLine(int(cx+6),  int(cy),
                   int(cx+hw), int(cy))
        p.drawEllipse(int(cx-5), int(cy-5), 10, 10)

        # Roll yayı
        ar = r - 8
        p.setPen(QPen(QColor(C['accent']+'88'), 1))
        p.drawArc(int(cx-ar), int(cy-ar),
                  int(ar*2), int(ar*2),
                  30*16, 120*16)

        # Roll göstergesi
        p.save()
        p.translate(cx, cy)
        p.rotate(self.roll)
        p.setPen(QPen(QColor(C['warn']), 2))
        p.setBrush(QColor(C['warn']))
        tri = QPolygon([
            QPoint(0,  int(-ar)),
            QPoint(-5, int(-ar+10)),
            QPoint(5,  int(-ar+10))])
        p.drawPolygon(tri)
        p.restore()

        # Değerler
        p.setPen(QColor(C['txt2']))
        p.setFont(QFont('Segoe UI', 7))
        p.drawText(QRectF(cx-r, cy+r-14, r, 14),
                   Qt.AlignCenter,
                   f"P:{self.pitch:.1f}°")
        p.drawText(QRectF(cx, cy+r-14, r, 14),
                   Qt.AlignCenter,
                   f"R:{self.roll:.1f}°")


class CompassWidget(QWidget):
    """Dairesel pusula"""
    def __init__(self):
        super().__init__()
        self.heading = 0.0
        self.setMinimumSize(180, 180)

    def setHeading(self, h):
        self.heading = h % 360
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        cx, cy = W/2, H/2
        r = min(W, H)/2 - 8

        # Arka plan
        p.setBrush(QColor(C['bg']))
        p.setPen(QPen(QColor(C['border2']), 2))
        p.drawEllipse(int(cx-r), int(cy-r),
                      int(r*2), int(r*2))

        # Tick'ler ve yönler
        dirs = {
            0:'N', 45:'NE', 90:'E', 135:'SE',
            180:'S', 225:'SW', 270:'W', 315:'NW'}
        for deg in range(0, 360, 5):
            ang = math.radians(deg - self.heading - 90)
            is_major = deg % 45 == 0
            is_minor = deg % 15 == 0
            r1 = r - (14 if is_major else 8 if is_minor else 4)
            r2 = r - 2
            x1 = cx + r1 * math.cos(ang)
            y1 = cy + r1 * math.sin(ang)
            x2 = cx + r2 * math.cos(ang)
            y2 = cy + r2 * math.sin(ang)

            col = (C['danger'] if deg == 0
                   else C['accent'] if is_major
                   else C['txt3'])
            pw  = 2 if is_major else 1
            p.setPen(QPen(QColor(col), pw))
            p.drawLine(int(x1), int(y1),
                       int(x2), int(y2))

            if is_major:
                txt = dirs[deg]
                tr  = r - 22
                tx  = cx + tr * math.cos(ang) - 8
                ty  = cy + tr * math.sin(ang) - 8
                p.setFont(QFont(
                    'Segoe UI', 8 if len(txt)>1 else 9,
                    QFont.Bold))
                col2 = (C['danger'] if deg == 0
                        else C['txt'])
                p.setPen(QColor(col2))
                p.drawText(int(tx), int(ty),
                           16, 16, Qt.AlignCenter, txt)

        # Uçak sembolü (merkez)
        p.setPen(QPen(QColor(C['warn']), 2))
        hw = r * 0.25
        p.drawLine(int(cx-hw), int(cy),
                   int(cx-4),  int(cy))
        p.drawLine(int(cx+4),  int(cy),
                   int(cx+hw), int(cy))
        p.drawLine(int(cx), int(cy-hw*0.8),
                   int(cx), int(cy-4))
        p.drawEllipse(int(cx-4), int(cy-4), 8, 8)

        # Heading değeri
        p.setPen(QColor(C['txt']))
        p.setFont(QFont('Segoe UI', 11, QFont.Bold))
        p.drawText(QRectF(cx-30, cy-12, 60, 24),
                   Qt.AlignCenter,
                   f"{int(self.heading):03d}°")

        # Dış halka
        p.setPen(QPen(QColor(C['accent']+'44'), 1))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(int(cx-r-4), int(cy-r-4),
                      int((r+4)*2), int((r+4)*2))


class BatteryWidget(QWidget):
    """Batarya göstergesi"""
    def __init__(self):
        super().__init__()
        self.pct   = 100
        self.volt  = 0.0
        self.setFixedSize(120, 50)

    def set(self, pct, volt=0.0):
        self.pct  = pct
        self.volt = volt
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()

        # Gövde
        bw, bh = W-20, H-16
        bx, by = 8, 8
        p.setPen(QPen(QColor(C['border2']), 2))
        p.setBrush(QColor(C['bg']))
        p.drawRoundedRect(bx, by, bw, bh, 4, 4)

        # Uç
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(C['border2']))
        p.drawRect(W-12, by+bh//4, 8, bh//2)

        # Doluluuk
        col = (C['danger'] if self.pct < 20
               else C['warn'] if self.pct < 50
               else C['ok'])
        fw = int((bw-4) * self.pct / 100)
        p.setBrush(QColor(col+'CC'))
        p.drawRoundedRect(bx+2, by+2, fw, bh-4, 2, 2)

        # Yüzde
        p.setPen(QColor(C['txt']))
        p.setFont(QFont('Segoe UI', 10, QFont.Bold))
        p.drawText(QRectF(bx, by, bw, bh),
                   Qt.AlignCenter,
                   f"%{self.pct}")

        # Voltaj
        p.setPen(QColor(C['txt2']))
        p.setFont(QFont('Segoe UI', 8))
        p.drawText(QRectF(0, 0, W, by),
                   Qt.AlignCenter,
                   f"{self.volt:.1f}V")


class GpsWidget(QWidget):
    """GPS durum göstergesi"""
    def __init__(self):
        super().__init__()
        self.fix  = 0
        self.sat  = 0
        self.hdop = 0.0
        self.setFixedHeight(60)

    def set(self, fix, sat, hdop=0.0):
        self.fix  = fix
        self.sat  = sat
        self.hdop = hdop
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        p.fillRect(0, 0, W, H, QColor(C['bg']))

        # Fix rengi
        fc = (C['ok']     if self.fix >= 3
              else C['warn'] if self.fix == 2
              else C['danger'])

        # Fix dairesi
        p.setBrush(QColor(fc+'44'))
        p.setPen(QPen(QColor(fc), 2))
        p.drawEllipse(4, 4, H-8, H-8)
        p.setPen(QColor(fc))
        p.setFont(QFont('Segoe UI', 8, QFont.Bold))
        fix_txt = ['NO','NO','2D','3D','DGPS','RTK'][
            min(self.fix, 5)]
        p.drawText(QRectF(4, 4, H-8, H-8),
                   Qt.AlignCenter, fix_txt)

        # Uydu sayısı
        p.setPen(QColor(C['txt']))
        p.setFont(QFont('Segoe UI', 14, QFont.Bold))
        p.drawText(QRectF(H+4, 0, 50, H),
                   Qt.AlignVCenter|Qt.AlignLeft,
                   str(self.sat))
        p.setPen(QColor(C['txt2']))
        p.setFont(QFont('Segoe UI', 8))
        p.drawText(QRectF(H+4, 0, 50, H),
                   Qt.AlignBottom|Qt.AlignLeft,
                   "uydu")

        # HDOP
        p.setPen(QColor(C['txt2']))
        p.setFont(QFont('Segoe UI', 8))
        p.drawText(QRectF(H+55, 0, W-H-55, H),
                   Qt.AlignCenter,
                   f"HDOP\n{self.hdop:.1f}")


class TakimListesi(QWidget):
    """Diğer takımların listesi"""
    tiklandi = pyqtSignal(float, float)  # lat, lon

    def __init__(self):
        super().__init__()
        self.takimlar = {}
        self.setStyleSheet(
            f"background:{C['card']};border-radius:4px;")
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(4, 4, 4, 4)
        self._lay.setSpacing(3)
        self._bos = lbl(
            "Henüz takım verisi yok", C['txt3'], 10)
        self._bos.setAlignment(Qt.AlignCenter)
        self._lay.addWidget(self._bos)
        self._lay.addStretch()

    def guncelle(self, takim_listesi: list):
        # Mevcut satırları temizle
        while self._lay.count() > 0:
            item = self._lay.takeAt(0)
            if item.widget():
                item.widget().deleteLater()

        if not takim_listesi:
            self._lay.addWidget(self._bos)
            self._lay.addStretch()
            return

        for t in takim_listesi:
            satir = self._satir_olustur(t)
            self._lay.addWidget(satir)
        self._lay.addStretch()

    def _satir_olustur(self, t):
        row = QWidget()
        row.setStyleSheet(f"""
            background: {C['card2']};
            border: 1px solid {C['border']};
            border-radius: 4px;
        """)
        rl  = QHBoxLayout(row)
        rl.setContentsMargins(6, 4, 6, 4)
        rl.setSpacing(8)

        no = t.get('takim_numarasi', '?')
        nl = lbl(f"#{no}", C['accent'], 11, True)
        nl.setFixedWidth(28)
        rl.addWidget(nl)

        lat = t.get('iha_enlem', 0)
        lon = t.get('iha_boylam', 0)
        alt = t.get('iha_irtifa', 0)
        hiz = t.get('iha_hizi', 0)

        kl  = lbl(
            f"{lat:.4f}, {lon:.4f}",
            C['txt'], 10)
        rl.addWidget(kl)
        rl.addStretch()

        al  = lbl(f"↑{alt:.0f}m", C['ok'],   10)
        hl  = lbl(f"⚡{hiz:.1f}", C['warn'], 10)
        rl.addWidget(al)
        rl.addWidget(hl)

        # Haritada göster butonu
        gb  = btn("📍", C['accent2'], h=22, w=28, r=4)
        gb.clicked.connect(
            lambda _, la=lat, lo=lon:
            self.tiklandi.emit(la, lo))
        rl.addWidget(gb)

        return row


class LogPanel(QWidget):
    """Sistem log paneli"""
    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(3)

        self.txt = QTextEdit()
        self.txt.setReadOnly(True)
        self.txt.setStyleSheet(f"""
            QTextEdit {{
                background: {C['bg']};
                color: #88BBDD;
                font-family: Consolas, monospace;
                font-size: 10px;
                border: 1px solid {C['border']};
                border-radius: 4px;
            }}
        """)
        lay.addWidget(self.txt)

        bar = QWidget()
        bar.setStyleSheet(
            f"background:{C['panel']};")
        bl  = QHBoxLayout(bar)
        bl.setContentsMargins(4, 2, 4, 2)

        self.oto = QCheckBox("Oto-kaydır")
        self.oto.setChecked(True)
        self.oto.setStyleSheet(
            f"color:{C['txt2']};font-size:10px;")
        bl.addWidget(self.oto)
        bl.addStretch()

        clr = btn("Temizle", C['txt3'], C['danger'],
                  h=20, w=70)
        clr.clicked.connect(
            lambda: (self.txt.clear(),
                     self.ekle("Temizlendi", "INFO")))
        bl.addWidget(clr)
        lay.addWidget(bar)

    def ekle(self, mesaj, seviye="INFO"):
        ts  = datetime.now().strftime("%H:%M:%S")
        lc  = {
            "INFO":    C['accent'],
            "OK":      C['ok'],
            "WARN":    C['warn'],
            "ERROR":   C['danger'],
            "DEBUG":   '#7799BB',
            "MAV":     '#BB77EE',
            "VIDEO":   '#FFAA44',
            "SERVER":  '#44DDAA',
        }.get(seviye, C['txt2'])
        html = (
            f'<span style="color:{C["txt3"]}">'
            f'[{ts}]</span> '
            f'<span style="color:{lc};'
            f'font-weight:bold">[{seviye}]</span> '
            f'<span style="color:#BBCCDD">'
            f'{mesaj}</span>')
        self.txt.append(html)
        if self.oto.isChecked():
            sb = self.txt.verticalScrollBar()
            sb.setValue(sb.maximum())


class MapWidget(QWebEngineView):
    """OpenStreetMap tabanlı harita"""
    def __init__(self):
        super().__init__()
        self._waypoints = []
        self._init_html()

    def _init_html(self):
        html = """<!DOCTYPE html><html><head>
<meta charset="utf-8">
<link rel="stylesheet"
 href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
<script
 src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js">
</script>
<style>
  body,html{margin:0;padding:0;background:#070B14;}
  #map{width:100%;height:100vh;}
  .info{
    position:absolute;bottom:8px;left:8px;
    background:rgba(7,11,20,.88);
    border-left:3px solid #00C8F0;
    border-radius:5px;padding:6px 10px;
    font:11px 'Segoe UI',sans-serif;
    color:#DCF0FF;z-index:1000;
  }
  .info b{color:#00C8F0;}
</style></head><body>
<div id="map"></div>
<div class="info">
  <b>LAT</b> <span id="la">--</span> &nbsp;
  <b>LON</b> <span id="lo">--</span><br>
  <b>ALT</b> <span id="al">--</span>m &nbsp;
  <b>SPD</b> <span id="sp">--</span>m/s
</div>
<script>
var map=L.map('map',{zoomControl:false})
  .setView([41.508775,36.118335],15);
L.control.zoom({position:'topright'}).addTo(map);
L.control.scale({imperial:false,
  position:'bottomright'}).addTo(map);

var osm=L.tileLayer(
  'https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
  {attribution:'OSM',maxZoom:19});
var sat=L.tileLayer(
  'https://mt1.google.com/vt/lyrs=s&x={x}&y={y}&z={z}',
  {attribution:'Google',maxZoom:20});
osm.addTo(map);
L.control.layers(
  {'Harita':osm,'Uydu':sat},{},{position:'topright'})
  .addTo(map);

// İHA ikonu
function mkIcon(hdg,color){
  color=color||'#00C8F0';
  return L.divIcon({className:'',
    iconSize:[40,40],iconAnchor:[20,20],
    html:`<div style="width:40px;height:40px;
      display:flex;align-items:center;
      justify-content:center;
      transform:rotate(${hdg}deg)">
    <svg width="40" height="40" viewBox="0 0 40 40">
      <defs><radialGradient id="g${color.slice(1)}">
        <stop offset="0%" stop-color="${color}"
              stop-opacity=".5"/>
        <stop offset="100%" stop-color="${color}"
              stop-opacity="0"/>
      </radialGradient></defs>
      <circle cx="20" cy="20" r="16"
        fill="url(#g${color.slice(1)})"/>
      <polygon points="20,5 25,32 20,28 15,32"
        fill="${color}" stroke="#fff"
        stroke-width="1.2"/>
      <circle cx="20" cy="20" r="3" fill="#fff"/>
    </svg></div>`});
}

// Kendi drone'umuz
var drone=L.marker([41.508775,36.118335],
  {icon:mkIcon(0)}).addTo(map);
drone.bindPopup(
  '<b style="color:#00C8F0">BÜRKÜT-VTOL</b>');

// Yol çizgisi
var path=L.polyline([],{
  color:'#00C8F0',weight:2,
  opacity:.6,dashArray:'6 4'}).addTo(map);
var pathPts=[];

// Diğer takımlar
var teams={};

// Waypoint'ler
var wps=[];
var homeM=null;
var geoF=null;

function updateDrone(lat,lon,hdg,alt,spd){
  drone.setLatLng([lat,lon]);
  drone.setIcon(mkIcon(hdg));
  pathPts.push([lat,lon]);
  if(pathPts.length>300)pathPts.shift();
  path.setLatLngs(pathPts);
  drone.setPopupContent(
    `<b style="color:#00C8F0">BÜRKÜT-VTOL</b><br>
     ${lat.toFixed(6)}, ${lon.toFixed(6)}<br>
     Alt: ${alt.toFixed(1)}m &nbsp;
     Hız: ${spd.toFixed(1)}m/s<br>
     HDG: ${hdg.toFixed(0)}°`);
  document.getElementById('la').textContent=
    lat.toFixed(5);
  document.getElementById('lo').textContent=
    lon.toFixed(5);
  document.getElementById('al').textContent=
    alt.toFixed(1);
  document.getElementById('sp').textContent=
    spd.toFixed(1);
}

function updateTeam(no,lat,lon,alt,spd){
  var colors=['#FF6B35','#7B2FFF','#FFB800',
              '#00FF88','#FF3B5C'];
  var col=colors[no%colors.length];
  if(teams[no]){
    teams[no].setLatLng([lat,lon]);
    teams[no].setIcon(mkIcon(0,col));
  }else{
    teams[no]=L.marker([lat,lon],
      {icon:mkIcon(0,col)}).addTo(map);
    teams[no].bindPopup(
      `<b style="color:${col}">Takım ${no}</b>`);
  }
  teams[no].setPopupContent(
    `<b style="color:${col}">Takım ${no}</b><br>
     Alt:${alt.toFixed(1)}m Hız:${spd.toFixed(1)}m/s`);
}

function centerDrone(){
  map.setView(drone.getLatLng(),map.getZoom());}
function setHome(lat,lon){
  if(homeM)map.removeLayer(homeM);
  homeM=L.marker([lat,lon],{icon:L.divIcon({
    className:'',iconSize:[28,28],iconAnchor:[14,28],
    html:'<div style="font-size:26px">🏠</div>'
  })}).addTo(map);
  homeM.bindPopup('<b>Home</b>');
}
function addWP(lat,lon,alt,idx){
  var m=L.marker([lat,lon],{icon:L.divIcon({
    className:'',iconSize:[26,26],iconAnchor:[13,13],
    html:`<div style="background:#6C25E8;color:#fff;
     border-radius:50%;width:26px;height:26px;
     display:flex;align-items:center;
     justify-content:center;font-weight:bold;
     font-size:11px;border:2px solid #fff">
     ${idx+1}</div>`
  })}).addTo(map);
  m.bindPopup(
    `<b>WP${idx+1}</b><br>${lat.toFixed(5)},
    ${lon.toFixed(5)}<br>Alt:${alt}m`);
  wps.push(m);
}
function clearWPs(){
  wps.forEach(m=>map.removeLayer(m));wps=[];}
function setGeo(coords){
  if(geoF)map.removeLayer(geoF);
  if(coords&&coords.length>0)
    geoF=L.polygon(coords,{
      color:'#F02848',fillColor:'#F02848',
      fillOpacity:.1,weight:2,
      dashArray:'8 4'}).addTo(map);
}
function clearPath(){
  pathPts=[];path.setLatLngs([]);}
function goTo(lat,lon){
  map.setView([lat,lon],16);}
map.on('mousemove',function(e){
  document.getElementById('la').textContent=
    e.latlng.lat.toFixed(5);
  document.getElementById('lo').textContent=
    e.latlng.lng.toFixed(5);
});
</script></body></html>"""

        tmp = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            'ys_map.html')
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(html)
        self.setUrl(QUrl.fromLocalFile(tmp))

    def drone_guncelle(self, lat, lon, hdg, alt, spd):
        self.page().runJavaScript(
            f"updateDrone({lat},{lon},{hdg},{alt},{spd});")

    def takim_guncelle(self, no, lat, lon, alt, spd):
        self.page().runJavaScript(
            f"updateTeam({no},{lat},{lon},{alt},{spd});")

    def merkeze_al(self):
        self.page().runJavaScript("centerDrone();")

    def home_ayarla(self, lat, lon):
        self.page().runJavaScript(
            f"setHome({lat},{lon});")

    def wp_ekle(self, lat, lon, alt):
        idx = len(self._waypoints)
        self._waypoints.append((lat, lon, alt))
        self.page().runJavaScript(
            f"addWP({lat},{lon},{alt},{idx});")

    def wp_temizle(self):
        self._waypoints = []
        self.page().runJavaScript("clearWPs();")

    def geofence_ayarla(self, coords):
        self.page().runJavaScript(
            f"setGeo({json.dumps(coords)});")

    def yol_temizle(self):
        self.page().runJavaScript("clearPath();")

    def git(self, lat, lon):
        self.page().runJavaScript(f"goTo({lat},{lon});")


# ═══════════════════════════════════════════════════════════════
#  ANA PENCERE
# ═══════════════════════════════════════════════════════════════
class YerIstasyonu(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowFlags(Qt.FramelessWindowHint)
        self._drag = None

        # Alt sistemler
        self.video   = VideoAlici(port=5600)
        self.mavproxy= MAVLinkProxy()
        self.sunucu  = SunucuIstemcisi()

        # Bağlantı sinyalleri
        self.video.kare_geldi.connect(self._video_kare)
        self.video.durum_degisti.connect(
            self._video_durum)
        self.mavproxy.durum_degisti.connect(
            self._mav_durum)
        self.mavproxy.telemetri_geldi.connect(
            self._mav_telemetri)
        self.sunucu.durum_degisti.connect(
            self._sunucu_durum)

        # Uçuş verisi önbelleği
        self._uv = {
            'lat':0.0,'lon':0.0,'alt':0.0,
            'heading':0.0,'speed':0.0,
            'roll':0.0,'pitch':0.0,
            'battery':100,'voltage':0.0,
            'armed':False,'mode':'--',
            'gps_fix':0,'satellites':0,
        }

        self._ui_kur()

        # UI güncelleme timer
        self._timer = QTimer()
        self._timer.timeout.connect(self._ui_guncelle)
        self._timer.start(100)

        self.log.ekle(
            "Yer İstasyonu başlatıldı", "OK")
        self.log.ekle(
            "İHA video akışı için port 5600 "
            "dinleniyor", "INFO")

    # ── Sürükleme ─────────────────────────────────────────────
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self._drag = (e.globalPos()
                          - self.frameGeometry().topLeft())
    def mouseMoveEvent(self, e):
        if e.buttons() == Qt.LeftButton and self._drag:
            self.move(e.globalPos() - self._drag)
    def mouseReleaseEvent(self, e):
        self._drag = None

    # ── UI Kurulum ────────────────────────────────────────────
    def _ui_kur(self):
        self.setWindowTitle('BÜRKÜT-VTOL Yer İstasyonu')
        self.setGeometry(30, 30, 1760, 980)
        self.setStyleSheet(f"""
            QMainWindow,QWidget {{
                background:{C['bg']};
                color:{C['txt']};
                font-family:'Segoe UI',Arial,sans-serif;
            }}
            QTabWidget::pane {{
                border:1px solid {C['border2']};
                background:{C['card']};
            }}
            QTabBar::tab {{
                background:{C['panel']};
                color:{C['txt2']};
                padding:6px 14px;
                border:1px solid {C['border']};
                border-bottom:none;
                font-size:10px;font-weight:bold;
            }}
            QTabBar::tab:selected {{
                background:{C['card']};
                color:{C['accent']};
                border-top:2px solid {C['accent']};
            }}
            QLineEdit,QSpinBox,QDoubleSpinBox,
            QComboBox {{
                background:{C['panel']};
                border:1px solid {C['border2']};
                border-radius:5px;
                color:{C['txt']};
                padding:4px 8px;
                font-size:11px;
            }}
            QLineEdit:focus,QSpinBox:focus,
            QDoubleSpinBox:focus {{
                border:1px solid {C['accent']};
            }}
            QGroupBox {{
                border:1px solid {C['border2']};
                border-radius:6px;
                margin-top:10px;
                padding-top:6px;
                color:{C['accent']};
                font-size:10px;font-weight:bold;
            }}
            QGroupBox::title {{
                subcontrol-origin:margin;
                padding:0 6px;
            }}
            QScrollBar:vertical {{
                background:{C['panel']};
                width:6px;border-radius:3px;
            }}
            QScrollBar::handle:vertical {{
                background:{C['border2']};
                border-radius:3px;
            }}
            QScrollBar::handle:vertical:hover {{
                background:{C['accent']};
            }}
            QScrollBar::add-line:vertical,
            QScrollBar::sub-line:vertical {{
                height:0;
            }}
            QCheckBox {{
                color:{C['txt2']};font-size:10px;
            }}
            QCheckBox::indicator {{
                width:13px;height:13px;
                border:1px solid {C['border2']};
                border-radius:3px;
                background:{C['panel']};
            }}
            QCheckBox::indicator:checked {{
                background:{C['accent']};
            }}
            QLabel {{ background:transparent; }}
        """)

        root = QWidget()
        root.setStyleSheet(f"background:{C['bg']};")
        self.setCentralWidget(root)
        vl = QVBoxLayout(root)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(0)

        vl.addWidget(self._titlebar())
        vl.addWidget(self._statusbar())

        body = QWidget()
        body.setStyleSheet(f"background:{C['bg']};")
        bl = QHBoxLayout(body)
        bl.setContentsMargins(5, 5, 5, 5)
        bl.setSpacing(5)

        # Sol: harita + takım listesi
        sol = QWidget()
        sl  = QVBoxLayout(sol)
        sl.setContentsMargins(0, 0, 0, 0)
        sl.setSpacing(5)
        sl.addWidget(self._harita_panel(), 3)
        sl.addWidget(self._takim_panel(), 1)
        bl.addWidget(sol, 3)

        # Orta: video + enstrümanlar
        ort = QWidget()
        ol  = QVBoxLayout(ort)
        ol.setContentsMargins(0, 0, 0, 0)
        ol.setSpacing(5)
        ol.addWidget(self._video_panel(), 3)
        ol.addWidget(self._enstruman_panel(), 2)
        bl.addWidget(ort, 3)

        # Sağ: kontrol + log
        sag = QWidget()
        sag.setMaximumWidth(340)
        sg  = QVBoxLayout(sag)
        sg.setContentsMargins(0, 0, 0, 0)
        sg.setSpacing(5)
        sg.addWidget(self._kontrol_panel(), 2)
        sg.addWidget(self._log_panel(), 1)
        bl.addWidget(sag)

        vl.addWidget(body, 1)
        vl.addWidget(self._footer())

    # ── Title bar ─────────────────────────────────────────────
    def _titlebar(self):
        bar = QWidget()
        bar.setFixedHeight(42)
        bar.setStyleSheet(f"""
            background:qlineargradient(
              x1:0,y1:0,x2:1,y2:0,
              stop:0 {C['panel']},
              stop:.5 {C['card']},
              stop:1 {C['panel']});
            border-bottom:1px solid {C['border2']};
        """)
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(12, 0, 8, 0)

        ico = QLabel("◈")
        ico.setStyleSheet(
            f"color:{C['accent']};font-size:22px;")
        lay.addWidget(ico)

        ttl = QLabel(
            "BÜRKÜT-VTOL  "
            f"<span style='color:{C['txt3']};"
            "font-size:10px'>YER İSTASYONU</span>")
        ttl.setStyleSheet(
            f"color:{C['txt']};font-size:14px;"
            "font-weight:bold;")
        lay.addWidget(ttl)
        lay.addStretch()

        # LED göstergeler
        self.led_video  = self._led("VİDEO")
        self.led_mav    = self._led("PIXHAWK")
        self.led_server = self._led("SUNUCU")
        for w in [self.led_video,
                  self.led_mav, self.led_server]:
            w.setStyleSheet(
                f"background:{C['card']};"
                f"border:1px solid {C['border']};"
                "border-radius:4px;")
            lay.addWidget(w)

        lay.addSpacing(10)

        # Pencere butonları
        for sym, fn, hc in [
            ('─', self.showMinimized,  C['warn']),
            ('⊡', self._toggle_max,    C['accent']),
            ('✕', self.close,          C['danger']),
        ]:
            b = QPushButton(sym)
            b.setFixedSize(28, 28)
            b.setStyleSheet(f"""
                QPushButton {{
                    background:{C['card2']};
                    color:{C['txt2']};
                    border:none;border-radius:4px;
                    font-size:13px;
                }}
                QPushButton:hover {{
                    background:{hc};color:white;
                }}
            """)
            b.clicked.connect(fn)
            lay.addWidget(b)
        return bar

    def _led(self, label):
        w = QWidget()
        w.setFixedHeight(28)
        wl = QHBoxLayout(w)
        wl.setContentsMargins(8, 2, 10, 2)
        wl.setSpacing(5)
        dot = QLabel("●")
        dot.setObjectName("dot")
        dot.setStyleSheet(
            f"color:{C['txt3']};font-size:9px;"
            "background:transparent;")
        dot.setFixedSize(12, 12)
        txt = QLabel(label)
        txt.setObjectName("txt")
        txt.setStyleSheet(
            f"color:{C['txt2']};font-size:10px;"
            "font-weight:bold;background:transparent;")
        wl.addWidget(dot)
        wl.addWidget(txt)
        return w

    def _led_set(self, led, on, color=None):
        c   = color or (C['ok'] if on else C['danger'])
        dot = led.findChild(QLabel, "dot")
        txt = led.findChild(QLabel, "txt")
        if dot:
            dot.setStyleSheet(
                f"color:{c};font-size:9px;"
                "background:transparent;")
        if txt:
            tc = C['txt'] if on else C['txt2']
            txt.setStyleSheet(
                f"color:{tc};font-size:10px;"
                "font-weight:bold;"
                "background:transparent;")

    def _toggle_max(self):
        (self.showNormal() if self.isMaximized()
         else self.showMaximized())

    # ── Status bar ────────────────────────────────────────────
    def _statusbar(self):
        bar = QWidget()
        bar.setFixedHeight(26)
        bar.setStyleSheet(
            f"background:{C['panel']};"
            f"border-bottom:1px solid {C['border']};")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(12, 0, 12, 0)
        lay.setSpacing(20)

        self.lbl_saat = lbl("--:--:--", C['accent'], 11)
        lay.addWidget(self.lbl_saat)

        self.lbl_durum = lbl("Sistem hazır", C['txt2'], 10)
        lay.addWidget(self.lbl_durum)

        lay.addStretch()

        self.lbl_fps  = lbl("VIDEO FPS: --", C['txt3'], 10)
        self.lbl_mod  = lbl("MOD: --", C['warn'], 10, True)
        self.lbl_arm  = lbl("DISARMED", C['danger'], 10, True)
        for w in [self.lbl_fps, self.lbl_mod, self.lbl_arm]:
            lay.addWidget(w)
        return bar

    # ── Harita paneli ─────────────────────────────────────────
    def _harita_panel(self):
        frm, lay = card("🗺  GPS HARİTA", C['accent'])

        tb  = QWidget()
        tb.setStyleSheet("background:transparent;")
        tl  = QHBoxLayout(tb)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.setSpacing(4)

        for txt, fn, col in [
            ("🎯 Ortala", self._harita_ortala, C['accent']),
            ("🧹 Yolu Sil", self._yol_sil,    C['accent2']),
            ("➕", self._zoom_in,   C['border2']),
            ("➖", self._zoom_out,  C['border2']),
        ]:
            b = btn(txt, col, h=22)
            if txt in ("➕","➖"): b.setFixedSize(26,26)
            b.clicked.connect(fn)
            tl.addWidget(b)

        tl.addStretch()
        lay.addWidget(tb)

        self.harita = MapWidget()
        self.harita.setStyleSheet(
            f"border:1px solid {C['border']};"
            "border-radius:5px;")
        lay.addWidget(self.harita)
        return frm

    def _harita_ortala(self):
        self.harita.merkeze_al()
    def _yol_sil(self):
        self.harita.yol_temizle()
        self.log.ekle("Harita yolu temizlendi")
    def _zoom_in(self):
        self.harita.page().runJavaScript("map.zoomIn();")
    def _zoom_out(self):
        self.harita.page().runJavaScript("map.zoomOut();")

    # ── Video paneli ──────────────────────────────────────────
    def _video_panel(self):
        frm, lay = card("📡  İHA VİDEO AKIŞI", C['accent3'])

        # Video port girişi
        ph  = QWidget()
        ph.setStyleSheet("background:transparent;")
        pl  = QHBoxLayout(ph)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.setSpacing(4)

        pl.addWidget(lbl("İHA IP:", size=10))
        self.inp_iha_ip = QLineEdit("192.168.1.100")
        self.inp_iha_ip.setFixedWidth(120)
        pl.addWidget(self.inp_iha_ip)

        pl.addWidget(lbl("Port:", size=10))
        self.inp_port = QLineEdit("5600")
        self.inp_port.setFixedWidth(55)
        pl.addWidget(self.inp_port)

        self.btn_video_baslat = btn(
            "▶ Başlat", C['ok'], h=24)
        self.btn_video_baslat.clicked.connect(
            self._video_baslat)
        self.btn_video_dur = btn(
            "■ Durdur", C['danger'], h=24)
        self.btn_video_dur.clicked.connect(
            self._video_durdur)
        self.btn_video_dur.setEnabled(False)

        pl.addWidget(self.btn_video_baslat)
        pl.addWidget(self.btn_video_dur)
        pl.addStretch()

        self.lbl_video_fps = lbl(
            "FPS: --", C['txt3'], 10)
        pl.addWidget(self.lbl_video_fps)

        lay.addWidget(ph)

        self.video_panel = VideoPanel()
        lay.addWidget(self.video_panel, 1)
        return frm

    def _video_baslat(self):
        try:
            port = int(self.inp_port.text())
            self.video = VideoAlici(port=port)
            self.video.kare_geldi.connect(
                self._video_kare)
            self.video.durum_degisti.connect(
                self._video_durum)
            self.video.baslat()
            self.btn_video_baslat.setEnabled(False)
            self.btn_video_dur.setEnabled(True)
            self.log.ekle(
                f"Video dinleniyor port:{port}", "VIDEO")
        except ValueError:
            self.log.ekle("Geçersiz port", "ERROR")

    def _video_durdur(self):
        self.video.durdur()
        self.btn_video_baslat.setEnabled(True)
        self.btn_video_dur.setEnabled(False)
        self.video_panel._bos_ekran()
        self.log.ekle("Video durduruldu", "WARN")

    # ── Enstrüman paneli ──────────────────────────────────────
    def _enstruman_panel(self):
        frm, lay = card("📊  UÇUŞ ENSTRÜMANLARİ",
                        C['accent2'])
        row = QHBoxLayout()
        row.setSpacing(6)

        # Yapay ufuk
        self.attitude = AttitudeIndicator()
        row.addWidget(self.attitude)

        # Pusula
        self.compass = CompassWidget()
        row.addWidget(self.compass)

        # Sağ kolon: batarya + GPS + hız + irtifa
        rc = QVBoxLayout()
        rc.setSpacing(5)

        self.battery_w = BatteryWidget()
        rc.addWidget(self.battery_w)

        self.gps_w = GpsWidget()
        rc.addWidget(self.gps_w)

        self.speed_tape = SpeedTape()
        rc.addWidget(self.speed_tape)

        row.addLayout(rc)

        # Dikey altimetre
        self.altimeter = AltimeterWidget()
        row.addWidget(self.altimeter)

        lay.addLayout(row)
        return frm

    # ── Takım listesi ─────────────────────────────────────────
    def _takim_panel(self):
        frm, lay = card("👥  DİĞER TAKIMLAR", C['warn'])
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet(
            f"background:{C['card']};border:none;")
        self.takim_listesi = TakimListesi()
        self.takim_listesi.tiklandi.connect(
            self.harita.git)
        scroll.setWidget(self.takim_listesi)
        lay.addWidget(scroll)
        return frm

    # ── Kontrol paneli ────────────────────────────────────────
    def _kontrol_panel(self):
        frm, lay = card("⚙  KONTROL", C['accent2'])

        tabs = QTabWidget()
        tabs.addTab(self._tab_mav(),    "🔗 MAVLink")
        tabs.addTab(self._tab_sunucu(), "🌐 Sunucu")
        tabs.addTab(self._tab_wp(),     "📍 Waypoint")
        tabs.addTab(self._tab_geo(),    "⛔ Geofence")
        lay.addWidget(tabs)
        return frm

    def _tab_mav(self):
        w = QWidget()
        w.setStyleSheet(f"background:{C['card']};")
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        # Bağlantı
        frm2 = QFormLayout()
        frm2.setSpacing(5)
        self.inp_mav_cs = QLineEdit(
            "udp:192.168.1.100:14550")
        ll = lbl("Bağlantı:", size=10)
        frm2.addRow(ll, self.inp_mav_cs)
        lay.addLayout(frm2)

        hint = lbl(
            "UDP: udp:IP:14550\n"
            "TCP: tcp:IP:5760\n"
            "USB: /dev/ttyACM0",
            C['txt3'], 9)
        lay.addWidget(hint)

        br = QHBoxLayout()
        br.setSpacing(4)
        self.btn_mav_baglan = btn(
            "🔗 Bağlan", C['accent2'], h=28)
        self.btn_mav_baglan.clicked.connect(
            self._mav_baglan)
        self.btn_mav_kes = btn(
            "✖ Kes", C['danger'], h=28)
        self.btn_mav_kes.clicked.connect(
            self._mav_kes)
        self.btn_mav_kes.setEnabled(False)
        br.addWidget(self.btn_mav_baglan)
        br.addWidget(self.btn_mav_kes)
        lay.addLayout(br)

        lay.addWidget(sep())

        # Mod seçimi
        mr = QHBoxLayout()
        mr.addWidget(lbl("Mod:", size=10))
        self.mod_combo = QComboBox()
        self.mod_combo.setEnabled(False)
        mr.addWidget(self.mod_combo)
        self.btn_mod = btn("Uygula", C['accent'], h=24)
        self.btn_mod.clicked.connect(self._mod_degistir)
        self.btn_mod.setEnabled(False)
        mr.addWidget(self.btn_mod)
        lay.addLayout(mr)

        # ARM/DISARM
        ar = QHBoxLayout()
        ar.setSpacing(4)
        self.btn_arm = btn("⚡ ARM", C['ok'], h=28)
        self.btn_arm.clicked.connect(self._arm)
        self.btn_arm.setEnabled(False)
        self.btn_disarm = btn(
            "🔌 DISARM", C['warn'], h=28)
        self.btn_disarm.clicked.connect(self._disarm)
        self.btn_disarm.setEnabled(False)
        ar.addWidget(self.btn_arm)
        ar.addWidget(self.btn_disarm)
        lay.addLayout(ar)

        # Uçuş komutları
        irt_r = QHBoxLayout()
        irt_r.addWidget(lbl("Kalkış irtifa:", size=10))
        self.spin_irtifa = QSpinBox()
        self.spin_irtifa.setRange(2, 200)
        self.spin_irtifa.setValue(10)
        self.spin_irtifa.setSuffix(" m")
        irt_r.addWidget(self.spin_irtifa)
        lay.addLayout(irt_r)

        gr = QGridLayout()
        gr.setSpacing(4)
        cmds = [
            ("🚁 Kalkış",  self._kalkat,  C['accent'],  0,0),
            ("🛬 İniş",    self._inis,    C['accent3'], 0,1),
            ("🏠 RTL",     self._rtl,     C['accent2'], 1,0),
            ("📍 Git",     self._goto,    C['ok'],      1,1),
        ]
        self._ucus_butonlari = []
        for txt, fn, col, r, c in cmds:
            b = btn(txt, col, h=28)
            b.clicked.connect(fn)
            b.setEnabled(False)
            gr.addWidget(b, r, c)
            self._ucus_butonlari.append(b)
        lay.addLayout(gr)

        # Git koordinatları
        git_frm = QFormLayout()
        git_frm.setSpacing(4)
        self.inp_goto_lat = QLineEdit("41.508775")
        self.inp_goto_lon = QLineEdit("36.118335")
        self.inp_goto_alt = QLineEdit("50")
        for ll2, w2 in [
            ("Git Lat:", self.inp_goto_lat),
            ("Git Lon:", self.inp_goto_lon),
            ("Git Alt:", self.inp_goto_alt),
        ]:
            l2 = lbl(ll2, size=9)
            git_frm.addRow(l2, w2)
        lay.addLayout(git_frm)

        lay.addStretch()
        return w

    def _tab_sunucu(self):
        w = QWidget()
        w.setStyleSheet(f"background:{C['card']};")
        lay = QFormLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        self.inp_url   = QLineEdit(
            "http://127.0.0.1:5000")
        self.inp_kadi  = QLineEdit("takimkadi")
        self.inp_sifre = QLineEdit("takimsifresi")
        self.inp_sifre.setEchoMode(QLineEdit.Password)

        for ll3, w3 in [
            ("Sunucu:", self.inp_url),
            ("Kullanıcı:", self.inp_kadi),
            ("Şifre:", self.inp_sifre),
        ]:
            lay.addRow(lbl(ll3, size=10), w3)

        self.btn_sunucu = btn(
            "🌐 Bağlan", C['accent'], h=30)
        self.btn_sunucu.clicked.connect(
            self._sunucu_baglan)
        lay.addRow("", self.btn_sunucu)
        return w

    def _tab_wp(self):
        w = QWidget()
        w.setStyleSheet(f"background:{C['card']};")
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        frm3 = QFormLayout()
        frm3.setSpacing(4)
        self.wp_lat = QDoubleSpinBox()
        self.wp_lat.setRange(-90, 90)
        self.wp_lat.setDecimals(6)
        self.wp_lat.setValue(41.508775)
        self.wp_lat.setSingleStep(1e-5)
        self.wp_lon = QDoubleSpinBox()
        self.wp_lon.setRange(-180, 180)
        self.wp_lon.setDecimals(6)
        self.wp_lon.setValue(36.118335)
        self.wp_lon.setSingleStep(1e-5)
        self.wp_alt = QSpinBox()
        self.wp_alt.setRange(0, 400)
        self.wp_alt.setValue(50)

        for ll4, w4 in [
            ("Enlem:",  self.wp_lat),
            ("Boylam:", self.wp_lon),
            ("İrtifa:", self.wp_alt),
        ]:
            frm3.addRow(lbl(ll4, size=10), w4)
        lay.addLayout(frm3)

        b_ekle = btn("➕ Waypoint Ekle",
                     C['accent'], h=28)
        b_ekle.clicked.connect(self._wp_ekle)
        lay.addWidget(b_ekle)

        b_gonder = btn("📤 WP → İHA",
                       C['ok'], h=28)
        b_gonder.clicked.connect(self._wp_gonder)
        lay.addWidget(b_gonder)

        b_sil = btn("🧹 Temizle",
                    C['danger'], h=28)
        b_sil.clicked.connect(self._wp_temizle)
        lay.addWidget(b_sil)

        lay.addStretch()
        return w

    def _tab_geo(self):
        w = QWidget()
        w.setStyleSheet(f"background:{C['card']};")
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        info = lbl(
            "Drone konumu etrafında\n"
            "otomatik geofence çizer.",
            C['txt3'], 9)
        lay.addWidget(info)

        self.geo_boyut = QDoubleSpinBox()
        self.geo_boyut.setRange(0.0001, 0.05)
        self.geo_boyut.setDecimals(4)
        self.geo_boyut.setValue(0.001)
        self.geo_boyut.setSingleStep(0.0001)
        lay.addWidget(lbl("Boyut (derece):", size=10))
        lay.addWidget(self.geo_boyut)

        b_ciz = btn("📐 Geofence Çiz",
                    C['danger'], h=28)
        b_ciz.clicked.connect(self._geo_ciz)
        lay.addWidget(b_ciz)

        b_sil = btn("🧹 Geofence Sil",
                    C['accent2'], h=28)
        b_sil.clicked.connect(
            lambda: self.harita.geofence_ayarla([]))
        lay.addWidget(b_sil)

        lay.addStretch()
        return w

    # ── Log paneli ────────────────────────────────────────────
    def _log_panel(self):
        frm, lay = card("📋  SİSTEM LOGU", C['txt3'])
        self.log = LogPanel()
        lay.addWidget(self.log)
        return frm

    # ── Footer ────────────────────────────────────────────────
    def _footer(self):
        bar = QWidget()
        bar.setFixedHeight(26)
        bar.setStyleSheet(
            f"background:{C['panel']};"
            f"border-top:1px solid {C['border']};")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(12, 0, 12, 0)
        fl = lbl(
            "BÜRKÜT-VTOL Yer İstasyonu v1.0  "
            "|  GPS + Video + MAVLink",
            C['txt3'], 10)
        lay.addWidget(fl)
        lay.addStretch()
        self.lbl_koordinat = lbl(
            "LAT: --  LON: --  ALT: --",
            C['txt3'], 10)
        lay.addWidget(self.lbl_koordinat)
        return bar

    # ═══════════════════════════════════════════════════════════
    #  SİNYAL SLOTLARI
    # ═══════════════════════════════════════════════════════════
    def _video_kare(self, frame):
        self.video_panel.kare_goster(frame)

    def _video_durum(self, ok, msg):
        self._led_set(self.led_video, ok)
        sev = "VIDEO" if ok else "ERROR"
        self.log.ekle(msg, sev)

    def _mav_durum(self, ok, msg):
        self._led_set(self.led_mav, ok)
        self.log.ekle(msg, "MAV")
        self.btn_mav_baglan.setEnabled(not ok)
        self.btn_mav_kes.setEnabled(ok)
        for b in self._ucus_butonlari:
            b.setEnabled(ok)
        self.btn_arm.setEnabled(ok)
        self.btn_disarm.setEnabled(ok)
        self.btn_mod.setEnabled(ok)
        self.mod_combo.setEnabled(ok)
        if ok:
            self.mod_combo.clear()
            self.mod_combo.addItems(
                self.mavproxy.modlar())
            self.harita.home_ayarla(
                self._uv['lat'], self._uv['lon'])

    def _mav_telemetri(self, data):
        self._uv.update({
            'lat':      data['lat'],
            'lon':      data['lon'],
            'alt':      data['alt'],
            'heading':  data['heading'],
            'speed':    data['groundspeed'],
            'roll':     data['roll'],
            'pitch':    data['pitch'],
            'battery':  data['battery'],
            'armed':    data['armed'],
            'mode':     data['mode'],
            'gps_fix':  data['gps_fix'],
            'satellites':data['satellites'],
        })

    def _sunucu_durum(self, ok, msg):
        self._led_set(self.led_server, ok)
        self.log.ekle(msg, "SERVER")

    # ═══════════════════════════════════════════════════════════
    #  UI GÜNCELLEME
    # ═══════════════════════════════════════════════════════════
    def _ui_guncelle(self):
        uv = self._uv

        # Status bar
        self.lbl_saat.setText(
            datetime.now().strftime("%H:%M:%S"))
        self.lbl_mod.setText(f"MOD: {uv['mode']}")

        arm_txt = "ARMED" if uv['armed'] else "DISARMED"
        arm_col = C['ok'] if uv['armed'] else C['danger']
        self.lbl_arm.setText(arm_txt)
        self.lbl_arm.setStyleSheet(
            f"color:{arm_col};font-size:10px;"
            "font-weight:bold;background:transparent;")

        # Video FPS
        if hasattr(self.video, 'fps'):
            self.lbl_video_fps.setText(
                f"FPS: {self.video.fps:.1f}")
            self.lbl_fps.setText(
                f"VIDEO FPS: {self.video.fps:.1f}")

        # Enstrümanlar
        self.attitude.setAngles(
            uv['pitch'], uv['roll'])
        self.compass.setHeading(uv['heading'])
        self.battery_w.set(
            uv['battery'],
            uv.get('voltage', 0.0))
        self.gps_w.set(
            uv['gps_fix'],
            uv['satellites'])
        self.speed_tape.setValue(uv['speed'])
        self.altimeter.setValue(uv['alt'])

        # Harita
        self.harita.drone_guncelle(
            uv['lat'], uv['lon'],
            uv['heading'],
            uv['alt'], uv['speed'])

        # Footer koordinat
        self.lbl_koordinat.setText(
            f"LAT: {uv['lat']:.5f}  "
            f"LON: {uv['lon']:.5f}  "
            f"ALT: {uv['alt']:.1f}m  "
            f"SPD: {uv['speed']:.1f}m/s")

    def _takimlari_guncelle(self, yanit):
        """Sunucu yanıtından diğer takımları güncelle"""
        if not yanit: return
        takimlar = yanit.get('konumBilgileri', [])
        self.takim_listesi.guncelle(takimlar)
        for t in takimlar:
            no  = t['takim_numarasi']
            lat = t['iha_enlem']
            lon = t['iha_boylam']
            alt = t['iha_irtifa']
            hiz = t['iha_hizi']
            self.harita.takim_guncelle(
                no, lat, lon, alt, hiz)

    # ═══════════════════════════════════════════════════════════
    #  KONTROL AKSIYONLARI
    # ═══════════════════════════════════════════════════════════
    def _mav_baglan(self):
        cs = self.inp_mav_cs.text().strip()
        if not cs:
            self.log.ekle("Bağlantı adresi boş!", "ERROR")
            return
        self.log.ekle(f"MAVLink: {cs}", "MAV")
        self.mavproxy.baglan(cs)

    def _mav_kes(self):
        self.mavproxy.kes()

    def _arm(self):
        if self.mavproxy.arm():
            self.log.ekle("ARM komutu gönderildi", "MAV")
        else:
            self.log.ekle("ARM başarısız", "ERROR")

    def _disarm(self):
        if self.mavproxy.disarm():
            self.log.ekle("DISARM gönderildi", "MAV")
        else:
            self.log.ekle("DISARM başarısız", "ERROR")

    def _kalkat(self):
        alt = self.spin_irtifa.value()
        if self.mavproxy.kalkat(alt):
            self.log.ekle(f"Kalkış: {alt}m", "MAV")
        else:
            self.log.ekle("Kalkış başarısız", "ERROR")

    def _inis(self):
        if self.mavproxy.in_yap():
            self.log.ekle("İniş komutu gönderildi", "MAV")
        else:
            self.log.ekle("İniş başarısız", "ERROR")

    def _rtl(self):
        if self.mavproxy.rtl():
            self.log.ekle("RTL aktif", "MAV")
        else:
            self.log.ekle("RTL başarısız", "ERROR")

    def _goto(self):
        try:
            lat = float(self.inp_goto_lat.text())
            lon = float(self.inp_goto_lon.text())
            alt = float(self.inp_goto_alt.text())
            if self.mavproxy.konuma_git(lat, lon, alt):
                self.log.ekle(
                    f"Git: {lat:.5f},{lon:.5f} @{alt}m",
                    "MAV")
            else:
                self.log.ekle("Git başarısız", "ERROR")
        except ValueError:
            self.log.ekle("Geçersiz koordinat", "ERROR")

    def _mod_degistir(self):
        mod = self.mod_combo.currentText()
        if mod and self.mavproxy.mod_degistir(mod):
            self.log.ekle(f"Mod: {mod}", "MAV")

    def _sunucu_baglan(self):
        self.sunucu.baglan(
            self.inp_url.text(),
            self.inp_kadi.text(),
            self.inp_sifre.text())

    def _wp_ekle(self):
        lat = self.wp_lat.value()
        lon = self.wp_lon.value()
        alt = self.wp_alt.value()
        self.harita.wp_ekle(lat, lon, alt)
        self.log.ekle(
            f"WP eklendi: {lat:.5f},{lon:.5f} @{alt}m",
            "OK")

    def _wp_gonder(self):
        if not self.mavproxy.connected:
            self.log.ekle("MAVLink bağlı değil", "ERROR")
            return
        for lat, lon, alt in self.harita._waypoints:
            self.mavproxy.konuma_git(lat, lon, alt)
        self.log.ekle(
            f"{len(self.harita._waypoints)} "
            f"WP İHA'ya gönderildi", "OK")

    def _wp_temizle(self):
        self.harita.wp_temizle()
        self.log.ekle("Waypoint'ler temizlendi")

    def _geo_ciz(self):
        lat = self._uv['lat'] or 41.508775
        lon = self._uv['lon'] or 36.118335
        d   = self.geo_boyut.value()
        coords = [
            [lat+d, lon+d], [lat+d, lon-d],
            [lat-d, lon-d], [lat-d, lon+d],
        ]
        self.harita.geofence_ayarla(coords)
        self.log.ekle("Geofence çizildi", "WARN")

    # ── Kapanış ───────────────────────────────────────────────
    def closeEvent(self, event):
        self.video.durdur()
        if self.mavproxy.connected:
            self.mavproxy.kes()
        event.accept()


# ─────────────────────────────────────────────────────────────
def main():
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setFont(QFont("Segoe UI", 9))
    w = YerIstasyonu()
    w.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()