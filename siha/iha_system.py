#!/usr/bin/env python3
"""
BÜRKÜT-VTOL İHA SİSTEMİ
Raspberry Pi 4 / Jetson Nano üzerinde çalışır
"""

import time
import math
import threading
import logging
import signal
import sys
import cv2
import numpy as np
import socket
import struct
import json
from datetime import datetime
import subprocess
import os

# ── Bağımlılık kontrolleri ────────────────────────────────────
try:
    from pymavlink import mavutil
    MAVLINK_OK = True
except ImportError:
    MAVLINK_OK = False
    print("HATA: pip install pymavlink")

try:
    from ultralytics import YOLO
    YOLO_OK = True
except ImportError:
    YOLO_OK = False
    print("HATA: pip install ultralytics")

try:
    from transmit import SavasanIHAClient, TelemetriPaketi
    TRANSMIT_OK = True
except ImportError:
    TRANSMIT_OK = False
    print("UYARI: transmit.py bulunamadı")

# ── Loglama ───────────────────────────────────────────────────
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s [%(levelname)s] %(name)s: %(message)s',
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(
            f"iha_{datetime.now():%Y%m%d_%H%M%S}.log",
            encoding='utf-8'
        )
    ]
)
log = logging.getLogger("BURKUT-IHA")


# ═══════════════════════════════════════════════════════════════
#  KONFİGÜRASYON
# ═══════════════════════════════════════════════════════════════
class Config:
    # ── Yarışma Sunucusu ──────────────────────────────────────
    SUNUCU_URL        = "http://127.0.0.1:5000"
    KULLANICI         = "takimkadi"
    SIFRE             = "takimsifresi"
    TAKIM_NO          = 1
    TELEMETRI_HZ      = 1           # saniyede kaç paket gönderilsin

    # ── MAVLink / Pixhawk ─────────────────────────────────────
    # Raspberry Pi USB:  "/dev/ttyACM0"
    # Raspberry Pi UART: "/dev/ttyAMA0"
    # SITL simülasyon:   "udp:127.0.0.1:14550"
    MAVLINK_BAGLANTI  = "/dev/ttyACM0"
    MAVLINK_BAUD      = 57600
    MAVLINK_TIMEOUT   = 10          # heartbeat bekleme süresi (sn)

    # ── Kamera & YOLO ─────────────────────────────────────────
    KAMERA_ID         = 0           # 0 = Pi kamera, 1 = USB kamera
    KAMERA_GENISLIK   = 640
    KAMERA_YUKSEKLIK  = 480
    KAMERA_FPS        = 30
    YOLO_MODEL        = "yolov8n.pt"
    YOLO_GUVEN        = 0.50
    YOLO_IOU          = 0.45
    HEDEF_SINIFLAR    = [
        "person", "car", "truck", "bus", "motorcycle", "bicycle"
    ]
    MAX_KAYIP_KARE    = 15

    # ── Video Stream (Yer İstasyonuna) ────────────────────────
    STREAM_AKTIF      = True
    STREAM_HOST       = "0.0.0.0"   # tüm arayüzlere yayın yap
    STREAM_PORT       = 5600        # GStreamer / UDP port
    YER_ISTASYONU_IP  = "192.168.1.100"  # Yer istasyonu IP
    YER_ISTASYONU_PORT= 5600

    # ── MAVLink Proxy (Yer İstasyonu Komutları) ───────────────
    PROXY_AKTIF       = True
    PROXY_PORT        = 14550       # Yer istasyonu bu porta bağlanır

    # ── Görev Parametreleri ───────────────────────────────────
    MIN_BATARYA       = 20          # % altında RTL
    MIN_IRTIFA        = 5.0         # m altında iniş kabul
    HEDEF_IRTIFA      = 50.0        # varsayılan görev irtifası
    MAX_IRTIFA        = 120.0       # yasal max irtifa

    # ── Sistem ────────────────────────────────────────────────
    WATCHDOG_SURE     = 5.0         # sn - bağlantı kopma eşiği
    VERI_LOG_AKTIF    = True        # uçuş verisi kayıt
    LOG_KLASOR        = "ucus_kayitlari"


# ═══════════════════════════════════════════════════════════════
#  VERİ MODELİ
# ═══════════════════════════════════════════════════════════════
class UcusDurumu:
    """Thread-safe uçuş durumu"""

    def __init__(self):
        self._lock = threading.RLock()
        self._d = {
            # GPS
            "enlem":        0.0,
            "boylam":       0.0,
            "irtifa":       0.0,
            "yonelme":      0.0,
            "hiz":          0.0,
            "dikey_hiz":    0.0,

            # IMU
            "roll":         0.0,
            "pitch":        0.0,
            "yaw":          0.0,
            "roll_hizi":    0.0,
            "pitch_hizi":   0.0,
            "yaw_hizi":     0.0,

            # Batarya
            "batarya_yuzde":    100,
            "batarya_voltaj":   0.0,
            "batarya_akim":     0.0,

            # Durum
            "armed":            False,
            "mod":              "UNKNOWN",
            "gps_fix":          0,
            "gps_uydu":         0,
            "sistem_durumu":    0,

            # YOLO
            "kilitlenme":       False,
            "hedef_x":          0,
            "hedef_y":          0,
            "hedef_w":          0,
            "hedef_h":          0,
            "hedef_sinif":      "",
            "hedef_guven":      0.0,

            # Meta
            "son_guncelleme":   0.0,
            "ucus_suresi":      0.0,
            "paket_sayisi":     0,
        }

    def set(self, key, value):
        with self._lock:
            self._d[key] = value
            self._d["son_guncelleme"] = time.time()

    def update(self, data: dict):
        with self._lock:
            self._d.update(data)
            self._d["son_guncelleme"] = time.time()

    def get(self, key, default=None):
        with self._lock:
            return self._d.get(key, default)

    def snapshot(self) -> dict:
        with self._lock:
            return self._d.copy()


# ═══════════════════════════════════════════════════════════════
#  MAVLink YÖNETİCİSİ
# ═══════════════════════════════════════════════════════════════
class MAVLinkYoneticisi:
    """
    Pixhawk ile çift yönlü MAVLink iletişimi.
    - Telemetri okuma (GPS, IMU, batarya, mod)
    - Komut gönderme (ARM, mod, waypoint, vb.)
    - Yer istasyonu proxy desteği
    """

    def __init__(self, cfg: Config, durum: UcusDurumu):
        self.cfg     = cfg
        self.durum   = durum
        self.conn    = None
        self.running = False
        self._thread = None
        self._baslangic = time.time()

        # İstatistik
        self.alinan_mesaj  = 0
        self.gonderilen_cmd= 0
        self.hata_sayisi   = 0

    # ── Bağlantı ──────────────────────────────────────────────
    def baglan(self) -> bool:
        if not MAVLINK_OK:
            log.error("pymavlink yüklü değil! pip install pymavlink")
            return False

        for deneme in range(3):
            try:
                log.info(
                    f"MAVLink bağlantısı deneniyor "
                    f"({deneme+1}/3): {self.cfg.MAVLINK_BAGLANTI}")

                self.conn = mavutil.mavlink_connection(
                    self.cfg.MAVLINK_BAGLANTI,
                    baud=self.cfg.MAVLINK_BAUD
                )

                log.info(
                    f"Heartbeat bekleniyor "
                    f"({self.cfg.MAVLINK_TIMEOUT}s)...")

                msg = self.conn.wait_heartbeat(
                    timeout=self.cfg.MAVLINK_TIMEOUT)

                if msg:
                    log.info(
                        f"✅ Pixhawk bağlandı – "
                        f"SysID={msg.get_srcSystem()} "
                        f"CompID={msg.get_srcComponent()} "
                        f"Mod={mavutil.mode_string_v10(msg)}")

                    # Veri akışlarını talep et
                    self._veri_akisi_iste()
                    return True

                log.warning("Heartbeat alınamadı, tekrar denenecek...")
                time.sleep(2)

            except Exception as e:
                log.error(f"MAVLink bağlantı hatası: {e}")
                time.sleep(2)

        log.critical("❌ Pixhawk bağlantısı 3 denemede kurulamadı!")
        return False

    def _veri_akisi_iste(self):
        """Pixhawk'tan istenen veri akışlarını talep et"""
        if not self.conn:
            return

        # Tüm veri akışları
        akislar = [
            (mavutil.mavlink.MAV_DATA_STREAM_ALL,           4),
            (mavutil.mavlink.MAV_DATA_STREAM_POSITION,      10),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,        10),
            (mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,        10),
            (mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,   2),
            (mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,   2),
        ]

        for akis_id, hz in akislar:
            self.conn.mav.request_data_stream_send(
                self.conn.target_system,
                self.conn.target_component,
                akis_id,
                hz,
                1  # başlat
            )

        log.info("Veri akışları talep edildi")

    # ── Okuma döngüsü ─────────────────────────────────────────
    def baslat(self):
        self.running = True
        self._thread = threading.Thread(
            target=self._okuma_dongusu,
            name="MAVLink-Okuyucu",
            daemon=True
        )
        self._thread.start()
        log.info("MAVLink okuma başladı")

    def durdur(self):
        self.running = False
        if self.conn:
            self.conn.close()
        log.info(
            f"MAVLink durduruldu – "
            f"Alınan: {self.alinan_mesaj} "
            f"Gönderilen: {self.gonderilen_cmd} "
            f"Hata: {self.hata_sayisi}")

    def _okuma_dongusu(self):
        while self.running:
            try:
                msg = self.conn.recv_match(
                    blocking=True,
                    timeout=1.0
                )
                if msg and msg.get_type() != 'BAD_DATA':
                    self._isle(msg)
                    self.alinan_mesaj += 1

            except Exception as e:
                self.hata_sayisi += 1
                log.warning(f"MAVLink okuma hatası: {e}")
                time.sleep(0.1)

    def _isle(self, msg):
        """Gelen MAVLink mesajını işle"""
        t   = msg.get_type()
        now = time.time()

        # Heartbeat
        if t == "HEARTBEAT":
            armed = bool(
                msg.base_mode &
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            mod   = mavutil.mode_string_v10(msg)
            self.durum.update({
                "armed":         armed,
                "mod":           mod,
                "sistem_durumu": msg.system_status,
            })

        # GPS Konumu
        elif t == "GLOBAL_POSITION_INT":
            vx = msg.vx / 100.0
            vy = msg.vy / 100.0
            vz = msg.vz / 100.0
            self.durum.update({
                "enlem":      msg.lat / 1e7,
                "boylam":     msg.lon / 1e7,
                "irtifa":     msg.relative_alt / 1000.0,
                "yonelme":    msg.hdg / 100.0,
                "hiz":        math.sqrt(vx**2 + vy**2),
                "dikey_hiz":  vz,
                "ucus_suresi": now - self._baslangic,
            })

        # Attitude (IMU)
        elif t == "ATTITUDE":
            self.durum.update({
                "roll":       math.degrees(msg.roll),
                "pitch":      math.degrees(msg.pitch),
                "yaw":        math.degrees(msg.yaw),
                "roll_hizi":  math.degrees(msg.rollspeed),
                "pitch_hizi": math.degrees(msg.pitchspeed),
                "yaw_hizi":   math.degrees(msg.yawspeed),
            })

        # Batarya
        elif t == "SYS_STATUS":
            self.durum.update({
                "batarya_voltaj": msg.voltage_battery / 1000.0,
                "batarya_akim":   msg.current_battery / 100.0,
                "batarya_yuzde":  msg.battery_remaining,
            })

        elif t == "BATTERY_STATUS":
            if msg.battery_remaining >= 0:
                self.durum.set(
                    "batarya_yuzde", msg.battery_remaining)

        # GPS Kalitesi
        elif t == "GPS_RAW_INT":
            self.durum.update({
                "gps_fix":   msg.fix_type,
                "gps_uydu":  msg.satellites_visible,
            })

        # VFR HUD (alternatif hız)
        elif t == "VFR_HUD":
            self.durum.set("hiz", msg.groundspeed)

        # Paket sayacı
        self.durum.set(
            "paket_sayisi",
            self.durum.get("paket_sayisi", 0) + 1
        )

    # ── Komut Gönderme ────────────────────────────────────────
    def _komut_gonder(self, komut_id, *params) -> bool:
        if not self.conn:
            log.error("Bağlantı yok, komut gönderilemedi")
            return False
        try:
            p = list(params) + [0] * (7 - len(params))
            self.conn.mav.command_long_send(
                self.conn.target_system,
                self.conn.target_component,
                komut_id, 0,
                p[0], p[1], p[2], p[3],
                p[4], p[5], p[6]
            )
            self.gonderilen_cmd += 1
            return True
        except Exception as e:
            log.error(f"Komut gönderme hatası: {e}")
            return False

    def arm(self) -> bool:
        log.info("ARM komutu gönderiliyor...")
        return self._komut_gonder(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self) -> bool:
        log.info("DISARM komutu gönderiliyor...")
        return self._komut_gonder(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def kalkat(self, irtifa: float) -> bool:
        log.info(f"Kalkış komutu: {irtifa}m")
        return self._komut_gonder(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, irtifa
        )

    def in_yap(self) -> bool:
        log.info("İniş komutu gönderiliyor...")
        return self._komut_gonder(
            mavutil.mavlink.MAV_CMD_NAV_LAND)

    def rtl(self) -> bool:
        log.info("RTL modu aktifleştiriliyor...")
        return self.mod_degistir("RTL")

    def mod_degistir(self, mod_adi: str) -> bool:
        if not self.conn:
            return False
        try:
            mod_map = self.conn.mode_mapping()
            mod_id  = mod_map.get(mod_adi.upper())
            if mod_id is None:
                log.error(f"Bilinmeyen mod: {mod_adi}")
                return False
            self.conn.mav.set_mode_send(
                self.conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mod_id
            )
            log.info(f"Mod değiştirildi: {mod_adi}")
            return True
        except Exception as e:
            log.error(f"Mod değiştirme hatası: {e}")
            return False

    def konuma_git(self, lat: float, lon: float,
                   alt: float) -> bool:
        if not self.conn:
            return False
        try:
            self.conn.mav.mission_item_send(
                self.conn.target_system,
                self.conn.target_component,
                0,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                2, 0, 0, 0, 0, 0,
                lat, lon, alt
            )
            log.info(f"Waypoint: {lat:.6f},{lon:.6f} @{alt}m")
            return True
        except Exception as e:
            log.error(f"Waypoint hatası: {e}")
            return False

    def mevcut_modlar(self) -> list:
        if not self.conn:
            return []
        return list(self.conn.mode_mapping().keys())


# ═══════════════════════════════════════════════════════════════
#  YOLO DEDEKTÖR
# ═══════════════════════════════════════════════════════════════
class YoloDedektoru:
    """
    Pi kamerasından YOLO ile hedef tespit & takip.
    Sonuçlar UcusDurumu'na yazılır.
    İşlenmiş kareler video stream'e gönderilir.
    """

    def __init__(self, cfg: Config, durum: UcusDurumu):
        self.cfg     = cfg
        self.durum   = durum
        self.model   = None
        self.kamera  = None
        self.running = False
        self._thread = None
        self._lock   = threading.Lock()

        # Takip
        self._kilitli   = None
        self._gecmis    = []
        self._kayip     = 0

        # İstatistik
        self.fps          = 0.0
        self._kare_sayisi = 0
        self._t0          = time.time()

        # Stream callback
        self._stream_cb   = None

        # Son kare (yer ist. için)
        self._son_kare    = None

    def stream_callback_ayarla(self, cb):
        """Video stream gönderici callback'i ayarla"""
        self._stream_cb = cb

    # ── Başlatma ──────────────────────────────────────────────
    def yukle(self) -> bool:
        if not YOLO_OK:
            log.error("ultralytics yüklü değil!")
            return False
        try:
            log.info(f"YOLO modeli yükleniyor: {self.cfg.YOLO_MODEL}")
            self.model = YOLO(self.cfg.YOLO_MODEL)
            log.info("✅ YOLO hazır")
            return True
        except Exception as e:
            log.error(f"YOLO model hatası: {e}")
            return False

    def kamera_ac(self) -> bool:
        try:
            # Raspberry Pi kamerası için özel backend
            if self.cfg.KAMERA_ID == 0:
                self.kamera = cv2.VideoCapture(
                    0, cv2.CAP_V4L2)
            else:
                self.kamera = cv2.VideoCapture(
                    self.cfg.KAMERA_ID)

            if not self.kamera.isOpened():
                log.error(
                    f"Kamera açılamadı: {self.cfg.KAMERA_ID}")
                return False

            # Kamera ayarları
            self.kamera.set(
                cv2.CAP_PROP_FRAME_WIDTH,
                self.cfg.KAMERA_GENISLIK)
            self.kamera.set(
                cv2.CAP_PROP_FRAME_HEIGHT,
                self.cfg.KAMERA_YUKSEKLIK)
            self.kamera.set(
                cv2.CAP_PROP_FPS,
                self.cfg.KAMERA_FPS)
            self.kamera.set(
                cv2.CAP_PROP_BUFFERSIZE, 1)

            w = int(self.kamera.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(self.kamera.get(cv2.CAP_PROP_FRAME_HEIGHT))
            f = self.kamera.get(cv2.CAP_PROP_FPS)
            log.info(f"✅ Kamera açıldı: {w}x{h} @{f}fps")
            return True

        except Exception as e:
            log.error(f"Kamera hatası: {e}")
            return False

    def baslat(self) -> bool:
        if not self.model or not self.kamera:
            return False
        self.running = True
        self._thread = threading.Thread(
            target=self._dongu,
            name="YOLO-Dedektör",
            daemon=True
        )
        self._thread.start()
        log.info("YOLO algılama başladı")
        return True

    def durdur(self):
        self.running = False
        if self.kamera:
            self.kamera.release()
        self._kilitli = None
        self.durum.update({
            "kilitlenme": False,
            "hedef_x": 0, "hedef_y": 0,
            "hedef_w": 0, "hedef_h": 0,
        })
        log.info("YOLO durduruldu")

    # ── Dış arayüz ────────────────────────────────────────────
    def get_kare(self):
        """Son işlenmiş kareyi döndür (stream için)"""
        with self._lock:
            return (self._son_kare.copy()
                    if self._son_kare is not None else None)

    # ── Ana döngü ─────────────────────────────────────────────
    def _dongu(self):
        while self.running:
            ret, kare = self.kamera.read()
            if not ret:
                log.warning("Kamera karesi okunamadı")
                time.sleep(0.01)
                continue

            # YOLO inferans
            try:
                sonuclar   = self.model(
                    kare,
                    conf=self.cfg.YOLO_GUVEN,
                    iou=self.cfg.YOLO_IOU,
                    verbose=False
                )
                tespitler  = self._isle(sonuclar)
                self._takip(tespitler)
                annotated  = self._ciz(kare.copy(), tespitler)

            except Exception as e:
                log.error(f"YOLO inferans hatası: {e}")
                annotated = kare.copy()

            # Son kareyi kaydet
            with self._lock:
                self._son_kare = annotated

            # Stream callback
            if self._stream_cb:
                try:
                    self._stream_cb(annotated)
                except Exception as e:
                    log.warning(f"Stream callback hatası: {e}")

            # FPS hesapla
            self._kare_sayisi += 1
            if self._kare_sayisi % 30 == 0:
                gecen    = time.time() - self._t0
                self.fps = self._kare_sayisi / gecen
                log.debug(f"YOLO FPS: {self.fps:.1f}")

    def _isle(self, sonuclar) -> list:
        """YOLO sonuçlarını parse et"""
        tespitler = []
        for r in sonuclar:
            for box in r.boxes:
                cid  = int(box.cls[0])
                isim = self.model.names[cid]
                if isim not in self.cfg.HEDEF_SINIFLAR:
                    continue
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                tespitler.append({
                    "class":      isim,
                    "confidence": float(box.conf[0]),
                    "bbox":  [int(x1), int(y1),
                               int(x2), int(y2)],
                    "center":[int((x1+x2)/2),
                               int((y1+y2)/2)],
                    "width": int(x2 - x1),
                    "height":int(y2 - y1),
                })
        return tespitler

    def _takip(self, tespitler):
        """Merkez-mesafe tabanlı takip algoritması"""
        if not tespitler:
            if self._kilitli:
                self._kayip += 1
                if self._kayip > self.cfg.MAX_KAYIP_KARE:
                    self._hedef_kaybet()
            return

        # İlk kilitleme
        if self._kilitli is None:
            best = max(tespitler,
                       key=lambda x: x["confidence"])
            self._kilitle(best)
            return

        # Mevcut hedefe en yakın tespiti bul
        lc       = self._kilitli["center"]
        en_iyi   = None
        en_kucuk = float("inf")

        for d in tespitler:
            dc   = d["center"]
            dist = math.hypot(
                lc[0]-dc[0], lc[1]-dc[1])
            sdiff = (
                abs(self._kilitli["width"] - d["width"]) +
                abs(self._kilitli["height"]- d["height"])
            )
            skor = dist + sdiff * 0.5
            if skor < en_kucuk and dist < 150:
                en_kucuk = skor
                en_iyi   = d

        if en_iyi:
            self._kilitli = en_iyi
            self._gecmis.append(en_iyi)
            if len(self._gecmis) > 10:
                self._gecmis.pop(0)
            self._kayip = 0
            self._durum_guncelle(en_iyi)
        else:
            self._kayip += 1
            if self._kayip > self.cfg.MAX_KAYIP_KARE:
                self._hedef_kaybet()

    def _kilitle(self, tespit: dict):
        self._kilitli = tespit
        self._gecmis  = [tespit]
        self._kayip   = 0
        self._durum_guncelle(tespit)
        log.info(
            f"🎯 Hedef KİLİTLENDİ: {tespit['class']} "
            f"güven={tespit['confidence']:.2f} "
            f"merkez={tespit['center']}")

    def _hedef_kaybet(self):
        log.warning("❌ Hedef kaybedildi")
        self._kilitli = None
        self._gecmis  = []
        self._kayip   = 0
        self.durum.update({
            "kilitlenme":  False,
            "hedef_x":     0,
            "hedef_y":     0,
            "hedef_w":     0,
            "hedef_h":     0,
            "hedef_sinif": "",
            "hedef_guven": 0.0,
        })

    def _durum_guncelle(self, tespit: dict):
        self.durum.update({
            "kilitlenme":  True,
            "hedef_x":     tespit["center"][0],
            "hedef_y":     tespit["center"][1],
            "hedef_w":     tespit["width"],
            "hedef_h":     tespit["height"],
            "hedef_sinif": tespit["class"],
            "hedef_guven": tespit["confidence"],
        })

    def _ciz(self, kare, tespitler) -> np.ndarray:
        """Tespit kutularını ve HUD'u çiz"""
        # Tespitler (mavi)
        for d in tespitler:
            x1, y1, x2, y2 = d["bbox"]
            cv2.rectangle(
                kare, (x1,y1), (x2,y2), (255,140,0), 2)
            cv2.putText(
                kare,
                f"{d['class']} {d['confidence']:.2f}",
                (x1, y1-8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45, (255,140,0), 1
            )

        # Kilitli hedef (yeşil)
        if self._kilitli:
            x1,y1,x2,y2 = self._kilitli["bbox"]
            cx, cy       = self._kilitli["center"]

            cv2.rectangle(
                kare, (x1,y1), (x2,y2), (0,255,100), 3)

            # Artı işareti
            sz = 18
            cv2.line(kare, (cx-sz,cy),(cx+sz,cy),
                     (0,255,100), 2)
            cv2.line(kare, (cx,cy-sz),(cx,cy+sz),
                     (0,255,100), 2)
            cv2.circle(kare, (cx,cy), sz-4,
                       (0,255,100), 1)

            cv2.putText(
                kare,
                f"LOCKED: {self._kilitli['class']}",
                (x1, y1-10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (0,255,100), 2
            )

            # Takip izi
            for i in range(1, len(self._gecmis)):
                p1 = tuple(self._gecmis[i-1]["center"])
                p2 = tuple(self._gecmis[i]["center"])
                cv2.line(kare, p1, p2, (0,255,255), 1)

        # HUD
        cv2.putText(
            kare, f"FPS:{self.fps:.1f}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0,212,255), 2
        )
        st  = "LOCKED" if self._kilitli else "SEARCHING"
        col = (0,255,100) if self._kilitli else (255,59,92)
        cv2.putText(
            kare, st, (10, 52),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65, col, 2
        )

        # Telemetri overlay
        d   = self.durum.snapshot()
        hud = [
            f"ALT: {d['irtifa']:.1f}m",
            f"SPD: {d['hiz']:.1f}m/s",
            f"HDG: {d['yonelme']:.0f}",
            f"BAT: %{d['batarya_yuzde']}",
            f"MOD: {d['mod']}",
        ]
        for i, txt in enumerate(hud):
            cv2.putText(
                kare, txt,
                (kare.shape[1]-140, 24+i*22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (200,200,200), 1
            )
        return kare


# ═══════════════════════════════════════════════════════════════
#  VIDEO STREAM YÖNETİCİSİ
# ═══════════════════════════════════════════════════════════════
class VideoStreamYoneticisi:
    """
    İşlenmiş video karelerini UDP üzerinden
    yer istasyonuna gönderir (MJPEG).
    """

    def __init__(self, cfg: Config):
        self.cfg     = cfg
        self._sock   = None
        self._aktif  = False
        self._kalite = 70   # JPEG kalitesi (0-100)

    def baslat(self) -> bool:
        try:
            self._sock  = socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM)
            self._aktif = True
            log.info(
                f"✅ Video stream hazır → "
                f"{self.cfg.YER_ISTASYONU_IP}:"
                f"{self.cfg.YER_ISTASYONU_PORT}")
            return True
        except Exception as e:
            log.error(f"Stream soketi hatası: {e}")
            return False

    def durdur(self):
        self._aktif = False
        if self._sock:
            self._sock.close()

    def kare_gonder(self, kare: np.ndarray):
        """Tek kareyi UDP ile gönder (callback olarak kullanılır)"""
        if not self._aktif or self._sock is None:
            return
        try:
            # JPEG encode
            ret, buf = cv2.imencode(
                '.jpg', kare,
                [cv2.IMWRITE_JPEG_QUALITY, self._kalite]
            )
            if not ret:
                return

            data    = buf.tobytes()
            max_pkt = 60000  # UDP max

            # Büyük kareleri bölerek gönder
            if len(data) <= max_pkt:
                self._sock.sendto(
                    data,
                    (self.cfg.YER_ISTASYONU_IP,
                     self.cfg.YER_ISTASYONU_PORT)
                )
            else:
                # Parçalı gönderim
                parca_sayisi = math.ceil(len(data)/max_pkt)
                for i in range(parca_sayisi):
                    parca = data[i*max_pkt:(i+1)*max_pkt]
                    baslik = struct.pack(
                        '!HHH', i, parca_sayisi, len(parca))
                    self._sock.sendto(
                        baslik + parca,
                        (self.cfg.YER_ISTASYONU_IP,
                         self.cfg.YER_ISTASYONU_PORT)
                    )

        except Exception as e:
            log.warning(f"Stream gönderim hatası: {e}")


# ═══════════════════════════════════════════════════════════════
#  TELEMETRİ YÖNETİCİSİ
# ═══════════════════════════════════════════════════════════════
class TelemetriYoneticisi:
    """
    UcusDurumu verilerini periyodik olarak
    yarışma sunucusuna gönderir.
    """

    def __init__(self, cfg: Config, durum: UcusDurumu):
        self.cfg     = cfg
        self.durum   = durum
        self.client  = None
        self.running = False
        self._thread = None

        # İstatistik
        self.gonderilen = 0
        self.hatali     = 0
        self.son_yanit  = None

    def baglan(self) -> bool:
        if not TRANSMIT_OK:
            log.error("transmit.py bulunamadı!")
            return False
        try:
            log.info(
                f"Sunucuya bağlanılıyor: {self.cfg.SUNUCU_URL}")
            self.client = SavasanIHAClient(
                self.cfg.SUNUCU_URL,
                self.cfg.KULLANICI,
                self.cfg.SIFRE
            )
            if self.client.giris_yap():
                log.info("✅ Sunucu bağlantısı kuruldu")
                return True
            log.error("❌ Sunucu girişi başarısız!")
        except Exception as e:
            log.error(f"Sunucu bağlantı hatası: {e}")
        return False

    def baslat(self):
        self.running = True
        self._thread = threading.Thread(
            target=self._dongu,
            name="Telemetri-Gonderici",
            daemon=True
        )
        self._thread.start()
        log.info(
            f"Telemetri gönderimi başladı "
            f"({self.cfg.TELEMETRI_HZ} Hz)")

    def durdur(self):
        self.running = False
        log.info(
            f"Telemetri durduruldu – "
            f"Gönderilen: {self.gonderilen} "
            f"Hatalı: {self.hatali}")

    def paket_olustur(self) -> dict:
        """UcusDurumu → TelemetriPaketi dönüşümü"""
        d = self.durum.snapshot()
        return TelemetriPaketi.olustur(
            takim_numarasi  = self.cfg.TAKIM_NO,
            iha_enlem       = d["enlem"],
            iha_boylam      = d["boylam"],
            iha_irtifa      = d["irtifa"],
            iha_dikilme     = d["pitch"],
            iha_yonelme     = int(d["yonelme"]),
            iha_yatis       = d["roll"],
            iha_hiz         = d["hiz"],
            iha_batarya     = int(d["batarya_yuzde"]),
            iha_otonom      = 1,
            iha_kilitlenme  = 1 if d["kilitlenme"] else 0,
            hedef_merkez_x  = d["hedef_x"],
            hedef_merkez_y  = d["hedef_y"],
            hedef_genislik  = d["hedef_w"],
            hedef_yukseklik = d["hedef_h"],
        )

    def _dongu(self):
        aralik = 1.0 / self.cfg.TELEMETRI_HZ
        while self.running:
            t0 = time.time()
            try:
                paket = self.paket_olustur()
                yanit = self.client.telemetri_gonder(paket)
                self.gonderilen  += 1
                self.son_yanit    = yanit

                if yanit:
                    tc = len(yanit.get("konumBilgileri", []))
                    log.info(
                        f"📡 Telemetri #{self.gonderilen} "
                        f"gönderildi – {tc} takım")
                else:
                    log.warning("Sunucudan yanıt alınamadı")

            except Exception as e:
                self.hatali += 1
                log.error(f"Telemetri gönderim hatası: {e}")
                # Yeniden bağlan
                if self.hatali % 5 == 0:
                    log.info("Sunucuya yeniden bağlanılıyor...")
                    self.baglan()

            # Zamanlama
            gecen = time.time() - t0
            bekle = aralik - gecen
            if bekle > 0:
                time.sleep(bekle)


# ═══════════════════════════════════════════════════════════════
#  WATCHDOG
# ═══════════════════════════════════════════════════════════════
class Watchdog:
    """
    Kritik sistemleri izler.
    Bağlantı kopması, düşük batarya vb. durumları yönetir.
    """

    def __init__(self, cfg: Config, durum: UcusDurumu,
                 mavlink: MAVLinkYoneticisi):
        self.cfg     = cfg
        self.durum   = durum
        self.mavlink = mavlink
        self.running = False
        self._thread = None
        self._uyarilar = set()

    def baslat(self):
        self.running = True
        self._thread = threading.Thread(
            target=self._dongu,
            name="Watchdog",
            daemon=True
        )
        self._thread.start()
        log.info("Watchdog başladı")

    def durdur(self):
        self.running = False

    def _dongu(self):
        while self.running:
            try:
                self._kontrol_et()
            except Exception as e:
                log.error(f"Watchdog hatası: {e}")
            time.sleep(1.0)

    def _kontrol_et(self):
        d   = self.durum.snapshot()
        now = time.time()

        # GPS bağlantısı
        guncelleme = now - d.get("son_guncelleme", now)
        if guncelleme > self.cfg.WATCHDOG_SURE:
            if "gps_koptu" not in self._uyarilar:
                log.critical(
                    f"⚠️  GPS/MAVLink verisi {guncelleme:.1f}s "
                    f"alınamadı!")
                self._uyarilar.add("gps_koptu")
        else:
            self._uyarilar.discard("gps_koptu")

        # Düşük batarya
        bat = d.get("batarya_yuzde", 100)
        if bat < self.cfg.MIN_BATARYA:
            if "dusuk_batarya" not in self._uyarilar:
                log.critical(
                    f"🔋 Düşük batarya: %{bat} → RTL!")
                self.mavlink.rtl()
                self._uyarilar.add("dusuk_batarya")

        # Max irtifa kontrolü
        irtifa = d.get("irtifa", 0)
        if irtifa > self.cfg.MAX_IRTIFA:
            if "max_irtifa" not in self._uyarilar:
                log.warning(
                    f"⚠️  Max irtifa aşıldı: {irtifa:.1f}m")
                self._uyarilar.add("max_irtifa")
        else:
            self._uyarilar.discard("max_irtifa")

        # GPS fix kalitesi
        fix = d.get("gps_fix", 0)
        if fix < 3 and d.get("armed", False):
            if "zayif_gps" not in self._uyarilar:
                log.warning(
                    f"⚠️  Zayıf GPS fix: {fix} "
                    f"(uydu: {d.get('gps_uydu',0)})")
                self._uyarilar.add("zayif_gps")
        else:
            self._uyarilar.discard("zayif_gps")


# ═══════════════════════════════════════════════════════════════
#  VERİ LOGGER
# ═══════════════════════════════════════════════════════════════
class VeriLogger:
    """Uçuş verilerini CSV olarak kaydeder"""

    def __init__(self, cfg: Config):
        self.cfg     = cfg
        self._dosya  = None
        self._writer = None
        self.running = False
        self._thread = None

    def baslat(self, durum: UcusDurumu):
        if not self.cfg.VERI_LOG_AKTIF:
            return

        os.makedirs(self.cfg.LOG_KLASOR, exist_ok=True)
        dosya_adi = os.path.join(
            self.cfg.LOG_KLASOR,
            f"ucus_{datetime.now():%Y%m%d_%H%M%S}.csv"
        )

        import csv
        self._dosya  = open(dosya_adi, 'w',
                            newline='', encoding='utf-8')
        self._writer = csv.writer(self._dosya)

        # Başlık satırı
        self._writer.writerow([
            "zaman", "enlem", "boylam", "irtifa",
            "hiz", "yonelme", "roll", "pitch",
            "batarya", "mod", "armed",
            "kilitlenme", "hedef_x", "hedef_y",
        ])

        self.running = True
        self._durum  = durum
        self._thread = threading.Thread(
            target=self._dongu,
            name="VeriLogger",
            daemon=True
        )
        self._thread.start()
        log.info(f"Veri kaydı başladı: {dosya_adi}")

    def durdur(self):
        self.running = False
        if self._dosya:
            self._dosya.flush()
            self._dosya.close()

    def _dongu(self):
        while self.running:
            try:
                d = self._durum.snapshot()
                self._writer.writerow([
                    datetime.now().isoformat(),
                    d["enlem"], d["boylam"], d["irtifa"],
                    d["hiz"], d["yonelme"],
                    d["roll"], d["pitch"],
                    d["batarya_yuzde"],
                    d["mod"], d["armed"],
                    d["kilitlenme"],
                    d["hedef_x"], d["hedef_y"],
                ])
            except Exception as e:
                log.warning(f"Log yazma hatası: {e}")
            time.sleep(0.5)


# ═══════════════════════════════════════════════════════════════
#  ANA İHA SİSTEMİ
# ═══════════════════════════════════════════════════════════════
class IHASistemi:
    """
    Tüm alt sistemleri koordine eder.
    Başlatma sırası ve graceful shutdown yönetir.
    """

    def __init__(self):
        self.cfg      = Config()
        self.durum    = UcusDurumu()

        # Alt sistemler
        self.mavlink  = MAVLinkYoneticisi(self.cfg, self.durum)
        self.yolo     = YoloDedektoru(self.cfg, self.durum)
        self.stream   = VideoStreamYoneticisi(self.cfg)
        self.telemetri= TelemetriYoneticisi(self.cfg, self.durum)
        self.watchdog = Watchdog(
            self.cfg, self.durum, self.mavlink)
        self.veri_log = VeriLogger(self.cfg)

        self.calisiyor = False

        # Sinyal yakalama
        signal.signal(signal.SIGINT,  self._kapat_signal)
        signal.signal(signal.SIGTERM, self._kapat_signal)

    # ── Başlatma ──────────────────────────────────────────────
    def baslat(self):
        self._banner()

        basarili = []
        basarisiz = []

        # 1. MAVLink
        log.info("=" * 40)
        log.info("[1/5] MAVLink / Pixhawk...")
        if self.mavlink.baglan():
            self.mavlink.baslat()
            basarili.append("MAVLink")
        else:
            basarisiz.append("MAVLink")
            log.warning("MAVLink olmadan devam ediliyor")

        # 2. YOLO + Kamera
        log.info("[2/5] YOLO + Kamera...")
        if self.yolo.yukle() and self.yolo.kamera_ac():
            # Video stream callback
            if self.cfg.STREAM_AKTIF:
                if self.stream.baslat():
                    self.yolo.stream_callback_ayarla(
                        self.stream.kare_gonder)
                    basarili.append("VideoStream")
            self.yolo.baslat()
            basarili.append("YOLO")
        else:
            basarisiz.append("YOLO")
            log.warning("YOLO olmadan devam ediliyor")

        # 3. Telemetri
        log.info("[3/5] Yarışma Sunucusu...")
        if self.telemetri.baglan():
            self.telemetri.baslat()
            basarili.append("Telemetri")
        else:
            basarisiz.append("Telemetri")

        # 4. Watchdog
        log.info("[4/5] Watchdog...")
        self.watchdog.baslat()
        basarili.append("Watchdog")

        # 5. Veri Logger
        log.info("[5/5] Veri Logger...")
        self.veri_log.baslat(self.durum)
        basarili.append("VeriLogger")

        # Durum raporu
        log.info("=" * 40)
        log.info(
            f"✅ Aktif: {', '.join(basarili)}")
        if basarisiz:
            log.warning(
                f"⚠️  Pasif: {', '.join(basarisiz)}")
        log.info("Sistem hazır – Ctrl+C ile durdur")
        log.info("=" * 40)

        self.calisiyor = True
        self._durum_dongusu()

    def _durum_dongusu(self):
        """Ana thread: terminal durum ekranı"""
        while self.calisiyor:
            try:
                d = self.durum.snapshot()
                self._terminal_goster(d)
                time.sleep(0.5)
            except KeyboardInterrupt:
                break

        self._temizle()

    def _terminal_goster(self, d: dict):
        """Terminal durum satırı"""
        kilit = (
            f"🎯 {d['hedef_sinif']}({d['hedef_guven']:.2f})"
            if d["kilitlenme"] else "🔍 ARANIYOR"
        )
        arm_str = "🟢ARM" if d["armed"] else "🔴DIS"
        gps_str = f"GPS:{d['gps_fix']}/{d['gps_uydu']}"

        print(
            f"\r"
            f"{arm_str} "
            f"MOD:{d['mod']:<10} "
            f"LAT:{d['enlem']:10.6f} "
            f"LON:{d['boylam']:10.6f} "
            f"ALT:{d['irtifa']:6.1f}m "
            f"HIZ:{d['hiz']:5.1f}m/s "
            f"HDG:{d['yonelme']:5.1f}° "
            f"BAT:%{d['batarya_yuzde']:3d} "
            f"{gps_str} "
            f"FPS:{self.yolo.fps:4.1f} "
            f"{kilit}   ",
            end="",
            flush=True
        )

    def _banner(self):
        print("""
╔══════════════════════════════════════════════════╗
║         BÜRKÜT-VTOL İHA SİSTEMİ v1.0            ║
║   MAVLink + YOLO + Video Stream + Telemetri      ║
╚══════════════════════════════════════════════════╝
        """)

    def _kapat_signal(self, *args):
        print()
        log.info("Kapatma sinyali alındı...")
        self.calisiyor = False

    def _temizle(self):
        log.info("Sistemler kapatılıyor...")
        self.watchdog.durdur()
        self.telemetri.durdur()
        self.yolo.durdur()
        self.stream.durdur()
        self.mavlink.durdur()
        self.veri_log.durdur()

        # Özet
        d = self.durum.snapshot()
        log.info("=" * 40)
        log.info("UÇUŞ ÖZETI")
        log.info(
            f"  Uçuş süresi : "
            f"{d['ucus_suresi']/60:.1f} dakika")
        log.info(
            f"  Telemetri   : "
            f"{self.telemetri.gonderilen} paket")
        log.info(
            f"  MAVLink msg : "
            f"{self.mavlink.alinan_mesaj}")
        log.info("=" * 40)


# ─────────────────────────────────────────────────────────────
if __name__ == "__main__":
    # Config'i komut satırı argümanlarıyla override et
    if len(sys.argv) > 1:
        for arg in sys.argv[1:]:
            if "=" in arg:
                k, v = arg.split("=", 1)
                if hasattr(Config, k.upper()):
                    setattr(Config, k.upper(), v)
                    log.info(f"Config: {k.upper()} = {v}")

    IHASistemi().baslat()