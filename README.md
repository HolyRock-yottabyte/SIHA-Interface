# BÜRKÜT-VTOL İHA Sistemi

TEKNOFEST **Savaşan İHA** Yarışması için geliştirilmiş, otonom uçuş, gerçek zamanlı görüntü işleme (YOLOv8) ve yarışma sunucusu ile haberleşmeyi bir araya getiren İHA (İnsansız Hava Aracı) ve Yer İstasyonu yazılım paketi.

Sistem iki ana bileşenden oluşur:

- **İHA tarafı** (`iha_system.py`) — Raspberry Pi / Jetson Nano üzerinde çalışır; Pixhawk ile MAVLink üzerinden haberleşir, kamera görüntüsünü YOLOv8 ile işleyerek hedef tespiti/kilitlenme yapar, telemetriyi yarışma sunucusuna iletir.
- **Yer İstasyonu** (`yer_istasyonu.py`) — PC üzerinde çalışan PyQt5 tabanlı kokpit arayüzü; canlı video, harita, uçuş göstergeleri (irtifa, hız, pusula, batarya, GPS) ve MAVLink proxy üzerinden komut gönderimini sağlar.

## İçindekiler

- [Özellikler](#özellikler)
- [Proje Yapısı](#proje-yapısı)
- [Gereksinimler](#gereksinimler)
- [Kurulum](#kurulum)
- [Yapılandırma](#yapılandırma)
- [Kullanım](#kullanım)
- [Uçuş Kayıtları](#uçuş-kayıtları)
- [Katkıda Bulunma](#katkıda-bulunma)
- [Lisans](#lisans)

## Özellikler

- **MAVLink entegrasyonu** (`pymavlink`): Pixhawk ile bağlantı, ARM/DISARM, kalkış, iniş, RTL, mod değiştirme, waypoint'e gitme
- **Gerçek zamanlı nesne tespiti**: YOLOv8 (`ultralytics`) ile hedef sınıflarının tespiti, takibi ve kilitlenme mantığı
- **Telemetri**: Yapılandırılabilir frekansta (Hz) yarışma sunucusuna telemetri paketi gönderimi
- **Video Stream**: İHA'dan yer istasyonuna canlı görüntü aktarımı
- **Watchdog**: Bağlantı kopması durumunda otomatik güvenlik önlemleri
- **Uçuş verisi loglama**: Her uçuş için `.log` ve `.csv` formatında otomatik kayıt
- **Yer istasyonu arayüzü**: Analog göstergeler (irtifa, hız, attitude, pusula, batarya, GPS), canlı harita (Leaflet tabanlı HTML harita), takım listesi ve log paneli
- **MAVLink Proxy**: Yer istasyonundan İHA'ya komut iletimi
- **Örnek yarışma sunucusu** (`server.py`): Giriş, telemetri, kilitlenme/kamikaze bilgisi ve QR/HSS koordinatı uç noktalarını simüle eden Flask sunucusu — gerçek yarışma sunucusu olmadan test için kullanılır

## Proje Yapısı

```
siha/
├── iha_system.py          # İHA tarafı ana sistem (MAVLink + YOLO + telemetri + watchdog + logger)
├── yer_istasyonu.py        # Yer istasyonu PyQt5 arayüzü (en güncel/kapsamlı sürüm)
├── transmit.py              # Yarışma sunucusu haberleşme istemcisi (SavasanIHAClient)
├── server.py                 # Yerel test/simülasyon amaçlı örnek Flask sunucusu
├── ucus.py                    # Uçuş göstergeleri (analog gauge) bileşenleri
├── allinone.py                 # transmit.py ile aynı istemci sınıfının tek dosyalık kopyası
├── main.py, mainv1.py … mainv5.py   # Arayüzün geliştirme sürecindeki ara sürümleri (deneme/prototip)
├── yolov8n.pt                   # YOLOv8 nano önceden eğitilmiş model ağırlıkları
├── ucus_kayitlari/                # Otomatik oluşturulan uçuş kayıtları (CSV)
├── ys_map.html / temp_map.html      # Yer istasyonu harita bileşeni için oluşturulan HTML dosyaları
└── *.log                              # Uçuş oturumu log dosyaları
```

> **Not:** `main.py` ve `mainv1.py`–`mainv5.py` dosyaları, `yer_istasyonu.py` arayüzünün geliştirme sürecindeki ara/prototip sürümleridir. Üretimde kullanılacak güncel ve kapsamlı arayüz `yer_istasyonu.py` dosyasıdır.

## Gereksinimler

- Python 3.9+
- [PyQt5](https://pypi.org/project/PyQt5/) ve `PyQtWebEngine` (yer istasyonu arayüzü ve harita için)
- [OpenCV](https://pypi.org/project/opencv-python/) (`opencv-python`)
- [NumPy](https://pypi.org/project/numpy/)
- [pymavlink](https://pypi.org/project/pymavlink/) (Pixhawk/MAVLink haberleşmesi için)
- [ultralytics](https://pypi.org/project/ultralytics/) (YOLOv8 nesne tespiti için)
- [Flask](https://pypi.org/project/Flask/) (yalnızca test sunucusu `server.py` için)
- [Requests](https://pypi.org/project/requests/) (yarışma sunucusu istemcisi için)

Hızlı kurulum için örnek bir `requirements.txt`:

```txt
PyQt5
PyQtWebEngine
opencv-python
numpy
pymavlink
ultralytics
flask
requests
```

## Kurulum

```bash
# Depoyu klonlayın
git clone <bu-deponun-url'si>
cd siha

# Sanal ortam oluşturun (önerilir)
python -m venv venv
source venv/bin/activate   # Windows: venv\Scripts\activate

# Bağımlılıkları yükleyin
pip install -r requirements.txt
```

`pymavlink` ve `ultralytics` opsiyonel bağımlılıklardır; kurulu değilse ilgili özellikler (MAVLink/YOLO) devre dışı kalır ancak sistem yine de ayakta kalacak şekilde tasarlanmıştır.

## Yapılandırma

`iha_system.py` içindeki `Config` sınıfı tüm sistem parametrelerini içerir. Önemli alanlar:

| Alan | Açıklama | Varsayılan |
|---|---|---|
| `SUNUCU_URL`, `KULLANICI`, `SIFRE`, `TAKIM_NO` | Yarışma sunucusu bağlantı bilgileri | — |
| `MAVLINK_BAGLANTI` | Pixhawk bağlantı adresi (USB/UART/SITL) | `/dev/ttyACM0` |
| `KAMERA_ID`, `KAMERA_GENISLIK`, `KAMERA_YUKSEKLIK`, `KAMERA_FPS` | Kamera ayarları | `0`, `640`, `480`, `30` |
| `YOLO_MODEL`, `YOLO_GUVEN`, `YOLO_IOU`, `HEDEF_SINIFLAR` | YOLO tespit ayarları | `yolov8n.pt`, `0.50`, `0.45` |
| `STREAM_PORT`, `YER_ISTASYONU_IP`, `YER_ISTASYONU_PORT` | Video stream ayarları | `5600` |
| `PROXY_PORT` | Yer istasyonundan MAVLink proxy portu | `14550` |
| `MIN_BATARYA`, `MIN_IRTIFA`, `HEDEF_IRTIFA`, `MAX_IRTIFA` | Görev/güvenlik sınırları | `20`, `5.0`, `50.0`, `120.0` |
| `WATCHDOG_SURE` | Bağlantı kopma eşiği (sn) | `5.0` |

Parametreler, komut satırından `anahtar=değer` biçiminde de override edilebilir:

```bash
python iha_system.py MAVLINK_BAGLANTI=udp:127.0.0.1:14550 TAKIM_NO=3
```

## Kullanım

### 1. Test sunucusunu başlatın (isteğe bağlı, gerçek yarışma sunucusu yoksa)

```bash
python server.py
```

### 2. İHA sistemini başlatın (Raspberry Pi / Jetson üzerinde)

```bash
python iha_system.py
```

### 3. Yer istasyonunu başlatın (PC üzerinde)

```bash
python yer_istasyonu.py
```

Yer istasyonu arayüzü açıldıktan sonra İHA'ya bağlanabilir, canlı telemetri/görüntü akışını izleyebilir ve harita üzerinden komut gönderebilirsiniz.

## Uçuş Kayıtları

Her uçuş oturumu için `ucus_kayitlari/` klasörüne `ucus_YYYYMMDD_HHMMSS.csv` biçiminde otomatik telemetri kaydı, kök dizine ise `iha_YYYYMMDD_HHMMSS.log` biçiminde sistem log dosyası oluşturulur.

## Katkıda Bulunma

Katkılarınızı memnuniyetle karşılarız:

1. Bu depoyu fork'layın
2. Yeni bir özellik dalı oluşturun (`git checkout -b ozellik/yeni-ozellik`)
3. Değişikliklerinizi commit'leyin (`git commit -m 'Yeni özellik eklendi'`)
4. Dalınızı push'layın (`git push origin ozellik/yeni-ozellik`)
5. Bir Pull Request açın

## Lisans

Bu projenin lisansı henüz belirtilmemiştir. Bir lisans eklemek isterseniz depo köküne `LICENSE` dosyası eklemeniz önerilir.
