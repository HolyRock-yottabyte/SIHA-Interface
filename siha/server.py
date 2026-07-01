from flask import Flask, request, jsonify
from datetime import datetime
import json

app = Flask(__name__)

# Basit kimlik doğrulama
logged_in_users = {}

# Simüle edilmiş takım verileri
team_data = {
    1: {"enlem": 41.5118256, "boylam": 36.11993, "irtifa": 36.0},
    2: {"enlem": 41.5100365, "boylam": 36.11837, "irtifa": 44.0},
    3: {"enlem": 41.5123138, "boylam": 36.12, "irtifa": 32.0}
}

@app.route('/api/giris', methods=['POST'])
def giris():
    """Giriş API"""
    data = request.json
    kadi = data.get('kadi')
    sifre = data.get('sifre')
    
    # Basit doğrulama (gerçek sistemde daha güvenli olmalı)
    if kadi and sifre:
        # IP adresini session olarak kullan
        client_ip = request.remote_addr
        logged_in_users[client_ip] = kadi
        
        # Takım numarasını döndür (örnek olarak 1)
        return "1", 200
    
    return "Geçersiz kullanıcı adı veya şifre", 400

@app.route('/api/sunucusaati', methods=['GET'])
def sunucu_saati():
    """Sunucu saati API"""
    now = datetime.now()
    return jsonify({
        "gun": now.day,
        "saat": now.hour,
        "dakika": now.minute,
        "saniye": now.second,
        "milisaniye": now.microsecond // 1000
    }), 200

@app.route('/api/telemetri_gonder', methods=['POST'])
def telemetri_gonder():
    """Telemetri gönderme API"""
    data = request.json
    
    # Gelen telemetriyi konsola yazdır
    print(f"\n{'='*50}")
    print("Telemetri Alındı:")
    print(json.dumps(data, indent=2, ensure_ascii=False))
    print(f"{'='*50}\n")
    
    # Sunucu saati
    now = datetime.now()
    sunucu_saati = {
        "gun": now.day,
        "saat": now.hour,
        "dakika": now.minute,
        "saniye": now.second,
        "milisaniye": now.microsecond // 1000
    }
    
    # Diğer takımların bilgileri
    konum_bilgileri = []
    gonderilen_takim = data.get('takim_numarasi')
    
    for takim_no, konum in team_data.items():
        if takim_no != gonderilen_takim:  # Kendi takımını gönderme
            konum_bilgileri.append({
                "takim_numarasi": takim_no,
                "iha_enlem": konum["enlem"],
                "iha_boylam": konum["boylam"],
                "iha_irtifa": konum["irtifa"],
                "iha_dikilme": -8.0,
                "iha_yonelme": 127,
                "iha_yatis": 19.0,
                "iha_hizi": 41.0,
                "zaman_farki": 467
            })
    
    return jsonify({
        "sunucusaati": sunucu_saati,
        "konumBilgileri": konum_bilgileri
    }), 200

@app.route('/api/kilitlenme_bilgisi', methods=['POST'])
def kilitlenme_bilgisi():
    """Kilitlenme bilgisi API"""
    data = request.json
    print(f"\n{'='*50}")
    print("Kilitlenme Bilgisi Alındı:")
    print(json.dumps(data, indent=2, ensure_ascii=False))
    print(f"{'='*50}\n")
    return "", 200

@app.route('/api/kamikaze_bilgisi', methods=['POST'])
def kamikaze_bilgisi():
    """Kamikaze bilgisi API"""
    data = request.json
    print(f"\n{'='*50}")
    print("Kamikaze Bilgisi Alındı:")
    print(json.dumps(data, indent=2, ensure_ascii=False))
    print(f"{'='*50}\n")
    return "", 200

@app.route('/api/qr_koordinati', methods=['GET'])
def qr_koordinati():
    """QR koordinatı API"""
    return jsonify({
        "qrEnlem": 41.51238882,
        "qrBoylam": 36.11935778
    }), 200

@app.route('/api/hss_koordinatlari', methods=['GET'])
def hss_koordinatlari():
    """HSS koordinatları API"""
    now = datetime.now()
    
    return jsonify({
        "sunucusaati": {
            "gun": now.day,
            "saat": now.hour,
            "dakika": now.minute,
            "saniye": now.second,
            "milisaniye": now.microsecond // 1000
        },
        "hss_koordinat_bilgileri": [
            {
                "id": 0,
                "hssEnlem": 40.23260922,
                "hssBoylam": 29.00573015,
                "hssYaricap": 50
            },
            {
                "id": 1,
                "hssEnlem": 40.23351019,
                "hssBoylam": 28.99976492,
                "hssYaricap": 50
            },
            {
                "id": 2,
                "hssEnlem": 40.23105297,
                "hssBoylam": 29.00744677,
                "hssYaricap": 75
            }
        ]
    }), 200

if __name__ == '__main__':
    print("=" * 60)
    print("TEKNOFEST 2026 Savaşan İHA Test Sunucusu")
    print("=" * 60)
    print("Sunucu başlatılıyor: http://127.0.0.1:5000")
    print("=" * 60)
    app.run(host='127.0.0.1', port=5000, debug=True)