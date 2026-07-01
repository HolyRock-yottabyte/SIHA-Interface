import requests
import json
from datetime import datetime
from typing import Dict, Optional
import time

class SavasanIHAClient:
    """
    TEKNOFEST 2026 Savaşan İHA Yarışması Haberleşme İstemcisi
    """
    
    def __init__(self, base_url: str, kullanici_adi: str, sifre: str):
        self.base_url = base_url.rstrip('/')
        self.kullanici_adi = kullanici_adi
        self.sifre = sifre
        self.session = requests.Session()
        self.giris_yapildi = False
        
    def giris_yap(self) -> bool:
        """Sunucuya giriş yapar"""
        try:
            url = f"{self.base_url}/api/giris"
            data = {
                "kadi": self.kullanici_adi,
                "sifre": self.sifre
            }
            
            response = self.session.post(url, json=data, timeout=5)
            
            if response.status_code == 200:
                print(f"✓ Giriş başarılı! Takım numarası: {response.text}")
                self.giris_yapildi = True
                return True
            else:
                print(f"✗ Giriş başarısız! Durum kodu: {response.status_code}")
                return False
                
        except requests.exceptions.ConnectionError:
            print("✗ HATA: Sunucuya bağlanılamıyor!")
            print("  Sunucunun çalıştığından emin olun.")
            return False
        except Exception as e:
            print(f"✗ Giriş hatası: {e}")
            return False
    
    def sunucu_saati_al(self) -> Optional[Dict]:
        """Sunucu saatini alır"""
        try:
            url = f"{self.base_url}/api/sunucusaati"
            response = self.session.get(url, timeout=5)
            
            if response.status_code == 200:
                return response.json()
            else:
                print(f"✗ Sunucu saati alınamadı: {response.status_code}")
                return None
                
        except Exception as e:
            print(f"✗ Sunucu saati hatası: {e}")
            return None
    
    def telemetri_gonder(self, telemetri_data: Dict) -> Optional[Dict]:
        """Telemetri verisi gönderir"""
        try:
            url = f"{self.base_url}/api/telemetri_gonder"
            response = self.session.post(url, json=telemetri_data, timeout=5)
            
            if response.status_code == 200:
                return response.json()
            elif response.status_code == 204:
                print("✗ Hata: Gönderilen paketin formatı yanlış")
                return None
            elif response.status_code == 400:
                print(f"✗ Hata 400: {response.text}")
                return None
            else:
                print(f"✗ Telemetri gönderme hatası: {response.status_code}")
                return None
                
        except Exception as e:
            print(f"✗ Telemetri gönderme hatası: {e}")
            return None
    
    def kilitlenme_bilgisi_gonder(self, bitis_zamani: Dict, otonom: bool) -> bool:
        """Kilitlenme bilgisi gönderir"""
        try:
            url = f"{self.base_url}/api/kilitlenme_bilgisi"
            data = {
                "kilitlenmeBitisZamani": bitis_zamani,
                "otonom_kilitlenme": 1 if otonom else 0
            }
            
            response = self.session.post(url, json=data, timeout=5)
            
            if response.status_code == 200:
                print("✓ Kilitlenme bilgisi başarıyla gönderildi")
                return True
            else:
                print(f"✗ Kilitlenme bilgisi gönderilemedi: {response.status_code}")
                return False
                
        except Exception as e:
            print(f"✗ Kilitlenme bilgisi gönderme hatası: {e}")
            return False
    
    def kamikaze_bilgisi_gonder(self, baslangic_zamani: Dict, 
                                bitis_zamani: Dict, qr_metni: str) -> bool:
        """Kamikaze görevi bilgisi gönderir"""
        try:
            url = f"{self.base_url}/api/kamikaze_bilgisi"
            data = {
                "kamikazeBaslangicZamani": baslangic_zamani,
                "kamikazeBitisZamani": bitis_zamani,
                "qrMetni": qr_metni
            }
            
            response = self.session.post(url, json=data, timeout=5)
            
            if response.status_code == 200:
                print("✓ Kamikaze bilgisi başarıyla gönderildi")
                return True
            else:
                print(f"✗ Kamikaze bilgisi gönderilemedi: {response.status_code}")
                return False
                
        except Exception as e:
            print(f"✗ Kamikaze bilgisi gönderme hatası: {e}")
            return False
    
    def qr_koordinati_al(self) -> Optional[Dict]:
        """QR kod koordinatlarını alır"""
        try:
            url = f"{self.base_url}/api/qr_koordinati"
            response = self.session.get(url, timeout=5)
            
            if response.status_code == 200:
                return response.json()
            else:
                print(f"✗ QR koordinatı alınamadı: {response.status_code}")
                return None
                
        except Exception as e:
            print(f"✗ QR koordinatı alma hatası: {e}")
            return None
    
    def hss_koordinatlari_al(self) -> Optional[Dict]:
        """Hava Savunma Sistemi koordinatlarını alır"""
        try:
            url = f"{self.base_url}/api/hss_koordinatlari"
            response = self.session.get(url, timeout=5)
            
            if response.status_code == 200:
                return response.json()
            else:
                print(f"✗ HSS koordinatları alınamadı: {response.status_code}")
                return None
                
        except Exception as e:
            print(f"✗ HSS koordinatları alma hatası: {e}")
            return None


class TelemetriPaketi:
    """Telemetri paketi oluşturucu"""
    
    @staticmethod
    def olustur(takim_numarasi: int, iha_enlem: float, iha_boylam: float,
                iha_irtifa: float, iha_dikilme: float, iha_yonelme: float,
                iha_yatis: float, iha_hiz: float, iha_batarya: int,
                iha_otonom: bool, iha_kilitlenme: bool,
                hedef_merkez_x: int = 0, hedef_merkez_y: int = 0,
                hedef_genislik: int = 0, hedef_yukseklik: int = 0,
                gps_saati: Dict = None) -> Dict:
        
        if gps_saati is None:
            now = datetime.utcnow()
            gps_saati = {
                "saat": now.hour,
                "dakika": now.minute,
                "saniye": now.second,
                "milisaniye": now.microsecond // 1000
            }
        
        return {
            "takim_numarasi": takim_numarasi,
            "iha_enlem": iha_enlem,
            "iha_boylam": iha_boylam,
            "iha_irtifa": iha_irtifa,
            "iha_dikilme": iha_dikilme,
            "iha_yonelme": iha_yonelme,
            "iha_yatis": iha_yatis,
            "iha_hiz": iha_hiz,
            "iha_batarya": iha_batarya,
            "iha_otonom": 1 if iha_otonom else 0,
            "iha_kilitlenme": 1 if iha_kilitlenme else 0,
            "hedef_merkez_X": hedef_merkez_x,
            "hedef_merkez_Y": hedef_merkez_y,
            "hedef_genislik": hedef_genislik,
            "hedef_yukseklik": hedef_yukseklik,
            "gps_saati": gps_saati
        }


# ÖRNEK KULLANIM
if __name__ == "__main__":
    print("\n" + "="*60)
    print("TEKNOFEST 2026 Savaşan İHA İstemci Testi")
    print("="*60 + "\n")
    
    # İstemci oluştur
    client = SavasanIHAClient(
        base_url="http://127.0.0.1:5000",
        kullanici_adi="takimkadi",
        sifre="takimsifresi"
    )
    
    # Sunucuya giriş yap
    if client.giris_yap():
        print()
        
        # 1. Sunucu saatini al
        print("1. Sunucu Saati:")
        sunucu_saati = client.sunucu_saati_al()
        if sunucu_saati:
            print(f"   {json.dumps(sunucu_saati, indent=3, ensure_ascii=False)}\n")
        
        # 2. Telemetri gönder
        print("2. Telemetri Gönderiliyor...")
        telemetri = TelemetriPaketi.olustur(
            takim_numarasi=1,
            iha_enlem=41.508775,
            iha_boylam=36.118335,
            iha_irtifa=38,
            iha_dikilme=7,
            iha_yonelme=210,
            iha_yatis=-30,
            iha_hiz=28,
            iha_batarya=50,
            iha_otonom=True,
            iha_kilitlenme=True,
            hedef_merkez_x=300,
            hedef_merkez_y=230,
            hedef_genislik=30,
            hedef_yukseklik=43
        )
        
        diger_takimlar = client.telemetri_gonder(telemetri)
        if diger_takimlar:
            print("   ✓ Telemetri gönderildi")
            print(f"   Diğer takım sayısı: {len(diger_takimlar.get('konumBilgileri', []))}\n")
        
        # 3. QR koordinatlarını al
        print("3. QR Koordinatı:")
        qr_koordinat = client.qr_koordinati_al()
        if qr_koordinat:
            print(f"   {json.dumps(qr_koordinat, indent=3, ensure_ascii=False)}\n")
        
        # 4. HSS koordinatlarını al
        print("4. HSS Koordinatları:")
        hss_koordinatlari = client.hss_koordinatlari_al()
        if hss_koordinatlari:
            hss_sayisi = len(hss_koordinatlari.get('hss_koordinat_bilgileri', []))
            print(f"   ✓ {hss_sayisi} adet HSS bulundu\n")
        
        # 5. Kilitlenme bilgisi gönder
        print("5. Kilitlenme Bilgisi Gönderiliyor...")
        bitis_zamani = {
            "saat": 11,
            "dakika": 41,
            "saniye": 3,
            "milisaniye": 141
        }
        client.kilitlenme_bilgisi_gonder(bitis_zamani, otonom=True)
        print()
        
        # 6. Kamikaze bilgisi gönder
        print("6. Kamikaze Bilgisi Gönderiliyor...")
        baslangic = {"saat": 11, "dakika": 44, "saniye": 13, "milisaniye": 361}
        bitis = {"saat": 11, "dakika": 44, "saniye": 27, "milisaniye": 874}
        client.kamikaze_bilgisi_gonder(baslangic, bitis, "teknofest2025")
        
        print("\n" + "="*60)
        print("Test Tamamlandı!")
        print("="*60 + "\n")
    else:
        print("\n✗ Sunucuya bağlanılamadı. Lütfen server.py'yi çalıştırın.\n")