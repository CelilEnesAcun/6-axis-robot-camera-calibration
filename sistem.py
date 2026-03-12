import time
import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal

import kamera_modulu
import robot_modulu
import json
import os
from veri_yonetimi import VeriYoneticisi
from kalibrasyon import KalibrasyonMotoru

class SistemWorker(QThread):
    sinyal_kamera = pyqtSignal(np.ndarray)
    sinyal_grafik = pyqtSignal(float, float)
    sinyal_log = pyqtSignal(str)
    sinyal_kalibre_bitti = pyqtSignal()
    sinyal_tag_z = pyqtSignal(dict) 
    sinyal_onay_iste = pyqtSignal(str)
    

    def __init__(self):
        super().__init__()
        self.calistigini_belirt = True
        self.islem_modu = None  
        
        self.kamera = None
        self.robot = robot_modulu.RobotKontrol(log_callback=self.sinyal_log.emit)
        
        self.veri_asistani = VeriYoneticisi(self)
        self.motor_asistani = KalibrasyonMotoru(self)
        
        self.kayitli_tag_pozisyonlari = {} 
        self.kalibre_edilmis_en_iyi_poz = None 
        self.hedef_z_mesafesi = 300.0   
        self.kullanici_onayi_bekleniyor = False
        self.baslangic_zamani = 0
        self.hedeflenen_tag = "MERKEZ"
        self.yakin_tarama_basarili = False
        self.son_basarili_mod = None
        self.acil_durdurma = False
        self.ayarlar = self.ayarlari_yukle()
        self.hedef_z_mesafesi = self.ayarlar["kalibrasyon"]["hedef_z_mesafesi_mm"]

    def bekle_ve_guncelle(self, sure):
        """Robot hareket ederken de TAM APRİLTAG ANALİZİ yapar.
        FPS düşebilir ama hiçbir sinyal kaybedilmez.
        Ham + Kalman verisi kamera_modulu logu sayesinde tümü kaydedilir."""
        baslangic = time.time()

        while time.time() - baslangic < sure:
            if getattr(self, 'acil_durdurma', False):
                raise InterruptedError("E-STOP TETİKLENDİ, İŞLEM İPTAL EDİLDİ!")

            if hasattr(self, 'kamera') and self.kamera and self.kamera.bagli:
                # sadece_goruntu=False (varsayılan) → TAM AprilTag analizi
                # Ham + Kalman logu kamera_modulu içinde otomatik olarak tutuluyor
                cam_data = self.kamera.get_data()

                if cam_data and cam_data.get("image") is not None:
                    self.sinyal_kamera.emit(cam_data["image"])

                    # Grafik ve tag Z sinyallerini her frame'de gönder
                    if "tags_info" in cam_data:
                        self.sinyal_tag_z.emit(
                            {t_id: pos[2] * 1000.0
                             for t_id, pos in cam_data["tags_info"].items()}
                        )

                    # Kalibrasyon modundaysa veriyi de işle (hareket sırasında da!)
                    if self.islem_modu in ("OTO_KALIBRE", "YUKARIDAN_TARAMA"):
                        self.veri_asistani.anlik_veriyi_isle(cam_data, self.baslangic_zamani)

            # sleep yok → maksimum frame hızı (kamera 30fps ile sınırlar)


    def onay_ver(self):
        self.kullanici_onayi_bekleniyor = False
        self.sinyal_log.emit("\n[ONAY] Sonraki aşamaya geçiliyor.")

    def run(self):
        self.sinyal_log.emit("[SİSTEM] Başlatılıyor...")
        # config yükleme mesajını burada (thread başladıktan sonra) logla
        if self.ayarlar:
            self.sinyal_log.emit("[SİSTEM] Ayar dosyası yüklendi.")
        self.kamera = kamera_modulu.Kamera()
        if self.kamera.bagli:
            self.sinyal_log.emit("[SİSTEM] Kamera bağlandı.")
        self.robot.baglan()
        self.robot.kapat()

        veri_toplaniyor = False

        while self.calistigini_belirt:
            cam_data = {"success": False, "image": None}
            if self.kamera and self.kamera.bagli:
                cam_data = self.kamera.get_data()
                if cam_data and cam_data.get("image") is not None:
                    self.sinyal_kamera.emit(cam_data["image"])
                    if "tags_info" in cam_data:
                        self.sinyal_tag_z.emit({t_id: pos[2] * 1000.0 for t_id, pos in cam_data["tags_info"].items()})

                    if self.islem_modu == "OTO_KALIBRE" or self.islem_modu == "YUKARIDAN_TARAMA":
                        self.veri_asistani.anlik_veriyi_isle(cam_data, self.baslangic_zamani)

            if self.islem_modu == "YUKARIDAN_TARAMA" and self.robot.robot is not None:
                self.motor_asistani.yukaridan_taramayi_islet()
                
            elif self.islem_modu == "OTO_KALIBRE" and self.robot.robot is not None:
                self.motor_asistani.otonom_donguyu_islet()

            elif self.islem_modu == "EN_IYI_POZA_GIT" and self.robot.robot is not None:
                self.sinyal_log.emit("\n[İŞLEM] Hedef pozisyona gidiliyor...")
                self.robot.hareket_et(hedef_pose=self.kalibre_edilmis_en_iyi_poz, vel=25.0, acc=60.0)
                self.bekle_ve_guncelle(4.0)
                self.sinyal_log.emit("[TAMAM] Hedefe ulaşıldı.")
                self.islem_modu = None
                self.sinyal_kalibre_bitti.emit()

            elif self.islem_modu == "TOOL2_HAVADAN_GIT" and self.robot.robot is not None:
                self.sinyal_log.emit("\n[İŞLEM] Tool 2 hedefe yönlendiriliyor...")
                res = self.robot.tool2_havadan_git(hedef_pose=self.kalibre_edilmis_en_iyi_poz)
                self.sinyal_log.emit(res)
                self.bekle_ve_guncelle(4.0) 
                self.sinyal_log.emit("[TAMAM] Tool 2 hedefe ulaştı.")
                self.islem_modu = None
                self.sinyal_kalibre_bitti.emit()
                
            elif self.islem_modu == "HEDEF_BUL_KAYDET" and self.robot.robot is not None:
                self.motor_asistani.hedef_bul_ve_kaydet(self.hedeflenen_tag)
                self.islem_modu = None
                self.sinyal_kalibre_bitti.emit()
            time.sleep(0.01)

    def baslat_manuel(self): 
        self.sinyal_log.emit("[SİSTEM] Robota bağlanılıyor...")
        if not self.robot.baglan():
            self.sinyal_log.emit("[HATA] Robot bağlı değil!")
            self.sinyal_kalibre_bitti.emit()
            return
            
        self.islem_modu = "YUKARIDAN_TARAMA"
        self.motor_asistani.yukaridan_asama = 1 
        self.veri_asistani.temizle()
        self.yakin_tarama_basarili = False
        self.sinyal_log.emit("\n[İŞLEM] Yukarıdan tarama başlatıldı.")

    def baslat_otomatik(self):
        self.sinyal_log.emit("[SİSTEM] Robota bağlanılıyor...")
        if not self.robot.baglan():
            self.sinyal_log.emit("[HATA] Robot bağlı değil!")
            self.sinyal_kalibre_bitti.emit()
            return
            
        self.islem_modu = "OTO_KALIBRE"
        self.motor_asistani.oto_asama = 1 
        self.motor_asistani.taslak_harita.clear()
        self.motor_asistani.hassas_harita.clear()
        self.veri_asistani.temizle() 
        
        self.baslangic_zamani = time.time()
        self.yakin_tarama_basarili = False
        self.sinyal_log.emit("\n[İŞLEM] Otonom kalibrasyon başlatıldı.")

    def baslat_en_iyi_poza_git(self):
        self.sinyal_log.emit("[SİSTEM] Robota bağlanılıyor...")
        if self.robot.baglan(): self.islem_modu = "EN_IYI_POZA_GIT"

    def baslat_tool2_havadan_git(self):
        self.sinyal_log.emit("[SİSTEM] Robota bağlanılıyor...")
        if self.robot.baglan(): self.islem_modu = "TOOL2_HAVADAN_GIT"

    def baslat_hedefe_git(self, hedef_id):
        self.sinyal_log.emit(f"[SİSTEM] Robota bağlanılıyor. Hedef: {hedef_id}")
        if self.robot.baglan():
            self.hedeflenen_tag = hedef_id
            self.islem_modu = "HEDEF_BUL_KAYDET"

    def islemi_bitir(self):
        self.veri_asistani.raporlari_olustur(self.hedef_z_mesafesi)
        self.robot.kapat()
        self.sinyal_kalibre_bitti.emit()

    def stop(self):
        self.calistigini_belirt = False
        if self.kamera: self.kamera.stop()
        self.robot.kapat()
        self.wait()
    
    def e_stop_tetikle(self):
        """Acil durum butonu basıldığında tüm sistemi dondurur."""
        self.acil_durdurma = True
        self.islem_modu = None
        self.kullanici_onayi_bekleniyor = False
        
        self.sinyal_log.emit("[ACİL] Acil durdurma tetiklendi. Robot kilitlendi.")
        
        # Fairino robotuna anında donma komutu (StopMotion) gönderiyoruz
        if hasattr(self, 'robot') and hasattr(self.robot, 'robot'):
            try:
                self.robot.robot.StopMotion() 
            except Exception as e:
                self.sinyal_log.emit(f"[HATA] Robot frenlenemedi: {e}")
    
    def ayarlari_yukle(self):
        """config.json dosyasındaki ayarları sisteme çeker."""
        dosya_yolu = "config.json"
        if os.path.exists(dosya_yolu):
            try:
                with open(dosya_yolu, "r", encoding="utf-8") as f:
                    ayarlar = json.load(f)
                    # Bu __init__ içinden çağrılır; sinyal henüz bağlı değil.
                    # Mesaj run() içinde basılacak.
                    return ayarlar
            except Exception as e:
                # __init__ içinde emit çalışmıyor, stderr'e yazalım
                import sys
                print(f"⚠️ [HATA] config.json okunamadı: {e}", file=sys.stderr)
        else:
            import sys
            print("⚠️ [UYARI] config.json bulunamadı! Varsayılan değerler kullanılıyor.", file=sys.stderr)
        
        # Eğer dosya yoksa veya bozuksa program çökmesin diye boş bir şablon döndür
        return {"kalibrasyon": {"sistematik_x_ofset": 0.0, "sistematik_y_ofset": 0.0, "hedef_z_mesafesi_mm": 300.0}}