import time
from PyQt5.QtCore import pyqtSignal, QThread, Qt
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QLabel, QProgressBar, QPushButton
import sys
import kamera_modulu
import robot_modulu


class DonanimTestThread(QThread):
    sinyal_durum = pyqtSignal(str, int)
    sinyal_hata = pyqtSignal(str)
    sinyal_basarili = pyqtSignal()

    def run(self):
        try:
            self.sinyal_durum.emit("Kamera kontrol ediliyor...", 20)
            kamera = kamera_modulu.Kamera()
            
            # 1. KAMERA YOKSA BİLE ANA EKRANA GEÇ!
            if not kamera.bagli:
                self.sinyal_hata.emit("Kamera bağlantısı kurulamadı.")
                time.sleep(2.0) # Yazıyı okuman için 2 saniye bekle
                self.sinyal_basarili.emit() # Devam sinyalini HER TÜRLÜ gönder!
                return
                
            kamera.stop() 
            self.sinyal_durum.emit("Kamera bağlandı. Robot kontrol ediliyor...", 60)
            time.sleep(0.5)

            # 2. ROBOT YOKSA BİLE ANA EKRANA GEÇ!
            robot = robot_modulu.RobotKontrol()
            if not robot.baglan():
                self.sinyal_hata.emit("Robot bağlantısı kurulamadı.")
                time.sleep(2.0)
                self.sinyal_basarili.emit() # Devam sinyalini HER TÜRLÜ gönder!
                return
                
            robot.kapat()

            # HER ŞEY KUSURSUZSA
            self.sinyal_durum.emit("Tüm donanımlar hazır.", 100)
            time.sleep(1.0) 
            self.sinyal_basarili.emit()

        except Exception as e:
            self.sinyal_hata.emit("Başlatma hatası oluştu.")
            time.sleep(2.0)
            self.sinyal_basarili.emit()


class GercekYuklemeEkrani(QWidget):
    # Ana ekrana geçiş izni verecek sinyal
    test_bitti_sinyali = pyqtSignal() 

    def __init__(self):
        super().__init__()
        
        self.setStyleSheet("background-color: #121212;") 

        layout = QVBoxLayout()
        layout.setContentsMargins(50, 50, 50, 50)

        self.lbl_baslik = QLabel("Sistem Başlatılıyor")
        self.lbl_baslik.setAlignment(Qt.AlignCenter)
        self.lbl_baslik.setStyleSheet("color: #00a8ff; font-size: 24px; font-weight: bold; border: none;")
        
        self.lbl_bilgi = QLabel("Sistem kontrolleri başlatılıyor...")
        self.lbl_bilgi.setAlignment(Qt.AlignCenter)
        self.lbl_bilgi.setStyleSheet("color: #cccccc; font-size: 16px; border: none;")

        self.progress_bar = QProgressBar()
        self.progress_bar.setFixedHeight(20)
        self.progress_bar.setTextVisible(False)
        self.progress_bar.setStyleSheet("""
            QProgressBar {
                background-color: #333333;
                border-radius: 10px;
                border: none;
            }
            QProgressBar::chunk {
                background-color: qlineargradient(spread:pad, x1:0, y1:0, x2:1, y2:0, stop:0 #00a8ff, stop:1 #00ff88);
                border-radius: 10px;
            }
        """)

        # --- İŞTE SENİ KURTARACAK OLAN YENİ BUTONLAR ---
        self.btn_layout = QHBoxLayout()
        
        self.btn_devam = QPushButton("Devam Et")
        self.btn_devam.setStyleSheet("background-color: #f39c12; color: white; padding: 10px; border-radius: 8px; font-weight: bold; font-size: 14px;")
        self.btn_devam.hide() # Başlangıçta gizli
        self.btn_devam.clicked.connect(self.test_basarili_oldu) # Hatayı takmaz, direkt ana ekrana atar!

        self.btn_cikis = QPushButton("Programı Kapat")
        self.btn_cikis.setStyleSheet("background-color: #c0392b; color: white; padding: 10px; border-radius: 8px; font-weight: bold; font-size: 14px;")
        self.btn_cikis.hide() # Başlangıçta gizli
        self.btn_cikis.clicked.connect(sys.exit) # Programı tamamen sonlandırır

        self.btn_layout.addWidget(self.btn_devam)
        self.btn_layout.addWidget(self.btn_cikis)

        layout.addStretch()
        layout.addWidget(self.lbl_baslik)
        layout.addSpacing(30)
        layout.addWidget(self.lbl_bilgi)
        layout.addSpacing(20)
        layout.addWidget(self.progress_bar)
        layout.addSpacing(30)
        layout.addLayout(self.btn_layout) # Butonları ekrana ekledik
        layout.addStretch()

        self.setLayout(layout)

        # Arka plan işçisi
        self.test_islemcisi = DonanimTestThread()
        self.test_islemcisi.sinyal_durum.connect(self.durum_guncelle)
        self.test_islemcisi.sinyal_hata.connect(self.hata_goster)
        self.test_islemcisi.sinyal_basarili.connect(self.test_basarili_oldu)

    def testi_baslat(self):
        self.test_islemcisi.start()

    def durum_guncelle(self, mesaj, yuzde):
        self.lbl_bilgi.setText(mesaj)
        self.progress_bar.setValue(yuzde)
        if yuzde == 100:
            self.lbl_bilgi.setStyleSheet("color: #00ff88; font-size: 16px; font-weight: bold; border: none;")

    def hata_goster(self, hata_mesaji):
        # Barı kırmızı yap ve hata mesajını bas
        self.progress_bar.setStyleSheet("""
            QProgressBar { background-color: #333333; border-radius: 10px; border: none; }
            QProgressBar::chunk { background-color: #ff4757; border-radius: 10px; }
        """)
        self.lbl_bilgi.setText(hata_mesaji)
        self.lbl_bilgi.setStyleSheet("color: #ff4757; font-size: 16px; font-weight: bold; border: none;")
        
        # Hata olduğunda kilitli kalmamak için butonları görünür yap!
        self.btn_devam.show()
        self.btn_cikis.show()

    def test_basarili_oldu(self):
        self.test_bitti_sinyali.emit()