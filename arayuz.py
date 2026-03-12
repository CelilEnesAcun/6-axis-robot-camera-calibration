import os
import cv2
import pyqtgraph as pg

from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QPushButton, 
                             QLabel, QTextEdit, QMessageBox, QStackedWidget, QGraphicsOpacityEffect, QGridLayout)
from PyQt5.QtCore import pyqtSignal, Qt, QPropertyAnimation, QTimer
from PyQt5.QtGui import QImage, QPixmap, QPainter, QColor

from sistem import SistemWorker
from yüklemeEkrani import GercekYuklemeEkrani

class KarsilamaEkrani(QWidget):
    tiklandi = pyqtSignal() 

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setAlignment(Qt.AlignCenter)
        
        baslik = QLabel("Kalibrasyon Programı")
        baslik.setAlignment(Qt.AlignCenter)
        baslik.setStyleSheet("color: #00ced1; font-size: 48px; font-weight: bold; background: transparent;")
        
        self.anim_yazi = QLabel("► DEVAM ETMEK İÇİN TIKLAYIN ◄")
        self.anim_yazi.setStyleSheet("color: #4af626; font-size: 22px; font-weight: bold; background: transparent; margin-top: 50px;")
        
        efekt = QGraphicsOpacityEffect(self.anim_yazi)
        self.anim_yazi.setGraphicsEffect(efekt)
        self.anim = QPropertyAnimation(efekt, b"opacity")
        self.anim.setDuration(1000)
        self.anim.setStartValue(0.2)
        self.anim.setEndValue(1.0)
        self.anim.setLoopCount(-1)
        self.anim.start()

        layout.addWidget(baslik)
        layout.addWidget(self.anim_yazi)

    def paintEvent(self, event):
        painter = QPainter(self)
        pix = QPixmap("arkaplan.jpg") if os.path.exists("arkaplan.jpg") else QPixmap()
        if not pix.isNull():
            painter.drawPixmap(self.rect(), pix.scaled(self.size(), Qt.KeepAspectRatioByExpanding))
            painter.fillRect(self.rect(), QColor(0, 0, 0, 180))
        else:
            painter.fillRect(self.rect(), QColor(25, 25, 25))

    def mousePressEvent(self, event):
        self.tiklandi.emit()


class AnaArayuz(QWidget):
    def __init__(self):
        super().__init__()
        self.zaman_verisi = []
        self.hata_verisi = []
        
        self.worker = SistemWorker()
        self.worker.sinyal_kamera.connect(self.kamera_guncelle)
        self.worker.sinyal_grafik.connect(self.grafik_guncelle)
        self.worker.sinyal_log.connect(self.log_yazdir)
        self.worker.sinyal_kalibre_bitti.connect(self.islem_bitti_ui)
        self.worker.sinyal_onay_iste.connect(self.onay_butonu_goster)
        self.arayuzu_kur()

    def arayuzu_kur(self):
        ana_layout = QHBoxLayout(self)
        ana_layout.setContentsMargins(15, 15, 15, 15)
        ana_layout.setSpacing(20)

        sol_kolon = QVBoxLayout()
        self.cam_label = QLabel("Kamera Bekleniyor...")
        self.cam_label.setFixedSize(640, 480)
        self.cam_label.setStyleSheet("border: 2px solid #333; background: #000; border-radius: 15px;")
        
        self.log_ekrani = QTextEdit()
        self.log_ekrani.setReadOnly(True)
        self.log_ekrani.setStyleSheet("background: rgba(0,0,0,150); border-radius: 15px; border: 1px solid #444;")

        sol_kolon.addWidget(self.cam_label)
        sol_kolon.addWidget(self.log_ekrani)

        sag_kolon = QVBoxLayout()
        yukari_layout = QHBoxLayout()
        self.btn_baslat_manuel = QPushButton("YUKARIDAN TARAMA")
        self.btn_baslat_manuel.setObjectName("btn_manuel")
        self.btn_baslat_manuel.setMinimumHeight(55)

        self.btn_yukari_tool1 = QPushButton("TOOL 1")
        self.btn_yukari_tool1.setObjectName("btn_en_iyi")
        self.btn_yukari_tool1.setMinimumHeight(55)
        self.btn_yukari_tool1.setVisible(False) # Başlangıçta gizli

        self.btn_yukari_tool2 = QPushButton("TOOL 2")
        self.btn_yukari_tool2.setObjectName("btn_tool2")
        self.btn_yukari_tool2.setMinimumHeight(55)
        self.btn_yukari_tool2.setVisible(False) # Başlangıçta gizli

        yukari_layout.addWidget(self.btn_baslat_manuel)
        yukari_layout.addWidget(self.btn_yukari_tool1)
        yukari_layout.addWidget(self.btn_yukari_tool2)

        sag_kolon.addLayout(yukari_layout)
        
        # --- YAKIN TARAMA BLOĞU (ALT SATIR) ---
        oto_layout = QHBoxLayout()
        
        self.btn_baslat_oto = QPushButton("YAKIN TARAMA")
        self.btn_baslat_oto.setObjectName("btn_oto")
        self.btn_baslat_oto.setMinimumHeight(55)
        
        self.btn_en_iyi_git = QPushButton("Kamera")
        self.btn_en_iyi_git.setObjectName("btn_en_iyi")
        self.btn_en_iyi_git.setMinimumHeight(55)
        self.btn_en_iyi_git.setVisible(False)
        
        self.btn_tool2_git = QPushButton("TOOL 2")
        self.btn_tool2_git.setObjectName("btn_tool2")
        self.btn_tool2_git.setMinimumHeight(55)
        self.btn_tool2_git.setVisible(False)

        self.btn_onayla = QPushButton("✅ ONAYLA")
        self.btn_onayla.setObjectName("btn_onayla")
        self.btn_onayla.setMinimumHeight(55)
        self.btn_onayla.setStyleSheet("background-color: #f39c12; color: black; font-weight: bold;")
        self.btn_onayla.setVisible(False) 
        self.btn_onayla.clicked.connect(self.adim_onaylandi)
        
        oto_layout.addWidget(self.btn_baslat_oto)
        oto_layout.addWidget(self.btn_onayla) 
        oto_layout.addWidget(self.btn_en_iyi_git)
        oto_layout.addWidget(self.btn_tool2_git)
        
        sag_kolon.addLayout(oto_layout)
        sag_kolon.addSpacing(10)
        
        hedef_grid = QGridLayout()
        self.btn_583 = QPushButton("BUL (583)")
        self.btn_584 = QPushButton("BUL (584)")
        self.btn_586 = QPushButton("BUL (586)")
        self.btn_merkez = QPushButton("MERKEZİ BUL")

        self.btn_583.setObjectName("btn_tag1")
        self.btn_584.setObjectName("btn_tag2")
        self.btn_586.setObjectName("btn_tag3")
        self.btn_merkez.setObjectName("btn_merkez")

        for b in [self.btn_583, self.btn_584, self.btn_586, self.btn_merkez]:
            b.setMinimumHeight(55)

        hedef_grid.addWidget(self.btn_583, 0, 0)
        hedef_grid.addWidget(self.btn_584, 0, 1)
        hedef_grid.addWidget(self.btn_586, 1, 0)
        hedef_grid.addWidget(self.btn_merkez, 1, 1)
        
        sag_kolon.addLayout(hedef_grid)

        sag_kolon.addSpacing(10)
        self.grafik_widget = pg.PlotWidget(title="Hata Analizi (Std Z)")
        self.grafik_widget.setBackground('transparent')
        self.grafik_widget.showGrid(x=True, y=True, alpha=0.3)
        self.veri_cizgisi = self.grafik_widget.plot(pen=pg.mkPen("#3777cc", width=3))
        sag_kolon.addWidget(self.grafik_widget)

        ana_layout.addLayout(sol_kolon, 65)
        ana_layout.addLayout(sag_kolon, 35)

        self.btn_baslat_manuel.clicked.connect(self.btn_baslat_manuel_tiklandi)
        self.btn_baslat_oto.clicked.connect(self.btn_baslat_oto_tiklandi)
        self.btn_en_iyi_git.clicked.connect(self.btn_en_iyi_git_tiklandi) 
        self.btn_tool2_git.clicked.connect(self.btn_tool2_git_tiklandi) 
        self.btn_yukari_tool1.clicked.connect(self.btn_yukari_tool1_tiklandi)
        self.btn_yukari_tool2.clicked.connect(self.btn_yukari_tool2_tiklandi)
        
        self.btn_583.clicked.connect(lambda: self.hedef_butona_basildi(583))
        self.btn_584.clicked.connect(lambda: self.hedef_butona_basildi(584))
        self.btn_586.clicked.connect(lambda: self.hedef_butona_basildi(586))
        self.btn_merkez.clicked.connect(lambda: self.hedef_butona_basildi("MERKEZ"))
        
        self.tum_butonlar = [self.btn_baslat_manuel, self.btn_yukari_tool1, self.btn_yukari_tool2,
                             self.btn_baslat_oto, self.btn_en_iyi_git, self.btn_tool2_git,
                             self.btn_583, self.btn_584, self.btn_586, self.btn_merkez]

    def kamera_guncelle(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        # bytes() kopyası: QImage, numpy array çöpe gitmeden önce bozulmasın
        img = QImage(bytes(rgb.data), w, h, ch * w, QImage.Format_RGB888)
        # FastTransformation: KeepAspectRatio'dan daha hızlı scale
        self.cam_label.setPixmap(QPixmap.fromImage(img).scaled(640, 480, Qt.KeepAspectRatio, Qt.FastTransformation))

    def grafik_guncelle(self, x, y):
        self.zaman_verisi.append(x)
        self.hata_verisi.append(y)
        self.veri_cizgisi.setData(self.zaman_verisi, self.hata_verisi)

    def log_yazdir(self, msg): 
        self.log_ekrani.append(msg)

    def btn_baslat_manuel_tiklandi(self): 
        self.arayuz_kitle()
        self.btn_baslat_manuel.setText("MANUEL BEKLENİYOR...")
        self.worker.baslat_manuel()
        
    def btn_baslat_oto_tiklandi(self): 
        self.arayuz_kitle()
        self.btn_baslat_oto.setText("TARANIYOR...")
        self.worker.baslat_otomatik()
        
    def btn_en_iyi_git_tiklandi(self):
        self.arayuz_kitle()
        self.btn_en_iyi_git.setText("GİDİLİYOR...")
        self.worker.baslat_en_iyi_poza_git()
        
    def btn_tool2_git_tiklandi(self):
        self.arayuz_kitle()
        self.btn_tool2_git.setText("TOOL 2 GİDİLİYOR...")
        self.worker.baslat_tool2_havadan_git()

    def btn_yukari_tool1_tiklandi(self):
        self.arayuz_kitle()
        self.btn_yukari_tool1.setText("GİDİLİYOR...")
        self.worker.baslat_en_iyi_poza_git()
        
    def btn_yukari_tool2_tiklandi(self):
        self.arayuz_kitle()
        self.btn_yukari_tool2.setText("GİDİLİYOR...")
        self.worker.baslat_tool2_havadan_git()

    def hedef_butona_basildi(self, hedef_id):
        if hedef_id != "MERKEZ" and "MERKEZ" not in self.worker.kayitli_tag_pozisyonlari:
            QMessageBox.warning(self, "Ön Koşul Eksik!", 
                                "Lütfen diğer tag'lere gitmeden önce 'MERKEZİ BUL' butonuna tıklayarak referans noktasını sisteme kaydedin.")
            return

        self.arayuz_kitle()
        
        # Buton ismini dinamik olarak oluştur
        if hedef_id == "MERKEZ":
            aktif_buton = self.btn_merkez
        elif hedef_id == 583:
            aktif_buton = self.btn_583
        elif hedef_id == 584:
            aktif_buton = self.btn_584
        elif hedef_id == 586:
            aktif_buton = self.btn_586
        else:
            aktif_buton = None
        
        if aktif_buton:
            if hedef_id in self.worker.kayitli_tag_pozisyonlari:
                aktif_buton.setText("GİDİLİYOR...")
            else:
                aktif_buton.setText("ARANIYOR...")
            
        self.worker.baslat_hedefe_git(hedef_id)

    def arayuz_kitle(self):
        for b in self.tum_butonlar:
            b.setEnabled(False)

    def islem_bitti_ui(self):
        for b in self.tum_butonlar:
            b.setEnabled(True)
            
        # Önce tüm butonları gizle
        self.btn_baslat_manuel.setText("YUKARIDAN TARAMA")
        self.btn_yukari_tool1.setVisible(False)
        self.btn_yukari_tool2.setVisible(False)
        
        self.btn_baslat_oto.setText("YAKIN TARAMA")
        self.btn_en_iyi_git.setVisible(False)
        self.btn_tool2_git.setVisible(False)
        
        # HANGİ mod başarılı olduysa onun butonlarını aç
        if self.worker.kalibre_edilmis_en_iyi_poz is not None:
            if getattr(self.worker, 'son_basarili_mod', None) == "YUKARIDAN_TARAMA":
                self.btn_baslat_manuel.setText("TEKRAR KALİBRE")
                self.btn_yukari_tool1.setVisible(True)
                self.btn_yukari_tool2.setVisible(True)
            elif getattr(self.worker, 'son_basarili_mod', None) == "YAKIN_TARAMA":
                self.btn_baslat_oto.setText("YENİDEN KALİBRE")
                self.btn_en_iyi_git.setVisible(True)
                self.btn_tool2_git.setVisible(True)
        
        self.buton_isimlerini_guncelle()
        QMessageBox.information(self, "Bitti", "İşlem tamamlandı.")
    def buton_isimlerini_guncelle(self):
        hedef_butonlar = [(self.btn_583, 583), (self.btn_584, 584), 
                          (self.btn_586, 586), (self.btn_merkez, "MERKEZ")]
                          
        for buton, hedef_id in hedef_butonlar:
            isim = "MERKEZ" if hedef_id == "MERKEZ" else str(hedef_id)
            if hedef_id in self.worker.kayitli_tag_pozisyonlari:
                buton.setText(f"KAYITLI GİT ({isim})")
            else:
                buton.setText(f"BUL ({isim})")

    def onay_butonu_goster(self, mesaj):
        self.btn_onayla.setText(f"✅ ONAYLA ({mesaj})")
        self.btn_onayla.setVisible(True)
        self.btn_onayla.setEnabled(True)

    def adim_onaylandi(self):
        self.btn_onayla.setVisible(False) 
        self.worker.onay_ver() 

    def closeEvent(self, event): 
        self.worker.stop()
        event.accept()


class AnaUygulama(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Kalibrasyon Programı")
        self.resize(1200, 800)
        
        self.setStyleSheet("""
            QWidget { background-color: #121212; color: #eee; font-family: 'Segoe UI'; }
            QPushButton { background-color: #222; border: 2px solid #333; border-radius: 12px; font-size: 13px; font-weight: bold; color: #bbb;}
            QPushButton#btn_manuel:hover { border: 2px solid #00bcff; color: white; background-color: #003355;}
            QPushButton#btn_oto:hover { border: 2px solid #2ecc71; color: white; background-color: #004422;}
            QPushButton#btn_en_iyi:hover { border: 2px solid #ffd700; color: white; background-color: #665200;}
            QPushButton#btn_tool2:hover { border: 2px solid #ff4500; color: white; background-color: #661a00;}
            QPushButton#btn_tag1:hover { border: 2px solid #00ced1; color: white; background-color: #004d4d;} 
            QPushButton#btn_tag2:hover { border: 2px solid #ff00ff; color: white; background-color: #4d004d;} 
            QPushButton#btn_tag3:hover { border: 2px solid #ffa500; color: white; background-color: #664200;} 
            QPushButton#btn_merkez:hover { border: 2px solid #ffd700; color: white; background-color: #665c00;} 
            QTextEdit { background: #050505; border: 1px solid #222; color: #00ff00; }
        """)

        self.sayfalar = QStackedWidget(self)
        
        self.karsilama = KarsilamaEkrani()
        self.yukleme = GercekYuklemeEkrani() 
        self.ana_ekran = AnaArayuz()
        
        self.sayfalar.addWidget(self.karsilama) 
        self.sayfalar.addWidget(self.yukleme)   
        self.sayfalar.addWidget(self.ana_ekran) 
        
        v = QVBoxLayout(self)
        v.setContentsMargins(0,0,0,0)
        v.addWidget(self.sayfalar)
        
        self.karsilama.tiklandi.connect(self.yukleme_sayfasina_gec)
        self.yukleme.test_bitti_sinyali.connect(self.ana_ekrana_gec)

    def yukleme_sayfasina_gec(self):
        self.sayfalar.setCurrentIndex(1)
        QTimer.singleShot(100, self.yukleme.testi_baslat)

    def ana_ekrana_gec(self):
        self.sayfalar.setCurrentIndex(2)
        QTimer.singleShot(200, self.ana_ekran.worker.start)
    
    