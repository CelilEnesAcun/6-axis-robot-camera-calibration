import os
import time
import pandas as pd
import matplotlib
matplotlib.use('Agg') 
import matplotlib.pyplot as plt
import plotly.graph_objects as go
from plotly.subplots import make_subplots  # dosya başına taşındı
from datetime import datetime
import cv2
import numpy as np

class VeriYoneticisi:
    def __init__(self, worker_referansi):
        self.worker = worker_referansi 
        self.kaydedilen_veriler = []
        self.tag_fotograflari = {}
        self.en_iyi_fotograf = None
        self.min_hata = float('inf')

    def temizle(self):
        self.kaydedilen_veriler.clear()
        self.tag_fotograflari.clear()
        self.en_iyi_fotograf = None
        self.min_hata = float('inf')

    def anlik_veriyi_isle(self, cam_data, baslangic_zamani):
        err_pose, anlik_poz = self.worker.robot.pose_al()
        if err_pose == 0 and cam_data.get("success") == True and "std_z" in cam_data:
            anlik_hata = cam_data["std_z"]
            gecen_sure = time.time() - baslangic_zamani
            self.worker.sinyal_grafik.emit(gecen_sure, anlik_hata)

            tag583_ham_z = 0.0
            tag583_filt_z = 0.0
            if "tags_info_raw" in cam_data and 583 in cam_data["tags_info_raw"]:
                tag583_ham_z = cam_data["tags_info_raw"][583][2] * 1000.0
            if "tags_info" in cam_data and 583 in cam_data["tags_info"]:
                tag583_filt_z = cam_data["tags_info"][583][2] * 1000.0

            self.kaydedilen_veriler.append({
                "Zaman": time.time(),
                "Robot_X": anlik_poz[0], "Robot_Y": anlik_poz[1], "Robot_Z": anlik_poz[2],
                "Robot_Rx": anlik_poz[3], "Robot_Ry": anlik_poz[4], "Robot_Rz": anlik_poz[5],
                "Kamera_Rx_Hata": cam_data.get("rx_deg", 0.0),  
                "Kamera_Ry_Hata": cam_data.get("ry_deg", 0.0),  
                "Kamera_Rz_Hata": cam_data.get("avg_rz", 0.0),
                "Kamera_X_Hata": cam_data.get("merkez_x", 0.0) * 1000.0,  # <--- YENİ EKLENDİ
                "Kamera_Y_Hata": cam_data.get("merkez_y", 0.0) * 1000.0,  # <--- YENİ EKLENDİ
                "Tag1_Z": cam_data.get("z1", 0), "Tag2_Z": cam_data.get("z2", 0), "Tag3_Z": cam_data.get("z3", 0),
                "Avg_Z": cam_data.get("avg_z", 0), "Std_Z (Hata)": anlik_hata,
                "Dist_583_584": cam_data.get("dist_583_584", 0.0),
                "Dist_584_586": cam_data.get("dist_584_586", 0.0),
                "Dist_586_583": cam_data.get("dist_586_583", 0.0),
                "Tag583_Ham_Z": tag583_ham_z,         
                "Tag583_Filtreli_Z": tag583_filt_z    
            })
            if anlik_hata < self.min_hata:
                self.min_hata = anlik_hata
                if cam_data.get("image") is not None:
                    self.en_iyi_fotograf = cam_data["image"].copy()

    def raporlari_olustur(self, hedef_z_mesafesi):
        if len(self.kaydedilen_veriler) == 0:
            return

        simdi = datetime.now()
        zaman_damgasi = simdi.strftime("%Y-%m-%d %H:%M:%S")
        klasor_tarihi = simdi.strftime("%Y%m%d_%H%M%S") 
        ana_klasor = "Kalibrasyon_Sonuclari"
        os.makedirs(ana_klasor, exist_ok=True) 

        mod_isim = "Kalibre_Sonucu" 
        if getattr(self.worker, 'son_basarili_mod', None) == "YUKARIDAN_TARAMA":
            mod_isim = "Yukaridan_Kaba_Tarama"
        elif getattr(self.worker, 'son_basarili_mod', None) == "YAKIN_TARAMA":
            mod_isim = "Yakindan_Hassas_Tarama"
            
        klasor_adi = os.path.join(ana_klasor, f"{mod_isim}_{klasor_tarihi}")
        os.makedirs(klasor_adi, exist_ok=True)
        
        df = pd.DataFrame(self.kaydedilen_veriler)
        en_iyi_satir = df.loc[df['Std_Z (Hata)'].idxmin()]

        df.to_excel(os.path.join(klasor_adi, "tarama_sonuclari.xlsx"), index=False)

        if self.en_iyi_fotograf is not None:
            foto_yolu = os.path.join(klasor_adi, "MERKEZ_EN_IYI_AN.png")
            h_img, w_img, _ = self.en_iyi_fotograf.shape
            cv2.putText(self.en_iyi_fotograf, f"Tarih: {zaman_damgasi} | Min Hata: {en_iyi_satir['Std_Z (Hata)']:.5f}", (10, h_img - 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
            cv2.putText(self.en_iyi_fotograf, f"X:{en_iyi_satir['Robot_X']:.1f} Y:{en_iyi_satir['Robot_Y']:.1f} Z:{en_iyi_satir['Robot_Z']:.1f} Rx:{en_iyi_satir['Robot_Rx']:.2f} Ry:{en_iyi_satir['Robot_Ry']:.2f} Rz:{en_iyi_satir['Robot_Rz']:.2f}", (10, h_img - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.imwrite(foto_yolu, self.en_iyi_fotograf)

        for t_id, veri in self.tag_fotograflari.items():
            foto = veri["image"].copy()
            poz = veri["poz"]
            hata_z = abs(veri["kamera_z"] - hedef_z_mesafesi) 
            h_img, w_img, _ = foto.shape
            cv2.putText(foto, f"TAG {t_id} | Hata X:{veri['hata_x']:.1f} Y:{veri['hata_y']:.1f} Z:{hata_z:.1f}mm", (10, h_img - 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(foto, f"Base: X:{poz[0]:.1f} Y:{poz[1]:.1f} Z:{poz[2]:.1f} Rx:{poz[3]:.2f} Ry:{poz[4]:.2f} Rz:{poz[5]:.2f}", (10, h_img - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            cv2.imwrite(os.path.join(klasor_adi, f"TAG_{t_id}_DALIS_ANI.png"), foto)

        kisa_kenar_mm = 0.0
        uzun_kenar_mm = 0.0
        
        fiziksel_kare_boyutu = 46.70 
        r_fiziksel = fiziksel_kare_boyutu / 2.0 
        
        u_x = None; u_y = None
        kos_583_sag_alt = None; kos_584_sag_ust = None; kos_586_sol_ust = None

        mesafe_583_merkez = 0.0
        mesafe_584_merkez = 0.0
        mesafe_586_merkez = 0.0

        if 583 in self.tag_fotograflari and 584 in self.tag_fotograflari and 586 in self.tag_fotograflari:
            p583 = np.array(self.tag_fotograflari[583]["poz"][:3])
            p584 = np.array(self.tag_fotograflari[584]["poz"][:3])
            p586 = np.array(self.tag_fotograflari[586]["poz"][:3])

            vec_x = p584 - p586 
            u_x = vec_x / np.linalg.norm(vec_x) 
            vec_y = p583 - p584 
            u_y = vec_y / np.linalg.norm(vec_y) 

            kos_583_sag_alt = p583 + (r_fiziksel * u_x) + (r_fiziksel * u_y)
            kos_584_sag_ust = p584 + (r_fiziksel * u_x) - (r_fiziksel * u_y)
            kos_586_sol_ust = p586 - (r_fiziksel * u_x) - (r_fiziksel * u_y)

            kisa_kenar_mm = np.linalg.norm(kos_583_sag_alt - kos_584_sag_ust)
            uzun_kenar_mm = np.linalg.norm(kos_586_sol_ust - kos_584_sag_ust)
            
            merkez_p = np.array([en_iyi_satir['Robot_X'], en_iyi_satir['Robot_Y']])
            mesafe_583_merkez = np.linalg.norm(merkez_p - p583[:2])
            mesafe_584_merkez = np.linalg.norm(merkez_p - p584[:2])
            mesafe_586_merkez = np.linalg.norm(merkez_p - p586[:2])

        gercek_masa_z = en_iyi_satir['Robot_Z'] - hedef_z_mesafesi

        with open(os.path.join(klasor_adi, "EN_IYI_POZ.txt"), "w", encoding="utf-8") as f:
            f.write("=== ROBOT POZİSYONU — MERKEZ NOKTASI ===\n")
            f.write(f"Hata Değeri (Std Z): {en_iyi_satir['Std_Z (Hata)']:.5f}\n\n")
            f.write("[Fiziksel Konum - Base]\n")
            f.write(f"X : {en_iyi_satir['Robot_X']:.3f} mm\n")
            f.write(f"Y : {en_iyi_satir['Robot_Y']:.3f} mm\n")
            f.write(f"Z (Robot TCP): {en_iyi_satir['Robot_Z']:.3f} mm\n")
            f.write(f"Z (Gerçek Yüzey): {gercek_masa_z:.2f} mm\n\n")
            f.write("[Robot Yönelimi - Açılar]\n")
            f.write(f"Rx: {en_iyi_satir['Robot_Rx']:.3f}°\n")
            f.write(f"Ry: {en_iyi_satir['Robot_Ry']:.3f}°\n")
            f.write(f"Rz: {en_iyi_satir['Robot_Rz']:.3f}°\n\n")
            f.write("[Fiziksel Kütük Boyutu (46.70mm Karelere Göre Dıştan Dışa)]\n")
            f.write(f"Kısa Kenar (583 S.Alt -> 584 S.Ust) : {kisa_kenar_mm:.2f} mm\n")
            f.write(f"Uzun Kenar (586 S.Ust -> 584 S.Ust) : {uzun_kenar_mm:.2f} mm\n\n")
            f.write("[GEOMETRİK İSPAT: Merkezin Tag'lere Eşit Uzaklığı]\n")
            f.write(f"Merkez <--> Tag 583 Uzaklığı : {mesafe_583_merkez:.2f} mm\n")
            f.write(f"Merkez <--> Tag 584 Uzaklığı : {mesafe_584_merkez:.2f} mm\n")
            f.write(f"Merkez <--> Tag 586 Uzaklığı : {mesafe_586_merkez:.2f} mm\n")

        # =====================================================================
        # 3 BOYUTLU (3D) GERÇEK ÖLÇEKLİ HARİTA (DİJİTAL İKİZ)
        # =====================================================================
        try:
            fig_3d = go.Figure()

            fig_3d.add_trace(go.Scatter3d(
                x=[0, 150], y=[0, 0], z=[0, 0], mode='lines+text', 
                text=["", "X+ (İleri)"], textposition="top right",
                line=dict(color='red', width=6), name='Robot X Ekseni'
            ))
            fig_3d.add_trace(go.Scatter3d(
                x=[0, 0], y=[0, 150], z=[0, 0], mode='lines+text', 
                text=["", "Y+ (Sol)"], textposition="top right",
                line=dict(color='green', width=6), name='Robot Y Ekseni'
            ))
            fig_3d.add_trace(go.Scatter3d(
                x=[0, 0], y=[0, 0], z=[0, 150], mode='lines+text', 
                text=["", "Z+ (Yukarı)"], textposition="top right",
                line=dict(color='blue', width=6), name='Robot Z Ekseni'
            ))

            fig_3d.add_trace(go.Scatter3d(
                x=[0], y=[0], z=[0], mode='markers+text',
                text=["ROBOT KÖKÜ (0,0,0)"], textposition="bottom center",
                marker=dict(size=8, color='black', symbol='diamond'), name='Sıfır Noktası'
            ))

            grid_x, grid_y, grid_z = [], [], []
            for i in range(-900, 301, 100): 
                grid_x.extend([i, i, None])
                grid_y.extend([-600, 600, None])
                grid_z.extend([0, 0, None])
            for j in range(-600, 601, 100): 
                grid_x.extend([-900, 300, None])
                grid_y.extend([j, j, None])
                grid_z.extend([0, 0, None])
                
            fig_3d.add_trace(go.Scatter3d(
                x=grid_x, y=grid_y, z=grid_z, mode='lines',
                line=dict(color='rgba(150, 150, 150, 0.4)', width=2), name='Z=0 Zemini (Izgara)'
            ))

            x_tagler, y_tagler, z_tagler, isimler = [], [], [], []
            r_tag = 37.0 / 2.0  
            
            for t_id, veri in self.tag_fotograflari.items():
                poz = np.array(veri["poz"][:3])
                
                tx = poz[0]
                ty = poz[1]
                tz = poz[2] - hedef_z_mesafesi
                
                if u_x is not None and u_y is not None:
                    kf1 = poz - (r_fiziksel * u_x) - (r_fiziksel * u_y) 
                    kf2 = poz + (r_fiziksel * u_x) - (r_fiziksel * u_y) 
                    kf3 = poz + (r_fiziksel * u_x) + (r_fiziksel * u_y) 
                    kf4 = poz - (r_fiziksel * u_x) + (r_fiziksel * u_y) 
                    
                    fig_3d.add_trace(go.Mesh3d(
                        x=[kf1[0], kf2[0], kf3[0], kf4[0]],
                        y=[kf1[1], kf2[1], kf3[1], kf4[1]],
                        z=[kf1[2] - hedef_z_mesafesi, kf2[2] - hedef_z_mesafesi, kf3[2] - hedef_z_mesafesi, kf4[2] - hedef_z_mesafesi],
                        i=[0, 0], j=[1, 2], k=[2, 3],
                        color='lightgrey', opacity=0.8, name=f'Fiziksel Kare {t_id}'
                    ))
                    
                    kt1 = poz - (r_tag * u_x) - (r_tag * u_y) 
                    kt2 = poz + (r_tag * u_x) - (r_tag * u_y) 
                    kt3 = poz + (r_tag * u_x) + (r_tag * u_y) 
                    kt4 = poz - (r_tag * u_x) + (r_tag * u_y) 
                    
                    fig_3d.add_trace(go.Mesh3d(
                        x=[kt1[0], kt2[0], kt3[0], kt4[0]],
                        y=[kt1[1], kt2[1], kt3[1], kt4[1]],
                        z=[kt1[2] - hedef_z_mesafesi, kt2[2] - hedef_z_mesafesi, kt3[2] - hedef_z_mesafesi, kt4[2] - hedef_z_mesafesi],
                        i=[0, 0], j=[1, 2], k=[2, 3],
                        color='lightblue', opacity=0.9, name=f'AprilTag {t_id}'
                    ))
                    fig_3d.add_trace(go.Scatter3d(
                        x=[kt1[0], kt2[0], kt3[0], kt4[0], kt1[0]],
                        y=[kt1[1], kt2[1], kt3[1], kt4[1], kt1[1]],
                        z=[kt1[2] - hedef_z_mesafesi, kt2[2] - hedef_z_mesafesi, kt3[2] - hedef_z_mesafesi, kt4[2] - hedef_z_mesafesi, kt1[2] - hedef_z_mesafesi], mode='lines',
                        line=dict(color='blue', width=4), showlegend=False
                    ))
                
                x_tagler.append(tx); y_tagler.append(ty); z_tagler.append(tz); isimler.append(f"Tag {t_id}")

            fig_3d.add_trace(go.Scatter3d(
                x=x_tagler, y=y_tagler, z=z_tagler, mode='markers+text',
                text=isimler, textposition="top center",
                marker=dict(size=4, color='darkblue'), name='Tag Merkezleri'
            ))

            if len(x_tagler) >= 3:
                fig_3d.add_trace(go.Mesh3d(
                    x=x_tagler, y=y_tagler, z=z_tagler,
                    color='lightgreen', opacity=0.2, name='Masa Yüzeyi Eğimi'
                ))

            if kisa_kenar_mm > 0:
                fig_3d.add_trace(go.Scatter3d(
                    x=[kos_583_sag_alt[0], kos_584_sag_ust[0]],
                    y=[kos_583_sag_alt[1], kos_584_sag_ust[1]],
                    z=[kos_583_sag_alt[2] - hedef_z_mesafesi, kos_584_sag_ust[2] - hedef_z_mesafesi],
                    mode='lines+text', text=[f"Kısa Kenar: {kisa_kenar_mm:.1f}mm", ""], textposition="middle right",
                    line=dict(color='purple', width=5, dash='dot'), name='Kısa Kenar'
                ))
                fig_3d.add_trace(go.Scatter3d(
                    x=[kos_586_sol_ust[0], kos_584_sag_ust[0]],
                    y=[kos_586_sol_ust[1], kos_584_sag_ust[1]],
                    z=[kos_586_sol_ust[2] - hedef_z_mesafesi, kos_584_sag_ust[2] - hedef_z_mesafesi],
                    mode='lines+text', text=[f"Uzun Kenar: {uzun_kenar_mm:.1f}mm", ""], textposition="middle left",
                    line=dict(color='orange', width=5, dash='dot'), name='Uzun Kenar'
                ))

            mx = en_iyi_satir['Robot_X']
            my = en_iyi_satir['Robot_Y']
            mz = en_iyi_satir['Robot_Z'] - hedef_z_mesafesi 
            
            fig_3d.add_trace(go.Scatter3d(
                x=[mx], y=[my], z=[mz], mode='markers+text',
                text=["MERKEZ"], textposition="bottom center",
                marker=dict(size=12, color='red', symbol='cross'), name='Hedef'
            ))

            if 583 in self.tag_fotograflari and 584 in self.tag_fotograflari and 586 in self.tag_fotograflari:
                p583 = self.tag_fotograflari[583]["poz"]
                fig_3d.add_trace(go.Scatter3d(
                    x=[mx, p583[0]], y=[my, p583[1]], z=[mz, p583[2] - hedef_z_mesafesi],
                    mode='lines+text', text=[f"{mesafe_583_merkez:.1f} mm", ""], textposition="top center",
                    line=dict(color='cyan', width=4, dash='dashdot'), name='Mesafe 583'
                ))
                p584 = self.tag_fotograflari[584]["poz"]
                fig_3d.add_trace(go.Scatter3d(
                    x=[mx, p584[0]], y=[my, p584[1]], z=[mz, p584[2] - hedef_z_mesafesi],
                    mode='lines+text', text=[f"{mesafe_584_merkez:.1f} mm", ""], textposition="top center",
                    line=dict(color='cyan', width=4, dash='dashdot'), name='Mesafe 584'
                ))
                p586 = self.tag_fotograflari[586]["poz"]
                fig_3d.add_trace(go.Scatter3d(
                    x=[mx, p586[0]], y=[my, p586[1]], z=[mz, p586[2] - hedef_z_mesafesi],
                    mode='lines+text', text=[f"{mesafe_586_merkez:.1f} mm", ""], textposition="top center",
                    line=dict(color='cyan', width=4, dash='dashdot'), name='Mesafe 586'
                ))

            kam_z = mz + hedef_z_mesafesi 
            fig_3d.add_trace(go.Scatter3d(
                x=[mx, mx], y=[my, my], z=[kam_z, mz], mode='lines',
                line=dict(color='red', width=4, dash='dot'), name='Lazer İniş Rotası'
            ))

            fig_3d.add_trace(go.Scatter3d(
                x=[mx, mx], y=[my, my], z=[0, mz], mode='lines',
                line=dict(color='orange', width=2, dash='dash'), name='Zemin Yüksekliği'
            ))

            fig_3d.update_layout(
                title="Dijital İkiz: Workspace (Çalışma Alanı) Simülasyonu",
                scene=dict(xaxis_title='X (mm)', yaxis_title='Y (mm)', zaxis_title='Z (mm)', aspectmode='data'),
                margin=dict(l=0, r=0, b=0, t=40)
            )

            html_yolu = os.path.join(klasor_adi, "3D_Uzay_Haritasi.html")
            fig_3d.write_html(html_yolu)
            self.worker.sinyal_log.emit("[RAPOR] 3D harita oluşturuldu.")
            
        except Exception as e:
            self.worker.sinyal_log.emit(f"[HATA] 3D Çizim yapılamadı: {e}")

        # =====================================================================
        # SİNYAL FİLTRELEME GRAFİĞİ (BEFORE/AFTER)
        # =====================================================================
        try:
            fig_filtre = go.Figure()
            df_filtre = df[df['Tag583_Ham_Z'] > 0]
            
            if not df_filtre.empty:
                fig_filtre.add_trace(go.Scatter(
                    x=df_filtre.index, y=df_filtre['Tag583_Ham_Z'],
                    mode='lines', name='Ham (Titreşimli) Sinyal',
                    line=dict(color='red', width=1, dash='dot'), opacity=0.5
                ))
                
                fig_filtre.add_trace(go.Scatter(
                    x=df_filtre.index, y=df_filtre['Tag583_Filtreli_Z'],
                    mode='lines', name='Filtrelenmiş (Hareketli Ortalama) Sinyal',
                    line=dict(color='blue', width=3)
                ))
                
                fig_filtre.update_layout(
                    title="Sinyal İşleme: Hareketli Ortalama Filtresi Performansı (Tag 583 Z Ekseni)",
                    xaxis_title="Zaman (Ölçüm Adımı)",
                    yaxis_title="Z Yüksekliği (mm)",
                    template="plotly_white",
                    hovermode="x unified"
                )
                
                filtre_html_yolu = os.path.join(klasor_adi, "Sinyal_Filtre_Grafigi.html")
                fig_filtre.write_html(filtre_html_yolu)
                self.worker.sinyal_log.emit("[RAPOR] Sinyal filtre grafiği oluşturuldu.")
        except Exception as e:
            self.worker.sinyal_log.emit(f"[HATA] Filtre grafiği çizilemedi: {e}")
        try:
            # Sadece tag'lerin okunduğu geçerli anları filtrele
            df_gecerli = df[(df['Tag1_Z'] > 0) & (df['Tag2_Z'] > 0) & (df['Tag3_Z'] > 0)].copy()
            
            if not df_gecerli.empty:
                # Zamanı 0. saniyeden başlat
                ilk_zaman = df_gecerli['Zaman'].iloc[0]
                df_gecerli['Gecen_Sure'] = df_gecerli['Zaman'] - ilk_zaman
                
                # Z Değerlerini mm cinsinden güvene alma
                def to_mm(val):
                    return val if val.mean() > 10 else val * 1000.0
                
                # 4. satır için 'secondary_y=True' (Çift Y-Ekseni) özelliğini açıyoruz
                fig_surec = make_subplots(
                    rows=4, cols=1, 
                    shared_xaxes=True,
                    vertical_spacing=0.06,
                    specs=[[{"secondary_y": False}], [{"secondary_y": False}], [{"secondary_y": False}], [{"secondary_y": True}]],
                    subplot_titles=(
                        "1. Tag Yüksekliklerinin Eşitlenmesi (Z Ekseni - mm)", 
                        "2. Kameranın Okuduğu Hata (Yüzey Eğimi - Derece)",
                        "3. Robotun Fiziksel Bilek Açısı (Gerçek Rx ve Ry - Derece)",
                        "4. Merkez Sapması (Hata) ve Robotun Fiziksel X-Y Hareketi"
                    )
                )
                
                # 1. GRAFİK: TAG YÜKSEKLİKLERİ
                fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=to_mm(df_gecerli['Tag1_Z']), mode='lines+markers', name='Tag 583 Z (mm)', line=dict(color='#3498db')), row=1, col=1)
                fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=to_mm(df_gecerli['Tag2_Z']), mode='lines+markers', name='Tag 584 Z (mm)', line=dict(color='#e67e22')), row=1, col=1)
                fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=to_mm(df_gecerli['Tag3_Z']), mode='lines+markers', name='Tag 586 Z (mm)', line=dict(color='#9b59b6')), row=1, col=1)
                
                # 2. GRAFİK: KAMERANIN ÖLÇTÜĞÜ Rx VE Ry HATASI
                if 'Kamera_Rx_Hata' in df_gecerli.columns:
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Kamera_Rx_Hata'], mode='lines+markers', name='Kamera Rx Hatası', line=dict(color='#e74c3c')), row=2, col=1)
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Kamera_Ry_Hata'], mode='lines+markers', name='Kamera Ry Hatası', line=dict(color='#f1c40f')), row=2, col=1)
                    
                    fig_surec.add_hrect(
                        y0=-1.5, y1=1.5, line_width=0, fillcolor="green", opacity=0.15, 
                        annotation_text="Açı Toleransı (±1.5°)", annotation_position="top left", 
                        row=2, col=1
                    )
                    
                # 3. GRAFİK: ROBOTUN GERÇEK BİLEK AÇILARI (Yer değiştirildi)
                fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Robot_Rx'], mode='lines+markers', name='Robot Fiziksel Rx', line=dict(color='#2ecc71')), row=3, col=1)
                fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Robot_Ry'], mode='lines+markers', name='Robot Fiziksel Ry', line=dict(color='#1abc9c')), row=3, col=1)

                ilk_rx = df_gecerli['Robot_Rx'].iloc[0]
                son_rx = df_gecerli['Robot_Rx'].iloc[-1]
                
                fig_surec.add_annotation(x=df_gecerli['Gecen_Sure'].iloc[0], y=ilk_rx, text=f"Başlangıç: {ilk_rx:.2f}°", showarrow=True, arrowhead=1, row=3, col=1)
                fig_surec.add_annotation(x=df_gecerli['Gecen_Sure'].iloc[-1], y=son_rx, text=f"Final: {son_rx:.2f}°", showarrow=True, arrowhead=1, row=3, col=1)

                # 4. GRAFİK: KAMERANIN ÖLÇTÜĞÜ MERKEZ SAPMASI VE ROBOTUN FİZİKSEL X-Y HAREKETİ (Yer değiştirildi ve veri eklendi)
                if 'Kamera_X_Hata' in df_gecerli.columns:
                    # Kamera hataları Kesik Çizgilerle Sol Eksende
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Kamera_X_Hata'], mode='lines+markers', name='Kamera X Sapması (Hata)', line=dict(color='#ff9ff3', dash='dot')), row=4, col=1, secondary_y=False)
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Kamera_Y_Hata'], mode='lines+markers', name='Kamera Y Sapması (Hata)', line=dict(color='#00d2d3', dash='dot')), row=4, col=1, secondary_y=False)
                    
                    # Robotun fiziksel hareketi Düz Çizgilerle Sağ Eksende
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Robot_X'], mode='lines+markers', name='Robot Fiziksel X', line=dict(color='#f368e0')), row=4, col=1, secondary_y=True)
                    fig_surec.add_trace(go.Scatter(x=df_gecerli['Gecen_Sure'], y=df_gecerli['Robot_Y'], mode='lines+markers', name='Robot Fiziksel Y', line=dict(color='#0abde3')), row=4, col=1, secondary_y=True)
                    
                    # Merkezleme için kabul edilebilir tolerans alanı (Sol Eksen baz alınarak)
                    fig_surec.add_hrect(
                        y0=-5.0, y1=5.0, line_width=0, fillcolor="green", opacity=0.15, 
                        annotation_text="Merkez Toleransı (±5.0 mm)", annotation_position="top left", 
                        row=4, col=1, secondary_y=False
                    )
                
                fig_surec.update_layout(
                    title_text="Otonom Kalibrasyon Süreci (Tüm Eksenlerin Merkezlenmesi ve Gönyelenmesi)",
                    height=1250,
                    template='plotly_dark',
                    hovermode="x unified"
                )
                
                fig_surec.update_xaxes(title_text="Geçen Süre (Saniye)", row=4, col=1)
                fig_surec.update_yaxes(title_text="Yükseklik (mm)", row=1, col=1)
                fig_surec.update_yaxes(title_text="Açı Hatası (Derece)", row=2, col=1)
                fig_surec.update_yaxes(title_text="Mekanik Açı (Derece)", row=3, col=1)
                fig_surec.update_yaxes(title_text="Kamera Sapması (mm)", row=4, col=1, secondary_y=False)
                fig_surec.update_yaxes(title_text="Gerçek Koordinat (mm)", row=4, col=1, secondary_y=True)
                
                surec_html_yolu = os.path.join(klasor_adi, "Kalibrasyon_Sureci_Grafigi.html")
                fig_surec.write_html(surec_html_yolu)
                self.worker.sinyal_log.emit("[RAPOR] Kalibrasyon süreci grafiği oluşturuldu.")
        except Exception as e:
            self.worker.sinyal_log.emit(f"[HATA] Süreç grafiği çizilemedi: {e}")