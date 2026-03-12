import pyrealsense2 as rs
import numpy as np
import cv2
from pupil_apriltags import Detector
from itertools import combinations
from collections import deque
import time
import os
import csv
import matplotlib
matplotlib.use('Agg')  # GUI olmadan grafik kaydet
import matplotlib.pyplot as plt
from datetime import datetime

# ============================================================
# ESKİ FİLTRE: Hareketli Ortalama (devre dışı, geri dönmek için
# aşağıdaki yorumu kaldırıp SimpleKalman yerine kullanın)
# ============================================================
# class HareketliOrtalama:
#     def __init__(self, max_uzunluk=20):
#         self.buffer = deque(maxlen=max_uzunluk)
#
#     def guncelle(self, deger):
#         self.buffer.append(deger)
#         return sum(self.buffer) / len(self.buffer)
# ============================================================

class SimpleKalman:
    """
    1-Boyutlu Kalman Filtresi.
    ---------------------------
    R (measurement_noise): Kamera ölçüm gürültüsü.
        Büyütünce kameraya DAHA AZ güvenir, daha yavaş tepki verir.
        AprilTag titreşimi fazlaysa artırın. (Önerilen: 0.01 - 0.1)

    Q (process_noise): Gerçek değerin ne kadar hızlı değişeceği.
        Büyütünce hızlı değişimlere DAHA HIZLI adapte olur.
        Robot hızlı hareket ediyorsa artırın. (Önerilen: 0.0001 - 0.01)
    """
    def __init__(self, R=0.05, Q=0.001):
        self.R = R      # Ölçüm gürültüsü (kameradan kaynaklanan)
        self.Q = Q      # Süreç gürültüsü (gerçek hareketten kaynaklanan)
        self.P = 1.0    # Hata kovaryansı (başlangıç belirsizliği)
        self.x = None   # Tahmin edilen değer (state)

    def guncelle(self, z):
        """Yeni ölçüm z ile Kalman tahminini günceller."""
        if self.x is None:
            # İlk ölçümde direkt ata, sıfırdan başlama
            self.x = z
            return self.x
        # --- Tahmin Adımı ---
        self.P = self.P + self.Q
        # --- Güncelleme Adımı ---
        K = self.P / (self.P + self.R)  # Kalman Kazancı (0=kameraya güvenme, 1=tamamen güven)
        self.x = self.x + K * (z - self.x)
        self.P = (1 - K) * self.P
        return self.x

class Kamera:
    def __init__(self):
        self.bagli = False 
        self.hata_detayi = "" 
        self.TAG_SIZE = 0.037  
        self.filtre_tags = {}
        # --- KALMAN GÖZLEM LOGU ---
        # Her tag tespitinde ham ve filtreli değerleri kaydeder.
        # stop() çağrıldığında CSV + grafik olarak dökülür.
        self.kalman_log = []           # [{'t','tag','eksen','ham','kal'},...]
        self.log_baslangic = time.time()
        self.kayit_aktif = True        # False yapılırsa loglama durur

        try:
            self.pipeline = rs.pipeline()
            self.config = rs.config()
            self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            self.align = rs.align(rs.stream.color)

            self.profile = self.pipeline.start(self.config)
            color_stream = self.profile.get_stream(rs.stream.color)
            intr = color_stream.as_video_stream_profile().get_intrinsics()

            self.camera_matrix = np.array([
                [intr.fx, 0, intr.ppx],
                [0, intr.fy, intr.ppy],
                [0, 0, 1]
            ], dtype="double")
            self.dist_coeffs = np.zeros((4, 1))

            half_size = self.TAG_SIZE / 2
            self.object_points = np.array([
                [-half_size,  half_size, 0],
                [ half_size,  half_size, 0],
                [ half_size, -half_size, 0],
                [-half_size, -half_size, 0]
            ], dtype=np.float32)

            self.detector = Detector(families='tag36h11')
            
            print("[KAMERA] Başlatılıyor...")
            for _ in range(30): 
                self.pipeline.wait_for_frames()
            print("[KAMERA] Hazır.")
            
            self.bagli = True 
            
        except Exception as e:
            self.hata_detayi = "USB kablosu takılı değil veya kameraya güç gitmiyor!"
            self.bagli = False
            
    def draw_axes(self, img, rvec, tvec, matrix, dist, length=0.04):
        axis_points = np.float32([[length, 0, 0], [0, length, 0], [0, 0, -length], [0, 0, 0]]).reshape(-1, 3)
        imgpts, _ = cv2.projectPoints(axis_points, rvec, tvec, matrix, dist)
        imgpts = imgpts.astype(int)
        origin = tuple(imgpts[3].ravel())
        img = cv2.line(img, origin, tuple(imgpts[0].ravel()), (0, 0, 255), 3) 
        img = cv2.line(img, origin, tuple(imgpts[1].ravel()), (0, 255, 0), 3) 
        img = cv2.line(img, origin, tuple(imgpts[2].ravel()), (255, 0, 0), 3) 
        return img

    def get_data(self, sadece_goruntu=False):
        if not self.bagli:
            return {"success": False, "image": None}
            
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=5000)
            aligned_frames = self.align.process(frames)
            color_frame = aligned_frames.get_color_frame()
            depth_frame = aligned_frames.get_depth_frame()
            
            if not color_frame or not depth_frame: 
                return {"success": False, "image": None}
        except Exception as e:
            return {"success": False, "image": None}

        color_image = np.asanyarray(color_frame.get_data())
        if color_image is None or color_image.size == 0:
            return {"success": False, "image": None}
            
        # ====================================================================
        # YENİ: EĞER ROBOT HAREKET HALİNDEYSE AĞIR MATEMATİĞİ (APRILTAG) YAPMA!
        # Sadece ham renkli görüntüyü ekrana yansıtıp anında çık.
        # ====================================================================
        if sadece_goruntu:
            return {"success": True, "image": color_image}
        # ====================================================================
            
        gray_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
        gray_image = np.ascontiguousarray(gray_image)

        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        camera_params = [fx, fy, cx, cy]
        
        tags = self.detector.detect(gray_image, estimate_tag_pose=True, camera_params=camera_params, tag_size=self.TAG_SIZE)

        tag_positions_3d = []  
        tag_centers_2d = []    
        tags_info = {} 
        tags_info_raw = {} 
        centers_2d_dict = {} 
        rz_values = []
        
        for tag in tags:
            tag_id = tag.tag_id
            pos_3d = tag.pose_t
            if pos_3d is None: continue 
                
            x_ham = pos_3d[0][0]
            y_ham = pos_3d[1][0]
            z_ham = pos_3d[2][0]
            yaw_rad = np.arctan2(tag.pose_R[1, 1], tag.pose_R[0, 1])
            rz_ham = float(np.degrees(yaw_rad))
            
            cX = int(tag.center[0])
            cY = int(tag.center[1])
            ir_ham = depth_frame.get_distance(cX, cY)

            tags_info_raw[tag_id] = [x_ham, y_ham, z_ham, rz_ham, ir_ham]

            if tag_id not in self.filtre_tags:
                # R=0.05 → kameraya orta güven | Q=0.001 → yavaş değişen sistem
                # Z ekseni daha titreşimli olduğu için R=0.08 ile daha fazla yumuşatılır
                self.filtre_tags[tag_id] = {
                    "x":  SimpleKalman(R=0.05,  Q=0.001),
                    "y":  SimpleKalman(R=0.05,  Q=0.001),
                    "z":  SimpleKalman(R=0.08,  Q=0.001),  
                    "rz": SimpleKalman(R=0.03,  Q=0.0005), 
                    "ir": SimpleKalman(R=0.05,  Q=0.001)
                }
            
            x_val = self.filtre_tags[tag_id]["x"].guncelle(x_ham)
            y_val = self.filtre_tags[tag_id]["y"].guncelle(y_ham)
            z_val = self.filtre_tags[tag_id]["z"].guncelle(z_ham)
            rz_deg = self.filtre_tags[tag_id]["rz"].guncelle(rz_ham)
            ir_z_m = self.filtre_tags[tag_id]["ir"].guncelle(ir_ham)

            # --- Her frame'i logla (success bağımsız, her tag tespitinde) ---
            if self.kayit_aktif:
                t = time.time() - self.log_baslangic
                for eksen, ham, kal in [
                    ("x",  x_ham,  x_val),
                    ("y",  y_ham,  y_val),
                    ("z",  z_ham,  z_val),
                    ("rz", rz_ham, rz_deg),
                ]:
                    self.kalman_log.append({
                        "t": round(t, 4),
                        "tag": tag_id,
                        "eksen": eksen,
                        "ham": round(ham, 6),
                        "kalman": round(kal, 6)
                    })

            tags_info[tag_id] = [x_val, y_val, z_val, rz_deg, ir_z_m] 
            tag_positions_3d.append([x_val, y_val, z_val])
            tag_centers_2d.append([cX, cY])
            centers_2d_dict[tag_id] = (cX, cY)
            rz_values.append(rz_deg) 

            rvec, _ = cv2.Rodrigues(tag.pose_R)
            tvec = tag.pose_t
            color_image = self.draw_axes(color_image, rvec, tvec, self.camera_matrix, self.dist_coeffs)

            (ptA, ptB, ptC, ptD) = tag.corners
            ptB = (int(ptB[0]), int(ptB[1])); ptC = (int(ptC[0]), int(ptC[1]))
            ptD = (int(ptD[0]), int(ptD[1])); ptA = (int(ptA[0]), int(ptA[1]))

            cv2.line(color_image, ptA, ptB, (0, 255, 0), 2)
            cv2.line(color_image, ptB, ptC, (0, 255, 0), 2)
            cv2.line(color_image, ptC, ptD, (0, 255, 0), 2)
            cv2.line(color_image, ptD, ptA, (0, 255, 0), 2)
            
            cv2.putText(color_image, f"TAG: {tag_id}", (ptA[0], ptA[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2, cv2.LINE_AA)
            z_yazisi = f"Z: {z_val*1000:.1f}mm"
            cv2.putText(color_image, z_yazisi, (cX - 40, cY + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4, cv2.LINE_AA) 
            cv2.putText(color_image, z_yazisi, (cX - 40, cY + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2, cv2.LINE_AA) 
            
        result_data = {"success": False, "tags_info": tags_info, "image": color_image}

        dist_583_584 = 0.0
        dist_584_586 = 0.0
        dist_586_583 = 0.0
        
        if 583 in tags_info and 584 in tags_info and 586 in tags_info:
            p583 = np.array(tags_info[583][:3])
            p584 = np.array(tags_info[584][:3])
            p586 = np.array(tags_info[586][:3])
            
            dist_583_584 = np.linalg.norm(p583 - p584) * 100
            dist_584_586 = np.linalg.norm(p584 - p586) * 100
            dist_586_583 = np.linalg.norm(p586 - p583) * 100
            
            c583 = centers_2d_dict[583]
            c584 = centers_2d_dict[584]
            c586 = centers_2d_dict[586]
            
            mid_1 = ((c583[0] + c584[0]) // 2, (c583[1] + c584[1]) // 2)
            mid_2 = ((c584[0] + c586[0]) // 2, (c584[1] + c586[1]) // 2)
            mid_3 = ((c586[0] + c583[0]) // 2, (c586[1] + c583[1]) // 2)
            
            cv2.putText(color_image, f"{dist_583_584:.1f}cm", mid_1, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(color_image, f"{dist_584_586:.1f}cm", mid_2, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(color_image, f"{dist_586_583:.1f}cm", mid_3, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(color_image, f"{dist_583_584:.1f}cm", mid_1, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 50, 255), 2)
            cv2.putText(color_image, f"{dist_584_586:.1f}cm", mid_2, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 50, 255), 2)
            cv2.putText(color_image, f"{dist_586_583:.1f}cm", mid_3, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 50, 255), 2)

        if len(tag_positions_3d) >= 3:
            pts_3d = np.array(tag_positions_3d)
            z_values = pts_3d[:, 2] 
            avg_z = float(np.mean(z_values))
            std_z = float(np.std(z_values))
            avg_rz = float(np.mean(rz_values))   


            for i in range(len(tag_centers_2d)):
                for j in range(i + 1, len(tag_centers_2d)):
                    pt1 = tuple(int(x) for x in tag_centers_2d[i])
                    pt2 = tuple(int(x) for x in tag_centers_2d[j])
                    cv2.line(color_image, pt1, pt2, (255, 255, 0), 2) 
            max_dist = -1
            best_pair = (0, 1)
            for i, j in combinations(range(len(pts_3d)), 2):
                dist = np.linalg.norm(pts_3d[i] - pts_3d[j])
                if dist > max_dist:
                    max_dist = dist
                    best_pair = (i, j)

            midpoint_3d = (pts_3d[best_pair[0]] + pts_3d[best_pair[1]]) / 2.0
            
            v1 = pts_3d[1] - pts_3d[0]
            v2 = pts_3d[2] - pts_3d[0]
            normal = np.cross(v1, v2)
            normal = normal / np.linalg.norm(normal)
            if normal[2] > 0: normal = -normal
                
            rx_deg = float(np.degrees(np.arctan2(normal[1], -normal[2])))
            ry_deg = float(np.degrees(np.arctan2(-normal[0], -normal[2])))

            try:
                imgpts, _ = cv2.projectPoints(np.array([midpoint_3d]), np.zeros(3), np.zeros(3), self.camera_matrix, self.dist_coeffs)
                midpoint_2d = tuple(imgpts[0].ravel().astype(int))
                

                cv2.circle(color_image, midpoint_2d, 8, (0, 255, 0), 2) 

                if 'depth_frame' in locals() and depth_frame:
                    ir_merkez_z_m = depth_frame.get_distance(midpoint_2d[0], midpoint_2d[1])
                    cv2.putText(color_image, f"IR Merkez Z: {ir_merkez_z_m*1000:.1f}mm", (midpoint_2d[0] - 60, midpoint_2d[1] + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
                
            except: pass
            
            info_text = f"Merkez -> X:{midpoint_3d[0]:.2f} Y:{midpoint_3d[1]:.2f} Z_Ort:{avg_z*1000:.1f}mm Std_Z:{std_z:.4f}"
            cv2.putText(color_image, info_text, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            

            aci_tolerans = 0.5
            
            rx_renk = (0, 255, 0) if abs(rx_deg) <= aci_tolerans else (0, 0, 255)
            ry_renk = (0, 255, 0) if abs(ry_deg) <= aci_tolerans else (0, 0, 255)
            
            cv2.putText(color_image, "YUZEY -> ", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
            cv2.putText(color_image, f"Rx: {rx_deg:.2f}", (95, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, rx_renk, 2)
            cv2.putText(color_image, f"Ry: {ry_deg:.2f}", (175, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, ry_renk, 2)
            cv2.putText(color_image, f"Rz: {avg_rz:.2f}", (255, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

            result_data.update({
                "success": True,
                "z1": z_values[0], "z2": z_values[1], "z3": z_values[2],
                "avg_z": avg_z, "std_z": std_z,
                "merkez_x": midpoint_3d[0], "merkez_y": midpoint_3d[1],
                "rx_deg": rx_deg, "ry_deg": ry_deg, "avg_rz": avg_rz,
                "dist_583_584": dist_583_584, "dist_584_586": dist_584_586, "dist_586_583": dist_586_583,
                "tags_info_raw": tags_info_raw 
            })

        return result_data

    def log_kaydet(self):
        """Oturum boyunca toplanan ham vs Kalman verisini CSV + grafik olarak kaydeder."""
        if not self.kalman_log:
            print("[KAMERA] Kaydedilecek veri yok.")
            return

        zaman_damgasi = datetime.now().strftime("%Y%m%d_%H%M%S")
        klasor = os.path.join("Kalibrasyon_Sonuclari", f"Kalman_Log_{zaman_damgasi}")
        os.makedirs(klasor, exist_ok=True)

        # --- 1. CSV kaydet ---
        csv_yolu = os.path.join(klasor, "kalman_ham_vs_filtre.csv")
        with open(csv_yolu, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=["t", "tag", "eksen", "ham", "kalman"])
            writer.writeheader()
            writer.writerows(self.kalman_log)
        print(f"[KAMERA] Log CSV kaydedildi: {csv_yolu}")

        # --- 2. Grafik: Her tag için Z ekseni Ham vs Kalman ---
        tag_idler = sorted(set(r["tag"] for r in self.kalman_log))
        eksenler = ["z", "x", "y", "rz"]

        for eksen in eksenler:
            fig, axes = plt.subplots(len(tag_idler), 1,
                                     figsize=(14, 4 * len(tag_idler)),
                                     sharex=True)
            if len(tag_idler) == 1:
                axes = [axes]

            fig.suptitle(f"Kalman Filtresi Performansı — Eksen: {eksen.upper()}",
                         fontsize=14, fontweight="bold")

            for ax, tag_id in zip(axes, tag_idler):
                satirlar = [r for r in self.kalman_log
                            if r["tag"] == tag_id and r["eksen"] == eksen]
                if not satirlar:
                    continue
                ts    = [r["t"]      for r in satirlar]
                ham   = [r["ham"]    for r in satirlar]
                kal   = [r["kalman"] for r in satirlar]

                ax.plot(ts, ham, color="#e74c3c", linewidth=0.8,
                        alpha=0.6, label="Ham (Gürültsüz)")
                ax.plot(ts, kal, color="#2980b9", linewidth=2.0,
                        label="Kalman (Filtrelenmiş)")

                # Gürültü büyüklüğünü sayısal göster
                fark = [abs(h - k) for h, k in zip(ham, kal)]
                ax.set_title(
                    f"Tag {tag_id} | Ort. Düzeltme: {sum(fark)/len(fark)*1000:.3f} mm  "
                    f"| Maks Düz: {max(fark)*1000:.3f} mm",
                    fontsize=10
                )
                ax.set_ylabel(f"{eksen.upper()} (m)" if eksen != "rz" else "Rz (derece)")
                ax.legend(loc="upper right", fontsize=8)
                ax.grid(True, alpha=0.3)

            axes[-1].set_xlabel("Geçen Süre (saniye)")
            plt.tight_layout()
            grafik_yolu = os.path.join(klasor, f"kalman_{eksen}_ekseni.png")
            plt.savefig(grafik_yolu, dpi=120)
            plt.close(fig)
            print(f"[KAMERA] Grafik kaydedildi: {grafik_yolu}")

        print(f"[KAMERA] Toplam {len(self.kalman_log)} satır log kaydedildi -> {klasor}")

    def stop(self):
        self.log_kaydet()   # Önce logu yaz, sonra kapat
        self.pipeline.stop()
        print("[KAMERA] Kapatıldı.")