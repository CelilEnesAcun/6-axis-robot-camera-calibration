import sys
import time
import contextlib
import io
import math
import numpy as np


sys.path.append('/home/ubuntu/table_verify/fairino-python-sdk-main/linux/fairino')
import Robot

class RobotKontrol:
    def __init__(self, ip='192.168.58.2', log_callback=None):
        self.ip = ip
        self.robot = None
        # GUI log sistemine bağlanmak için callback. None ise print() kullanılır.
        self._log = log_callback if log_callback else print

        self.CAM_X_CARPAN = 1.0   
        self.CAM_Y_CARPAN = 1.0   
        self.CAM_X_Y_YER_DEGISTIR = False  


    def baglan(self):
        if self.robot is not None:
            return True
        try:
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                self.robot = Robot.RPC(self.ip)
            time.sleep(0.5) 
            
            # --- YENİ ZIRH: Bağlantı gerçekten var mı diye robotun durumunu soruyoruz ---
            err, _ = self.state_al()
            if err == -1:
                self.robot = None
                return False
                
            return True
        except Exception as e:
            self._log(f"[ROBOT] Bağlantı hatası: {e}")
            return False

    def kapat(self):
        if self.robot:
            self.robot.CloseRPC()
            self.robot = None

    def pose_al(self):
        if not self.robot: return -1, None
        try:
            ret = self.robot.GetActualTCPPose(0) 
            if isinstance(ret, (tuple, list)):
                err = ret[0]
                pose = ret[1]
                if err == 0 and pose and len(pose) >= 6:
                    return 0, [float(pose[i]) for i in range(6)]
        except Exception:
            pass
        try:
            p = self.robot.robot_state_pkg.tl_cur_pos
            return 0, [float(p[i]) for i in range(6)]
        except:
            return -1, None

    def state_al(self):
        if not self.robot: return -1, None
        try:
            ret = self.robot.GetProgramState()
            if isinstance(ret, (tuple, list)) and len(ret) >= 2:
                return ret[0], ret[1]
        except:
            pass
        return -1, None

    def euler_to_rot_matrix(self, rx_deg, ry_deg, rz_deg):
        rx = math.radians(rx_deg)
        ry = math.radians(ry_deg)
        rz = math.radians(rz_deg)
        
        cx, sx = math.cos(rx), math.sin(rx)
        cy, sy = math.cos(ry), math.sin(ry)
        cz, sz = math.cos(rz), math.sin(rz)
        
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        
        return Rz @ Ry @ Rx

    def hareket_et(self, hedef_pose, vel=20.0, acc=50.0, blendR=-1.0):
        if self.robot:
            self.robot.MoveL(
                desc_pos=hedef_pose, tool=1, user=0, vel=vel, acc=acc, 
                ovl=100.0, blendR=blendR, exaxis_pos=[0.0,0.0,0.0,0.0], 
                search=0, offset_flag=0, offset_pos=[0.0,0.0,0.0,0.0,0.0,0.0]
            )
    def tool_z_dalis_hesapla(self, anlik_poz, inilecek_mm):
        """
        Robotun Base (Dünya) koordinatlarına göre değil, kendi Tool (Uç) açısına göre 
        Z ekseninde (kameranın baktığı yönde) ileri/geri gitmesini sağlayan kinematik hesaplayıcı.
        """
        x, y, z, rx, ry, rz = anlik_poz
        
        rx_r = math.radians(rx)
        ry_r = math.radians(ry)
        rz_r = math.radians(rz)
        
        Rx = np.array([[1, 0, 0],
                       [0, np.cos(rx_r), -np.sin(rx_r)],
                       [0, np.sin(rx_r), np.cos(rx_r)]])
                       
        Ry = np.array([[np.cos(ry_r), 0, np.sin(ry_r)],
                       [0, 1, 0],
                       [-np.sin(ry_r), 0, np.cos(ry_r)]])
                       
        Rz = np.array([[np.cos(rz_r), -np.sin(rz_r), 0],
                       [np.sin(rz_r), np.cos(rz_r), 0],
                       [0, 0, 1]])
                       
        R = Rz @ Ry @ Rx 
        
        tool_hareket_vektoru = np.array([0, 0, inilecek_mm])
        
        base_hareket_vektoru = R @ tool_hareket_vektoru
        
        yeni_x = x + base_hareket_vektoru[0]
        yeni_y = y + base_hareket_vektoru[1]
        yeni_z = z + base_hareket_vektoru[2]
        
        return [yeni_x, yeni_y, yeni_z, rx, ry, rz]
    

    def yonelim_rotasi_olustur(self, base_pose):
        min_aci, max_aci, adim = -5.0, 5.0, 0.5 
        adim_sayisi = int(round((max_aci - min_aci) / adim)) + 1
        aci_listesi = [round(min_aci + i * adim, 3) for i in range(adim_sayisi)]
        hedef_listesi = []
        for idx, ry_offset in enumerate(aci_listesi):
            rx_listesi = aci_listesi[:] if idx % 2 == 0 else aci_listesi[::-1]       
            for rx_offset in rx_listesi:
                hedef_pose = base_pose.copy()
                hedef_pose[3] += rx_offset  
                hedef_pose[4] += ry_offset 
                hedef_listesi.append(hedef_pose)
        return hedef_listesi


    def tage_git(self, anlik_poz, cam_x_m, cam_y_m, cam_rx_deg=0.0, cam_ry_deg=0.0, cam_rz_deg=0.0):
        if not self.robot: return "Hata: Robot bağlı değil!"

        if self.CAM_X_Y_YER_DEGISTIR:
            cam_x_m, cam_y_m = cam_y_m, cam_x_m


        GAIN = 0.3
        cam_x_mm = float(cam_x_m * 1000.0 * self.CAM_X_CARPAN * GAIN)
        cam_y_mm = float(cam_y_m * 1000.0 * self.CAM_Y_CARPAN * GAIN)
        self._log(f"[ROBOT] tage_git: CAM_X:{cam_x_m:.4f}m → {cam_x_mm:+.1f}mm | CAM_Y:{cam_y_m:.4f}m → {cam_y_mm:+.1f}mm")


        rx_offset = float(cam_rx_deg * 0.35)
        ry_offset = float(cam_ry_deg * 0.35)
        rz_offset = float(cam_rz_deg * 0.20)

        ofset_dizisi = [cam_x_mm, cam_y_mm, 0.0, rx_offset, ry_offset, rz_offset]

        distance = max(abs(cam_x_mm), abs(cam_y_mm))
        aci_farki = abs(cam_rz_deg) 
        
        vel = max(12.0, min(25.0, (distance * 1.8) + (aci_farki * 4.0)))   

        self.robot.MoveL(
            desc_pos=anlik_poz,
            tool=1,
            user=0, 
            vel=vel, 
            acc=40.0,       
            ovl=100.0, 
            blendR=-1.0, 
            exaxis_pos=[0.0, 0.0, 0.0, 0.0], 
            search=0, 
            offset_flag= 2, 
            offset_pos=ofset_dizisi
        )
        return f"X:{cam_x_mm:+.2f}mm Y:{cam_y_mm:+.2f}mm | vel={vel:.1f}mm/s"


    def tool2_havadan_git(self, hedef_pose):
        if not self.robot: return "Hata: Robot bağlı değil!"
        
        x, y, z, rx, ry, rz = hedef_pose

        self.robot.MoveL(
            desc_pos=[float(x), float(y), float(z), float(rx), float(ry), float(rz)],
            tool=2,
            user=0, 
            vel=18, 
            acc=40.0, 
            ovl=100.0, 
            blendR=-1.0, 
            exaxis_pos=[0.0,0.0,0.0,0.0], 
            search=0, 
            offset_flag=0, 
            offset_pos=[0.0,0.0,0.0,0.0,0.0,0.0]
        )
        
        self._log("[ROBOT] Tool 2 hizalandı.")
        return "Tool 2 hedefe ulaştı."