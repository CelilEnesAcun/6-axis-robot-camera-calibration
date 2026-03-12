import time

class KalibrasyonMotoru:
    def __init__(self, worker_referansi):
        self.worker = worker_referansi 
        self.oto_asama = 1              
        self.taslak_harita = {}         
        self.hassas_harita = {}         
        self.dalis_tag_sirasi = [583, 584, 586] 
        self.aktif_tag_index = 0        
        self.kaba_merkez_kamera = None  
        self.yukaridan_asama = 1
        self.stage2_merkez_poz = None
        # Z eşitleme turu takibi — __init__'te tanımlanmış
        self.z_esitleme_tur_sayisi = 0
        self.en_iyi_z_farki = float('inf')
        self.en_iyi_hizalama_pozu = None
        self.en_iyi_merkez_x = 0.0
        self.en_iyi_merkez_y = 0.0

    def otonom_donguyu_islet(self):
        """Aşama 1'den Aşama 4'e kadar olan tüm kararları veren fonksiyon."""
        try:
            # E-Stop bayrağı havadaysa hiçbir şeye başlama, anında dön!
            if getattr(self.worker, 'acil_durdurma', False):
                return

            if self.worker.kullanici_onayi_bekleniyor:
                time.sleep(0.1)
                return

            if self.oto_asama == 1:
                self.worker.bekle_ve_guncelle(3.0)
                cam_data = self.worker.kamera.get_data()
                
                if not cam_data.get("success"):
                    self.worker.sinyal_log.emit("[HATA] 3 tag kamerada görünmüyor.")
                    self.worker.bekle_ve_guncelle(3.0)
                    return 
                    
                rx_hata = cam_data.get("rx_deg", 0.0)
                ry_hata = cam_data.get("ry_deg", 0.0)
                rz_hata = cam_data.get("avg_rz", 0.0) 
                merkez_x_mm = cam_data.get("merkez_x", 0.0) * 1000.0
                merkez_y_mm = cam_data.get("merkez_y", 0.0) * 1000.0
                
                self.worker.sinyal_log.emit(f"[Aşama 1] Kaba: X:{merkez_x_mm:.1f} Y:{merkez_y_mm:.1f} | Eğim: Rx:{rx_hata:.1f}° Ry:{ry_hata:.1f}°")

                T_KABA_MERKEZ = self.worker.ayarlar["kalibrasyon"]["tolerans_kaba_merkez_mm"]
                T_KABA_ACI = self.worker.ayarlar["kalibrasyon"]["tolerans_kaba_aci_derece"]
                
                if abs(merkez_x_mm) < T_KABA_MERKEZ and abs(merkez_y_mm) < T_KABA_MERKEZ and abs(rz_hata) < 1.0 and abs(rx_hata) < T_KABA_ACI and abs(ry_hata) < T_KABA_ACI:

                    self.worker.sinyal_log.emit("[Aşama 1] Tamamlandı. Yüzeye paralel ve merkezde.")
                    self.oto_asama = 2 
                    self.worker.sinyal_onay_iste.emit("Harita Çıkarmaya (Aşama 2) Geçmek İçin")
                    self.worker.kullanici_onayi_bekleniyor = True

                else:
                    err_pose, anlik_poz = self.worker.robot.pose_al()
                    if err_pose == 0:
                        hedef_poz = anlik_poz.copy()
                        
                        # 1. ÖNCELİK: X ve Y
                        if abs(merkez_x_mm) >= 5.0 or abs(merkez_y_mm) >= 5.0:
                            robot_x_ofseti = merkez_y_mm * 0.45
                            robot_y_ofseti = merkez_x_mm * 0.45
                            ofset_dizisi = [robot_x_ofseti, robot_y_ofseti, 0.0, 0.0, 0.0, 0.0]
                            self.worker.robot.robot.MoveL(
                                desc_pos=anlik_poz, tool=1, user=0, vel=25.0, acc=50.0, 
                                ovl=100.0, blendR=-1.0, exaxis_pos=[0.0, 0.0, 0.0, 0.0], 
                                search=0, offset_flag=1, offset_pos=ofset_dizisi
                            )
                        # 2. ÖNCELİK: Rz (Gönye)
                        elif abs(rz_hata) >= 1.0:
                            hedef_poz[5] -= rz_hata * 0.50
                            self.worker.robot.hareket_et(hedef_poz, vel=20.0, acc=40.0)
                        # 3. ÖNCELİK: Rx ve Ry (Yüzeye Eğilme)
                        else:
                            hedef_poz[3] += rx_hata * 0.45
                            hedef_poz[4] -= ry_hata * 0.45
                            self.worker.robot.hareket_et(hedef_poz, vel=15.0, acc=30.0)
                            
                        self.worker.bekle_ve_guncelle(3.0)

            elif self.oto_asama == 2:
                self.worker.sinyal_log.emit("[Aşama 2] Harita çıkarılıyor...")
                self.worker.bekle_ve_guncelle(3.0) 
                cam_data = self.worker.kamera.get_data()
                
                if cam_data.get("success") and "tags_info" in cam_data:
                    err_pose, anlik_poz = self.worker.robot.pose_al()
                    self.taslak_harita.clear() 
                    self.stage2_merkez_poz = anlik_poz.copy() 
                    
                    for t_id in self.dalis_tag_sirasi:
                        if t_id in cam_data["tags_info"]:
                            tag_cam_pos = cam_data["tags_info"][t_id]
                            cam_x = tag_cam_pos[0] * 1000.0 * self.worker.robot.CAM_X_CARPAN 
                            cam_y = tag_cam_pos[1] * 1000.0 * self.worker.robot.CAM_Y_CARPAN
                            self.taslak_harita[t_id] = [cam_y, cam_x]
                        
                    if len(self.taslak_harita) == len(self.dalis_tag_sirasi):
                        self.kaba_merkez_kamera = [cam_data["merkez_x"]*1000.0 + anlik_poz[0], cam_data["merkez_y"]*1000.0 + anlik_poz[1]]
                        self.worker.sinyal_log.emit("[Aşama 2] Tamamlandı. Ofsetler kaydedildi.")
                        self.oto_asama = 3
                        self.aktif_tag_index = 0 
                        self.worker.sinyal_onay_iste.emit(f"Tag {self.dalis_tag_sirasi[0]} Dalışına Başlamak İçin")
                        self.worker.kullanici_onayi_bekleniyor = True
                    else:
                        self.worker.sinyal_log.emit("[HATA] Tag okunamadı. Tekrar deneniyor...")
                        self.worker.bekle_ve_guncelle(3.0)
                else:
                    self.worker.sinyal_log.emit("[HATA] Harita oluşturulamadı. Tekrar deneniyor...")
                    self.worker.bekle_ve_guncelle(3.0)

            elif self.oto_asama == 3:
                if self.aktif_tag_index >= len(self.dalis_tag_sirasi):
                    self.worker.sinyal_log.emit("[Aşama 3] Tamamlandı. Koordinatlar kaydedildi.")
                    self.oto_asama = 4
                    return
                    
                hedef_tag_id = self.dalis_tag_sirasi[self.aktif_tag_index]
                self.worker.sinyal_log.emit(f"[Aşama 3] Tag {hedef_tag_id} üzerine gidiliyor...")
                
                # Tag haritada var mı kontrol et
                if hedef_tag_id not in self.taslak_harita:
                    self.worker.sinyal_log.emit(f"[HATA] Tag {hedef_tag_id} haritada bulunamadı.")
                    self.worker.bekle_ve_guncelle(3.0)
                    return
                
                kaba_x, kaba_y = self.taslak_harita[hedef_tag_id]
                ofset_dizisi = [kaba_x, kaba_y, 0.0, 0.0, 0.0, 0.0]
                
                self.worker.robot.robot.MoveL(
                    desc_pos=self.stage2_merkez_poz, tool=1, user=0, 
                    vel=30.0, acc=50.0, ovl=100.0, blendR=-1.0, 
                    exaxis_pos=[0.0, 0.0, 0.0, 0.0], search=0, 
                    offset_flag=1, offset_pos=ofset_dizisi
                )
                self.worker.bekle_ve_guncelle(3.0)
                
                cam_data = self.worker.kamera.get_data()

                if cam_data and "tags_info" in cam_data and hedef_tag_id in cam_data["tags_info"]:
                    tag_cam_z_m = cam_data["tags_info"][hedef_tag_id][2]
                    anlik_mesafe_mm = tag_cam_z_m * 1000.0
                    inilecek_fark_mm = anlik_mesafe_mm - self.worker.hedef_z_mesafesi
                    
                    if abs(inilecek_fark_mm) > 5.0: 
                        self.worker.sinyal_log.emit(f"[Aşama 3] Z düzeltme: {inilecek_fark_mm:.1f} mm")
                        err_pose, anlik_poz = self.worker.robot.pose_al()
                        dalis_pozu = self.worker.robot.tool_z_dalis_hesapla(anlik_poz, inilecek_fark_mm)
                        self.worker.robot.hareket_et(dalis_pozu, vel=15.0, acc=40.0)
                        self.worker.bekle_ve_guncelle(4.0) 
                   
                    tolerans = self.worker.ayarlar["kalibrasyon"]["tolerans_hassas_merkez_mm"]

                    for deneme in range(15): 
                        self.worker.bekle_ve_guncelle(3.0)
                        cam_data_hassas = self.worker.kamera.get_data()
                        if cam_data_hassas and "tags_info" in cam_data_hassas and hedef_tag_id in cam_data_hassas["tags_info"]:
                            t_info = cam_data_hassas["tags_info"][hedef_tag_id]
                            h_x, h_y = t_info[0]*1000.0, t_info[1]*1000.0
                            
                            self.worker.sinyal_log.emit(f"  [{deneme+1}/15] Sapma: X:{h_x:.1f} mm | Y:{h_y:.1f} mm")
                            
                            if abs(h_x) < tolerans and abs(h_y) < tolerans:
                                self.worker.sinyal_log.emit(f"[Aşama 3] Tag {hedef_tag_id} merkezlendi.")
                                optik_z = t_info[2] * 1000.0
                                ir_z = t_info[4] * 1000.0 if len(t_info) > 4 else 0.0
                                self.worker.sinyal_log.emit(f"[SENSÖR] Optik: {optik_z:.1f} mm | IR: {ir_z:.1f} mm")

                                _, kesin_poz = self.worker.robot.pose_al()
                                self.hassas_harita[hedef_tag_id] = kesin_poz

                                if cam_data_hassas and cam_data_hassas.get("image") is not None:
                                    self.worker.veri_asistani.tag_fotograflari[hedef_tag_id] = {
                                        "image": cam_data_hassas["image"].copy(),
                                        "poz": kesin_poz.copy(),
                                        "kamera_z": t_info[2] * 1000.0,
                                        "hata_x": h_x,
                                        "hata_y": h_y
                                    }
                      
                                kalkis_pozu = self.worker.robot.tool_z_dalis_hesapla(kesin_poz, -inilecek_fark_mm) 
                                self.worker.robot.hareket_et(kalkis_pozu, vel=20.0, acc=50.0)
                                self.worker.bekle_ve_guncelle(3.0)
                                
                                self.aktif_tag_index += 1 
                                if self.aktif_tag_index < len(self.dalis_tag_sirasi):
                                    siradaki = self.dalis_tag_sirasi[self.aktif_tag_index]
                                    self.worker.sinyal_onay_iste.emit(f"Tag {siradaki} Dalışına Geçmek İçin")
                                else:
                                    self.worker.sinyal_onay_iste.emit("Merkez Hesaplamasına Geçmek İçin")
                                self.worker.kullanici_onayi_bekleniyor = True
                                return  
                            else:
                                _, anlik = self.worker.robot.pose_al()
                                self.worker.robot.tage_git(anlik, t_info[0], t_info[1], 0, 0, 0)
                        else:
                            self.worker.sinyal_log.emit(f"  [{deneme+1}/15] Tag görünmüyor, tekrar deneniyor...")
                    else:
                        self.worker.sinyal_log.emit(f"[UYARI] Tag {hedef_tag_id} tolerans dışı. Son konum kaydedildi.")
                        _, kesin_poz = self.worker.robot.pose_al()
                        self.hassas_harita[hedef_tag_id] = kesin_poz
                        self.aktif_tag_index += 1
                        self.worker.sinyal_onay_iste.emit(f"Tag {hedef_tag_id} atlanıyor, sonraki için")
                        self.worker.kullanici_onayi_bekleniyor = True
                        return
                else:
                     self.worker.sinyal_log.emit(f"[HATA] Tag {hedef_tag_id} görünmüyor. Kaba rotaya dönülüyor.")
                     self.worker.bekle_ve_guncelle(3.0)

            elif self.oto_asama == 4:
                self.worker.sinyal_log.emit("[Aşama 4] Merkez hesaplanıyor...")
                # KeyError koruması: tag'ler hassas_haritada olmalı
                if 583 not in self.hassas_harita or 586 not in self.hassas_harita:
                    self.worker.sinyal_log.emit("[HATA] Tag 583/586 bulunamadı. Aşama 3'e dönülüyor.")
                    self.oto_asama = 3
                    return
                poz_583 = self.hassas_harita[583]
                poz_586 = self.hassas_harita[586]
                
                hesaplanan_x = (poz_583[0] + poz_586[0]) / 2.0
                hesaplanan_y = (poz_583[1] + poz_586[1]) / 2.0
                
                SISTEMATIK_X_OFSET = self.worker.ayarlar["kalibrasyon"]["sistematik_x_ofset"]
                SISTEMATIK_Y_OFSET = self.worker.ayarlar["kalibrasyon"]["sistematik_y_ofset"]
                
                gercek_merkez_x = hesaplanan_x + SISTEMATIK_X_OFSET
                gercek_merkez_y = hesaplanan_y + SISTEMATIK_Y_OFSET
                
                self.worker.sinyal_log.emit(f"[Aşama 4] Ham merkez: X:{hesaplanan_x:.2f} Y:{hesaplanan_y:.2f}")
                self.worker.sinyal_log.emit(f"[Aşama 4] Ofset: X:{SISTEMATIK_X_OFSET} Y:{SISTEMATIK_Y_OFSET}")
                self.worker.sinyal_log.emit(f"[Aşama 4] Kalibre merkez: X:{gercek_merkez_x:.2f} Y:{gercek_merkez_y:.2f}")
                
                self.worker.sinyal_log.emit("[Aşama 4] Merkez hesaplandı. Hedefe gidiliyor...")
                
                # İlk olarak merkeze (eski açıyla) gidiyoruz
                ilk_hedef = [gercek_merkez_x, gercek_merkez_y, poz_583[2], poz_583[3], poz_583[4], poz_583[5]]
                self.worker.robot.hareket_et(ilk_hedef, vel=25.0, acc=50.0)
                self.worker.bekle_ve_guncelle(3.0) 
                
                # --- YENİ: MERKEZDE BİLEK DÜZELTME (FİNAL JİLETLEME) ---
                self.worker.sinyal_log.emit("[Aşama 4] Açısal düzeltme yapılıyor...")
                for _ in range(6):
                    cam_data = self.worker.kamera.get_data()
                    if not cam_data.get("success"): continue
                    
                    rx_hata = cam_data.get("rx_deg", 0.0)
                    ry_hata = cam_data.get("ry_deg", 0.0)
                    
                    # Kamera yüzeye tam paralel olana kadar döngü çalışır
                    T_HASSAS_ACI = self.worker.ayarlar["kalibrasyon"]["tolerans_hassas_aci_derece"]
                    if abs(rx_hata) <= T_HASSAS_ACI and abs(ry_hata) <= T_HASSAS_ACI:
                        
                        break
                        
                    err_pose, anlik_poz = self.worker.robot.pose_al()
                    if err_pose == 0:
                        hedef_poz = anlik_poz.copy()
                        hedef_poz[3] += rx_hata * 0.45
                        hedef_poz[4] -= ry_hata * 0.45
                        self.worker.robot.hareket_et(hedef_poz, vel=10.0, acc=20.0)
                        self.worker.bekle_ve_guncelle(3.0)
       
                _, final_poz = self.worker.robot.pose_al()
                self.worker.kalibre_edilmis_en_iyi_poz = final_poz.copy()
                self.worker.kayitli_tag_pozisyonlari["MERKEZ"] = self.worker.kalibre_edilmis_en_iyi_poz

                cam_data = self.worker.kamera.get_data()
                if cam_data and cam_data.get("image") is not None:
                    self.worker.veri_asistani.en_iyi_fotograf = cam_data["image"].copy()

                # Aşama 4 bitti — gerçek kamera verisiyle son kaydı oluştur
                cam_data_son = self.worker.kamera.get_data() if self.worker.kamera and self.worker.kamera.bagli else None
                kayit = {
                    "Zaman": time.time(),
                    "Robot_X": final_poz[0], "Robot_Y": final_poz[1], "Robot_Z": final_poz[2],
                    "Robot_Rx": final_poz[3], "Robot_Ry": final_poz[4], "Robot_Rz": final_poz[5],
                    "Tag1_Z": 0.0, "Tag2_Z": 0.0, "Tag3_Z": 0.0,
                    "Avg_Z": 0.0, "Std_Z (Hata)": 0.0,
                    "Dist_583_584": 0.0, "Dist_584_586": 0.0, "Dist_586_583": 0.0
                }
                if cam_data_son and cam_data_son.get("success"):
                    kayit["Tag1_Z"] = cam_data_son.get("z1", 0.0)
                    kayit["Tag2_Z"] = cam_data_son.get("z2", 0.0)
                    kayit["Tag3_Z"] = cam_data_son.get("z3", 0.0)
                    kayit["Avg_Z"] = cam_data_son.get("avg_z", 0.0)
                    kayit["Std_Z (Hata)"] = cam_data_son.get("std_z", 0.0)
                    kayit["Dist_583_584"] = cam_data_son.get("dist_583_584", 0.0)
                    kayit["Dist_584_586"] = cam_data_son.get("dist_584_586", 0.0)
                    kayit["Dist_586_583"] = cam_data_son.get("dist_586_583", 0.0)
                self.worker.veri_asistani.kaydedilen_veriler.append(kayit)
                
                self.worker.son_basarili_mod = "YAKIN_TARAMA" 
                self.worker.sinyal_log.emit("[TAMAM] Kalibrasyon tamamlandı.")
                self.worker.islem_modu = None
                self.worker.islemi_bitir()
                
        except InterruptedError as e:
            self.worker.sinyal_log.emit(f"[ACİL] Yakın tarama iptal edildi: {str(e)}")
            self.oto_asama = 1
            self.worker.islem_modu = None
            return

    def hedef_bul_ve_kaydet(self, hedeflenen_tag):
        """Arayüzden seçilen tek bir tag'e veya merkeze uçma algoritması"""
        try:
            if getattr(self.worker, 'acil_durdurma', False):
                return
                
            self.worker.sinyal_log.emit(f"[İŞLEM] Hedef: {hedeflenen_tag} aranıyor.")
            self.worker.bekle_ve_guncelle(3.0)
            
            for deneme in range(15):
                cam_data = self.worker.kamera.get_data()
                if not cam_data.get("success"):
                    continue
                    
                if hedeflenen_tag == "MERKEZ":
                    if "merkez_x" in cam_data:
                        self.worker.robot.tage_git(self.worker.robot.pose_al()[1], cam_data["merkez_x"], cam_data["merkez_y"], 0,0,0)
                        self.worker.sinyal_log.emit("[TAMAM] Merkeze ulaşıldı.")
                        return
                else:
                    if "tags_info" in cam_data and hedeflenen_tag in cam_data["tags_info"]:
                        t_info = cam_data["tags_info"][hedeflenen_tag]
                        self.worker.robot.tage_git(self.worker.robot.pose_al()[1], t_info[0], t_info[1], 0,0,0)
                        self.worker.sinyal_log.emit(f"[TAMAM] Tag {hedeflenen_tag} üzerine ulaşıldı.")
                        return
                self.worker.bekle_ve_guncelle(3.0)
            self.worker.sinyal_log.emit("[HATA] Hedef bulunamadı veya ulaşılamadı.")
            
        except InterruptedError as e:
            self.worker.sinyal_log.emit(f"[ACİL] Hedefe gitme iptal edildi: {str(e)}")
            self.worker.islem_modu = None
            return
    
    def yukaridan_taramayi_islet(self):
        """3 Kademeli Yukarıdan Tarama: 1) Merkez X-Y, 2) Rz Gönye, 3) Rx-Ry Eşitleme"""
        try:
            if getattr(self.worker, 'acil_durdurma', False):
                return
                
            self.worker.bekle_ve_guncelle(3.0) 
            cam_data = self.worker.kamera.get_data()
            
            if not cam_data.get("success") or "tags_info" not in cam_data:
                self.worker.sinyal_log.emit("[HATA] Tag'ler görünmüyor. Lütfen robotu yukarı kaldırın.")
                self.worker.bekle_ve_guncelle(3.0)
                return

            if self.yukaridan_asama == 1:
                merkez_x_mm = cam_data.get("merkez_x", 0.0) * 1000.0
                merkez_y_mm = cam_data.get("merkez_y", 0.0) * 1000.0
                
                self.worker.sinyal_log.emit(f"[Aşama 1] Merkezleme: X:{merkez_x_mm:.1f} mm | Y:{merkez_y_mm:.1f} mm")

                T_HASSAS_MERKEZ = self.worker.ayarlar["kalibrasyon"]["tolerans_hassas_merkez_mm"]
                if abs(merkez_x_mm) < T_HASSAS_MERKEZ and abs(merkez_y_mm) < T_HASSAS_MERKEZ:

                    self.worker.sinyal_log.emit("[Aşama 1] Tamamlandı. Rz düzeltmeye geçiliyor.")
                    self.yukaridan_asama = 2
                    return

                K_p_mm = 0.40
                x_adim = merkez_y_mm * K_p_mm  
                y_adim = merkez_x_mm * K_p_mm  
                
                err_pose, anlik_poz = self.worker.robot.pose_al()
                if err_pose == 0:
                    ofset_dizisi = [x_adim, y_adim, 0.0, 0.0, 0.0, 0.0]
                    self.worker.robot.robot.MoveL(
                        desc_pos=anlik_poz, tool=1, user=0, vel=20.0, acc=40.0, 
                        ovl=100.0, blendR=-1.0, exaxis_pos=[0.0,0.0,0.0,0.0], search=0, 
                        offset_flag=1, offset_pos=ofset_dizisi
                    )
                    self.worker.bekle_ve_guncelle(3.0)

            # =================================================================
            # AŞAMA 2: SADECE Rz (DÖNÜKLÜK) EKSENİNİ GÖNYELE
            # =================================================================
            elif self.yukaridan_asama == 2:
                rz_hata = cam_data.get("avg_rz", 0.0)
                self.worker.sinyal_log.emit(f" [Aşama 2] Rz Gönyeleme: Sapma = {rz_hata:.2f}°")
                
                # Rz hatası 0.5 derecenin altındaysa Z Eşitlemeye geç
                if abs(rz_hata) <= 0.5:
                    self.worker.sinyal_log.emit("[Aşama 2] Tamamlandı. Z eşitlemeye geçiliyor.")
                    self.yukaridan_asama = 3
                    return
                    
                K_p_rz = 0.50
                rz_adim = rz_hata * K_p_rz
                
                err_pose, anlik_poz = self.worker.robot.pose_al()
                if err_pose == 0:
                    hedef_poz = anlik_poz.copy()
                    hedef_poz[5] -= rz_adim # Kendi etrafında fırıldak gibi dönerek sıfırla
                    self.worker.robot.hareket_et(hedef_poz, vel=15.0, acc=30.0)
                    self.worker.bekle_ve_guncelle(3.0)

            elif self.yukaridan_asama == 3:
                tags = cam_data["tags_info"]
                if 583 not in tags or 584 not in tags or 586 not in tags:
                    self.worker.sinyal_log.emit("[UYARI] Tag'ler kayboldu. Merkezlemeye dönülüyor.")
                    self.yukaridan_asama = 1 
                    return
                    
                z_583 = tags[583][2] * 1000.0
                z_584 = tags[584][2] * 1000.0
                z_586 = tags[586][2] * 1000.0
                
                z_list = [z_583, z_584, z_586]
                z_farki = max(z_list) - min(z_list)
                
                rx_hata = cam_data.get("rx_deg", 0.0)
                ry_hata = cam_data.get("ry_deg", 0.0)
                
                self.worker.sinyal_log.emit(f" [Aşama 3] Z_583:{z_583:.1f} | Z_584:{z_584:.1f} | Z_586:{z_586:.1f}")
                self.worker.sinyal_log.emit(f"   └─ Z Farkı: {z_farki:.1f}mm | Kalan Eğim: Rx:{rx_hata:.2f}° Ry:{ry_hata:.2f}°")

                # z_esitleme nitelikleri artık __init__'te tanımlı, burada sadece sıfırlanır
                if self.z_esitleme_tur_sayisi == 0:
                    self.en_iyi_z_farki = float('inf')
                    self.en_iyi_hizalama_pozu = None
                    self.en_iyi_merkez_x = 0.0
                    self.en_iyi_merkez_y = 0.0

                err_pose, anlik_poz = self.worker.robot.pose_al()
                merkez_x = cam_data.get("merkez_x", 0.0) * 1000.0 + anlik_poz[0]
                merkez_y = cam_data.get("merkez_y", 0.0) * 1000.0 + anlik_poz[1]

                if z_farki < self.en_iyi_z_farki:
                    self.en_iyi_z_farki = z_farki
                    self.en_iyi_hizalama_pozu = anlik_poz.copy()
                    self.en_iyi_merkez_x = merkez_x
                    self.en_iyi_merkez_y = merkez_y
                    self.worker.sinyal_log.emit(f"[Aşama 3] En iyi sonuç güncellendi: {z_farki:.1f} mm fark.")

                basarili_kabul_et = False
                hedefe_ulasildi = False

                T_Z_FARKI = self.worker.ayarlar["kalibrasyon"]["tolerans_yukaridan_z_farki_mm"]
                if z_farki <= T_Z_FARKI and abs(rx_hata) <= 1.0 and abs(ry_hata) <= 1.0:        
                    self.worker.sinyal_log.emit("[TAMAM] Yüzey paralel ve merkezde.")
                    basarili_kabul_et = True
                    hedefe_ulasildi = True
                    
                elif self.z_esitleme_tur_sayisi >= 10:
                    self.worker.sinyal_log.emit(f"[BİLGİ] Tur limiti aşıldı. Kaydedilen en iyi pozisyona dönülüyor ({self.en_iyi_z_farki:.1f} mm).")
                    basarili_kabul_et = True

                if basarili_kabul_et:
                    # config.json'dan oku (hard-coded değil!)
                    SISTEMATIK_X_OFSET = self.worker.ayarlar["kalibrasyon"]["sistematik_x_ofset"]
                    SISTEMATIK_Y_OFSET = self.worker.ayarlar["kalibrasyon"]["sistematik_y_ofset"]
                    self.worker.sinyal_log.emit(f"[Aşama 3] Ofset uygulandı: X:{SISTEMATIK_X_OFSET} Y:{SISTEMATIK_Y_OFSET}")

                    if not hedefe_ulasildi and self.en_iyi_hizalama_pozu is not None:
                        self.worker.robot.hareket_et(self.en_iyi_hizalama_pozu, vel=15.0, acc=30.0)
                        self.worker.bekle_ve_guncelle(3.0)
                        
                        gercek_x = self.en_iyi_merkez_x + SISTEMATIK_X_OFSET
                        gercek_y = self.en_iyi_merkez_y + SISTEMATIK_Y_OFSET
                        kaydedilecek_poz = [gercek_x, gercek_y, self.en_iyi_hizalama_pozu[2], self.en_iyi_hizalama_pozu[3], self.en_iyi_hizalama_pozu[4], self.en_iyi_hizalama_pozu[5]]
                    else:
                        gercek_x = merkez_x + SISTEMATIK_X_OFSET
                        gercek_y = merkez_y + SISTEMATIK_Y_OFSET
                        kaydedilecek_poz = [gercek_x, gercek_y, anlik_poz[2], anlik_poz[3], anlik_poz[4], anlik_poz[5]]
                    
                   
                    cam_data_final = self.worker.kamera.get_data()
                    if cam_data_final and "tags_info" in cam_data_final:
                        _, guncel_poz = self.worker.robot.pose_al()
                        for t_id in [583, 584, 586]:
                            if t_id in cam_data_final["tags_info"]:
                                t_info = cam_data_final["tags_info"][t_id]
                                
                                cam_x = t_info[0] * 1000.0 * self.worker.robot.CAM_X_CARPAN
                                cam_y = t_info[1] * 1000.0 * self.worker.robot.CAM_Y_CARPAN
                          
                                tag_base_x = guncel_poz[0] + cam_y
                                tag_base_y = guncel_poz[1] + cam_x
                            
                                gercek_masa_z = guncel_poz[2] - (t_info[2] * 1000.0)
                                
                                sanal_poz_z = gercek_masa_z + self.worker.hedef_z_mesafesi
                                sanal_poz = [tag_base_x, tag_base_y, sanal_poz_z, guncel_poz[3], guncel_poz[4], guncel_poz[5]]
                                
                                foto = cam_data_final.get("image")
                   
                                self.worker.veri_asistani.tag_fotograflari[t_id] = {
                                    "image": foto.copy() if foto is not None else None,
                                    "poz": sanal_poz,
                                    "kamera_z": t_info[2] * 1000.0,
                                    "hata_x": cam_x,
                                    "hata_y": cam_y
                                }
                    
                    self.z_esitleme_tur_sayisi = 0  # sıfırla — bir sonraki çalışma için
                    self.en_iyi_z_farki = float('inf')
                    
                    self.worker.kalibre_edilmis_en_iyi_poz = kaydedilecek_poz
                    self.worker.kayitli_tag_pozisyonlari["MERKEZ"] = self.worker.kalibre_edilmis_en_iyi_poz
                    
                    self.worker.son_basarili_mod = "YUKARIDAN_TARAMA"
                    self.worker.islem_modu = None
                    self.worker.islemi_bitir()
                    return
                    
                self.z_esitleme_tur_sayisi += 1
                self.worker.sinyal_log.emit(f"[Aşama 3] Tur {self.z_esitleme_tur_sayisi}/10 — Eğim düzeltiliyor.")
                
                K_p_aci = 0.40  
                rx_adim = rx_hata * K_p_aci
                ry_adim = ry_hata * K_p_aci
                
                if err_pose == 0:
                    hedef_poz = anlik_poz.copy()
                    hedef_poz[3] += rx_adim
                    hedef_poz[4] -= ry_adim 
                    
                    self.worker.robot.hareket_et(hedef_poz, vel=12.0, acc=30.0)
                    self.worker.bekle_ve_guncelle(3.0)
                    
                    self.worker.sinyal_log.emit("[Aşama 3] Eğim düzeltildi. Merkezleme kontrolüne dönülüyor.")
                    self.yukaridan_asama = 1
                    
        except InterruptedError as e:
            self.worker.sinyal_log.emit(f"[ACİL] Yukarıdan tarama iptal edildi: {str(e)}")
            self.yukaridan_asama = 1
            if hasattr(self, 'z_esitleme_tur_sayisi'):
                self.z_esitleme_tur_sayisi = 0
            self.worker.islem_modu = None
            return