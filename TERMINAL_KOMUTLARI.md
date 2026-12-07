# Sürü İHA Arama-Kurtarma Simülasyonu — Terminal Çalıştırma Rehberi (Aşama 1 Güncel)

## 🧹 Ön Hazırlık (Eğer Önceki Simülasyon Açık Kaldıysa)
Açık kalan eski Gazebo veya PX4 süreçlerini temizlemek için:
```bash
killall -9 gz gz-sim-gui px4 ruby MicroXRCEAgent 2>/dev/null
```

---

## 🚀 HIZLI BAŞLATMA (Aşama 1: Tek İHA Otonom Zikzak Tarama — Yalnızca 3 Terminal!)

### 🖥️ Terminal 1: Micro-XRCE-DDS Köprüsü (PX4 <-> ROS 2 İletişimi)
```bash
MicroXRCEAgent udp4 -p 8888
```

### 🌍 Terminal 2: PX4 SITL ve Gazebo Harmonic (`search_rescue` Karma Afet + Kırsal Sahası)
`80x80 m` (`220x220 m` arazi) gerçekçi afet/kırsal sahasını, **5 kazazede (3 sabit + 2 yürüyen)**, **3 mavi üniformalı kurtarma görevlisi (1 sabit + 2 yürüyen)**, fiziksel rüzgâr/türbülans ortamını ve dikey kameralı `x500` İHA'yı başlatır:
```bash
cd ~/PX4-Autopilot
PX4_GZ_WORLD=search_rescue make px4_sitl gz_x500
```
> **Önemli Not (Kumandasız Otonom Offboard İzni — Yalnızca İlk Kurulumda 1 Kez):**
> Gazebo açılıp PX4 konsolunda `INFO [tone_alarm] notify positive` yazısını gördükten sonra aynı terminaldeki (`pxh>`) satırına şu komutları bir kez yapıştırıp `Enter`a basın (`param save` sayesinde kalıcı kaydedilir):
> ```text
> param set COM_RCL_EXCEPT 4
> param set NAV_RCL_ACT 0
> param set NAV_DLL_ACT 0
> param save
> ```

### 🧠🚁 Terminal 3: Otonom Boustrophedon Tarama + YOLOv8 + WGS84 (Tek Komutla Launch)
Kamera köprüsünü (`image_bridge`), `detector` (YOLOv8n + HSV Görevli/Kazazede ayrımı), `geodetic_converter` (WGS84 + Haversine) ve `sweeper` (Otonom Boustrophedon + 2 sn Hover doğrulama + 3 m tekilleştirme hafızası) düğümlerinin tamamını tek seferde başlatır:
```bash
cd ~/swarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch yolo_detector asama1_otonom_tarama.launch.py
```

### 👁️ (İsteğe Bağlı) Terminal 4: Canlı Kamera Görüntüsünü İzleme (`rqt_image_view`)
Kırmızı kutulu **`KAZAZEDE`** ve mavi kutulu **`GOREVLI PERSONEL [Atlandi]`** etiketlerini canlı izlemek için:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view /yolo/image_annotated
```

---

## 🛠️ Düğümleri Tek Tek (Ayrı Terminallerde) Çalıştırmak İsterseniz

1. **Kamera Görüntü Köprüsü:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 run ros_gz_image image_bridge /drone/camera/image_raw
   ```
2. **YOLOv8n + HSV Ayrımı Düğümü:**
   ```bash
   cd ~/swarm_ws && source install/setup.bash
   ros2 run yolo_detector detector
   ```
3. **Geodezik WGS84 Dönüştürücü Düğümü:**
   ```bash
   cd ~/swarm_ws && source install/setup.bash
   ros2 run yolo_detector geodetic_converter
   ```
4. **Otonom Boustrophedon Tarama Düğümü:**
   ```bash
   cd ~/swarm_ws && source install/setup.bash
   ros2 run yolo_detector sweeper
   ```
5. **(Alternatif) Manuel Klavye Kontrolü:**
   ```bash
   cd ~/swarm_ws && source install/setup.bash
   ros2 run yolo_detector teleop
   ```
