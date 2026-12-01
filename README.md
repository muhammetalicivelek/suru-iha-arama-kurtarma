# 🚁 Afet Arama-Kurtarma Operasyonları İçin Merkeziyetsiz Sürü İHA Simülasyonu, Uçta Yapay Zekâlı Hedef Tespiti ve Kamera Geometrisiyle Zemin Konumlandırması

**Karadeniz Teknik Üniversitesi — Lisans Bitirme Projesi & TÜBİTAK 2209-A Araştırma Projesi**
* **Proje Ekibi:** Muhammet Ali Civelek, Erkan Sert, Melih Çakmak
* **Akademik Danışman:** Öğr. Gör. / Dr. Bahar Hatipoğlu Yılmaz

---

## 📌 1. Proje Özeti

Afet sonrası arama-kurtarma operasyonlarında tek bir İHA ile geniş alanların taranması batarya ve görüş açısı nedeniyle uzun zaman almakta; birden fazla İHA'dan yer kontrol istasyonuna sürekli ham video aktarılması ise kablosuz ağı tıkamaktadır. Ayrıca literatürdeki pek çok çalışmada kazazede görüldüğünde doğrudan İHA'nın kendi GPS konumu kaydedildiği için metrelerce konum hatası oluşmaktadır.

Bu projede **ROS 2 Jazzy**, **Gazebo Harmonic (250 Hz ODE)** ve **PX4 Autopilot (SITL)** üzerinde çalışan bütünleşik bir otonom arama-kurtarma sistemi geliştirilmektedir:
1. **Otonom Boustrophedon (Zikzak) Alan Tarama:** $60 \times 60\text{ m}$ ($3.600\text{ m}^2$) arama sahası, kamera görüş açısına ($\text{HFOV} = 80^\circ$) ve $\%20$ güvenlik örtüşmesine göre paralel şeritlere ayrılarak `20 Hz` `PX4 Offboard` hız komutları ve rüzgâr sapması düzeltmesiyle taranır.
2. **Uçta Yapay Zekâ (YOLOv8n) + Görevli/Kazazede Ayrımı (HSV):** Yere tam dik ($90^\circ$) bakan kameradan alınan görüntüler sıfır kopyalama (`zero-copy`) yaklaşımıyla araç üzerinde işlenir. OpenCV `HSV` kıyafet analizi ile **mavi üniformalı arama-kurtarma personeli** otomatik olarak atlanır; yalnızca **gerçek kazazedeler** için konum hesaplanır.
3. **İğne Deliği Kamera Geometrisi + 3B Eğim Düzeltmesi ve WGS84 Küresel Konumlandırma:** Kazazedenin piksel koordinatı, İHA'nın anlık irtifası ve `Roll/Pitch/Yaw` yönelim açılarıyla zemine izdüşürülerek küresel **WGS84 (Enlem/Boylam)** GPS koordinatına dönüştürülür (`< 1.0 m` yatay hata).
4. **2 Saniye Durağan Hover Doğrulaması ve Tekilleştirme Hafızası:** Yeni kazazede algılandığında İHA anında fren yapıp hedefin üzerinde sabitlenir (`VERIFY_HOVER`), 2 saniye boyunca sıfır hızda konum ortalaması alarak hatayı minimize eder ve konumu hafızaya kaydederek aynı kazazedeyi tekrar kaydetmeden taramaya kaldığı yerden devam eder.

![Sistem Mimarisi](sekil1_sistem_mimarisi.png)

---

## 📂 2. Depo Klasör Yapısı

```text
swarm_ws/
├── README.md                          # Kurulum, çalıştırma ve mimari rehberi (Bu dosya)
├── kurulum.sh                         # Sıfırdan kurulum ve model bağlama otomasyon betiği
├── requirements.txt                   # Python kütüphaneleri (YOLOv8, OpenCV, NumPy 1.26.4)
├── TERMINAL_KOMUTLARI.md              # Hızlı terminal çalıştırma özet sayfası
├── KODLAMA_PLANLAMASI_ASAMA_1_2_3.md  # Aşama 1, 2 ve 3 geliştirme yol haritası
└── src/
    ├── worlds/
    │   └── search_rescue.sdf          # 60x60 m afet sahası, 2 kazazede ve 1 mavi görevli dünyası
    ├── models/
    │   ├── x500/model.sdf             # Alt gövdesinde 90° dikey kamera entegreli x500 İHA modeli
    │   └── rescue_worker_blue/        # Mavi üniformalı arama-kurtarma görevlisi Gazebo modeli
    └── yolo_detector/                 # Ana ROS 2 Python paketi
        ├── launch/
        │   └── asama1_otonom_tarama.launch.py   # Tüm düğümleri tek komutla başlatan launch dosyası
        └── yolo_detector/
            ├── detector_node.py                 # YOLOv8n + HSV görevli filtresi + Pinhole izdüşüm
            ├── geodetic_converter_node.py       # Pusula rotasyonu + WGS84 GPS + Haversine hata hesabı
            ├── autonomous_sweeper_node.py       # Otonom Boustrophedon tarama + 2sn Hover + Hafıza FSM
            └── teleop_drone.py                  # Manuel testler için klavye hız kontrol düğümü
```

---

## 💻 3. Sistem Gereksinimleri

Projeyi kendi bilgisayarınızda sorunsuz çalıştırmak için aşağıdaki ortam gereklidir:
* **İşletim Sistemi:** Ubuntu 24.04 LTS (Noble Numbat) — *64-bit*
* **Bellek / Donanım:** En az 16 GB RAM önerilir (Harici NVIDIA GPU varsa CUDA ile daha yüksek FPS alınır; CPU üzerinde de çalışmaktadır).
* **Temel Altyapı *(Otomatik kurulum betiği sizin yerinize kurabilir)*:**
  * **ROS 2 Jazzy Jalisco** (`ros-jazzy-desktop` + `ros-jazzy-ros-gz-*`)
  * **Gazebo Harmonic** (`gz-sim8`)
  * **PX4-Autopilot** (`main` dalı, SITL simülasyon ortamı)
  * **Micro-XRCE-DDS-Agent** (`v2.4.2`, PX4 $\leftrightarrow$ ROS 2 DDS köprüsü)
  * **Python 3.12** (`ultralytics`, `opencv-python`, `numpy==1.26.4`)

---

## 🛠️ 4. Kurulum Rehberi (Adım Adım)

Projeyi bilgisayarınıza ilk kez kuruyorsanız **Seçenek A (Otomatik Kurulum)** ile tek komutla kurabilir veya **Seçenek B (Manuel Kurulum)** adımlarını sırasıyla uygulayabilirsiniz.

### Seçenek A: Tek Komutla Otomatik Kurulum *(Önerilen)*

**1. Depoyu `~/swarm_ws` klasörüne klonlayın:**
```bash
git clone https://github.com/muhammetalicivelek/suru-iha-arama-kurtarma.git ~/swarm_ws
cd ~/swarm_ws
chmod +x kurulum.sh
```

**2. Bilgisayarınızda ROS 2 Jazzy ve PX4 henüz KURULU DEĞİLSE (Sıfırdan Tam Kurulum):**
```bash
./kurulum.sh --tam
```
*(Bu komut; ROS 2 Jazzy, `ros_gz` köprüleri, `Micro-XRCE-DDS-Agent`, `~/PX4-Autopilot`, Gazebo Harmonic, Python AI paketleri ve `px4_msgs` kurulumlarının tamamını yapar, özel kamera ve saha modellerimizi PX4'e bağlar ve projeyi derler.)*

**3. Bilgisayarınızda ROS 2 Jazzy ve `~/PX4-Autopilot` ZATEN KURULUYSA (Hızlı Kurulum):**
```bash
./kurulum.sh
```
*(Bu komut; yalnızca Python paketlerini ve `px4_msgs` paketini tamamlar, `x500` dikey kamera modelini, mavi görevli modelini ve `search_rescue.sdf` dünyasını `~/PX4-Autopilot` içine bağlar ve `colcon build` ile derler.)*

> **Not:** Eğer `PX4-Autopilot` klasörünüz `~/PX4-Autopilot` dışında başka bir dizindeyse komutu şu şekilde çalıştırın:
> `PX4_DIR=/kendi/yolunuz/PX4-Autopilot ./kurulum.sh`

---

### Seçenek B: Adım Adım Manuel Kurulum *(Her Adımı Elle Kurmak İsteyenler İçin)*

<details>
<summary><b>Manuel kurulum komutlarını görmek için tıklayın</b></summary>

#### 1. ROS 2 Jazzy ve Gazebo Köprü Paketlerinin Kurulumu
*(ROS 2 Jazzy kuruluysa yalnızca `ros-jazzy-ros-gz*` satırını çalıştırın)*
```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-image ros-jazzy-ros-gz-sim ros-jazzy-rqt-image-view \
    python3-colcon-common-extensions python3-pip git cmake build-essential
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source /opt/ros/jazzy/setup.bash
```

#### 2. Micro-XRCE-DDS-Agent Kurulumu (PX4 <-> ROS 2 Köprüsü)
```bash
cd ~
git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```

#### 3. PX4-Autopilot ve Gazebo Harmonic Kurulumu
```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
```
*(Not: PX4 kurulum betiği bittiğinde kullanıcı gruplarının güncellenmesi için bilgisayarı bir kez yeniden başlatmanız önerilir.)*

#### 4. Bu Projenin Klonlanması, Python Paketleri ve Model Bağlantıları
```bash
git clone https://github.com/muhammetalicivelek/suru-iha-arama-kurtarma.git ~/swarm_ws
cd ~/swarm_ws

# Python paketleri (ROS 2 Jazzy ile uyumluluk için numpy==1.26.4 şarttır!)
pip3 install --user --break-system-packages -r requirements.txt
pip3 install --user --break-system-packages "numpy==1.26.4"

# PX4 ROS 2 mesaj tanımlarını indir
git clone https://github.com/PX4/px4_msgs.git ~/swarm_ws/src/px4_msgs

# Özel dünya, mavi görevli ve dikey kameralı x500 modelini PX4 içerisine bağla
ln -sfn ~/swarm_ws/src/worlds/search_rescue.sdf ~/PX4-Autopilot/Tools/simulation/gz/worlds/search_rescue.sdf
ln -sfn ~/swarm_ws/src/models/rescue_worker_blue ~/PX4-Autopilot/Tools/simulation/gz/models/rescue_worker_blue
cp ~/swarm_ws/src/models/x500/model.sdf ~/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf

# Çalışma alanını derle
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```
</details>

---

## 🚀 5. Simülasyonu Çalıştırma Yol Haritası (Adım Adım Terminal Rehberi)

Kurulum tamamlandıktan sonra projeyi ayağa kaldırmak için **3 ayrı terminal sekmesi/penceresi** (canlı kamera görüntüsünü de izlemek için **4. terminal**) açın ve sırasıyla şu komutları çalıştırın:

### 🧹 Adım 0: Temizlik *(Önceki bir çalıştırmadan açık kalan süreç varsa)*
```bash
killall -9 gz gz-sim-gui px4 ruby MicroXRCEAgent 2>/dev/null
```

---

### 🖥️ Terminal 1: Micro-XRCE-DDS Haberleşme Ajanını Başlatın
PX4 otopilotunun uçuş verilerini (`uORB`) ROS 2 `DDS` ağına taşıyan köprüyü başlatır *(Açık kalmalıdır)*:
```bash
MicroXRCEAgent udp4 -p 8888
```

---

### 🌍 Terminal 2: Gazebo Harmonic Afet Sahasını ve PX4 Otopilotunu Başlatın
`search_rescue` dünyasını ($60 \times 60\text{ m}$ saha, 2 kazazede, 1 mavi görevli) ve dikey kameralı `x500` İHA'yı başlatır *(İlk derleme bilgisayar hızına göre 1–3 dakika sürebilir)*:
```bash
cd ~/PX4-Autopilot
PX4_GZ_WORLD=search_rescue make px4_sitl gz_x500
```

> ⚠️ **ÇOK ÖNEMLİ ADIM (Kumandasız Otonom Uçuş İzni):**
> Gazebo penceresi açılıp bu terminalde `INFO [tone_alarm] notify positive` satırını gördükten sonra, fiziksel kumanda (RC) olmadan otonom `Offboard` uçuşa izin vermek için **aynı terminal ekranına (`pxh>`)** şu 3 komutu kopyalayıp yapıştırın ve `Enter` tuşuna basın:
> ```text
> param set COM_RCL_EXCEPT 4
> param set NAV_RCL_ACT 0
> param set NAV_DLL_ACT 0
> ```

---

### 🧠🚁 Terminal 3: Otonom Arama-Kurtarma Sistemini Başlatın (`ros2 launch`)
Kamera görüntü köprüsünü (`image_bridge`), `YOLOv8n + HSV` algılama düğümünü, `WGS84` geodezik dönüştürücüyü ve otonom `Boustrophedon` tarama düğümünü **tek komutla** başlatır:
```bash
cd ~/swarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch yolo_detector asama1_otonom_tarama.launch.py
```

*(İsteğe bağlı hız/irtifa parametresi değiştirmek isterseniz: `ros2 launch yolo_detector asama1_otonom_tarama.launch.py cruise_speed_mps:=3.5 altitude_m:=5.0`)*

---

### 👁️ Terminal 4 *(İsteğe Bağlı)*: İHA Kamerasını ve Yapay Zekâ Kutularını Canlı İzleyin
İHA'nın alt kamerasından gördüğü görüntüyü, `FPS` değerini, kırmızı **`KAZAZEDE`** ve mavi **`GOREVLI PERSONEL [Atlandi]`** kutularını canlı izlemek için:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view /yolo/image_annotated
```
*(Pencere açıldığında üstteki kutucuktan `/yolo/image_annotated` seçili olduğundan emin olun.)*

---

## 📊 6. Çalıştırdığınızda Ekranda Neler Göreceksiniz? (Beklenen Akış)

1. **Isınma ve Kalkış (`WARMUP` $\rightarrow$ `TAKEOFF`):** İHA 1,5 saniye boyunca `20 Hz` hız akışı göndererek otopilotu `Offboard` moda alır, motorları `Arm` eder ve kalkış noktasından $5,0\text{ m}$ irtifaya yükselir.
2. **Zikzak Tarama (`SWEEP`):** $60 \times 60\text{ m}$ alanı `6,71 m` aralıklı **9 paralel şerit (18 köşe noktası)** boyunca $3,5\text{ m/s}$ hızla taramaya başlar.
3. **2. Şerit (`Doğu ≈ 10,1 m`) — `kazazede_1` Tespiti:**
   * Kamerada 1. kazazede kırmızı kutuyla yakalanır.
   * İHA anında fren yapar (`VERIFY_HOVER`), hedefin üzerinde sabitlenir, 2 saniye boyunca durağan ölçüm ortalaması alır ve **`[DOGRULANDI] KAZAZEDE #1 KAYIT ALTINA ALINDI`** çıktısıyla WGS84 koordinatını ve yatay hatayı (`< 1,0 m`) ekrana basar; ardından taramaya kaldığı yerden devam eder.
4. **4. Şerit (`Doğu ≈ 23,5 m`) — `kurtarma_gorevlisi` Ayrımı:**
   * Kamerada mavi üniformalı personel görülür; `HSV` filtresi mavi üniformayı tanıyıp **`GOREVLI PERSONEL [Atlandi]`** etiketi basar ve **İHA hiç duraksamadan** yoluna devam eder.
5. **7. Şerit (`Doğu ≈ 43,6 m`) — `kazazede_2` Tespiti:**
   * 2. kazazede yakalanır, 2 saniye sabit hover doğrulaması yapılır ve **`KAZAZEDE #2`** olarak kaydedilir.
6. **Görev Sonu Özeti ve Eve Dönüş (`RETURN_HOME` $\rightarrow$ `AUTO LAND`):**
   * 9. şerit bittiğinde terminalde toplam görev süresi (**$T_1$**), yörünge izleme hatası (`RMSE`), bulunan tüm kazazedelerin `WGS84` koordinatları ve ortalama yatay konumlandırma hatası tablosu yazdırılır; İHA `(0, 0)` noktasına dönüp otomatik iniş yapar.

---

## 🎮 Ek: Manuel Klavye Kontrolü ile Test Etmek İsterseniz (`teleop`)

Otonom tarayıcı (`sweeper`) yerine İHA'yı klavyeden kendiniz uçurarak algılama sistemini test etmek isterseniz, Terminal 3'te launch dosyası yerine şu düğümleri ayrı sekmelerde açabilirsiniz:
```bash
# Sekme A: Kamera köprüsü ve algılama
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_image image_bridge /drone/camera/image_raw

# Sekme B: YOLOv8 + Konumlandırma
cd ~/swarm_ws && source install/setup.bash
ros2 run yolo_detector detector

# Sekme C: Klavye Sürüşü (R: Otomatik Kalkış | W/A/S/D: Yön | E/Q: İrtifa | Boşluk: Fren)
cd ~/swarm_ws && source install/setup.bash
ros2 run yolo_detector teleop
```

---

## 🩺 7. Sık Karşılaşılan Sorunlar ve Çözümleri

| Sorun / Hata | Nedeni ve Kesin Çözümü |
| :--- | :--- |
| **`AttributeError: _ARRAY_API not found` veya `numpy` hatası** | `ultralytics` kurulumu `NumPy 2.x` yüklemiştir; ROS 2 Jazzy `NumPy 1.x` bekler. Çözüm: `pip3 install --user --break-system-packages "numpy==1.26.4"` |
| **İHA yerden kalkmıyor veya 3 sn sonra motor kapatıyor** | Terminal 2'deki `pxh>` ekranına `param set COM_RCL_EXCEPT 4`, `param set NAV_RCL_ACT 0`, `param set NAV_DLL_ACT 0` komutlarının girildiğinden ve Terminal 1'de `MicroXRCEAgent` çalıştığından emin olun. |
| **`rqt_image_view` ekranı boş / görüntü gelmiyor** | `~/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf` dosyası dikey kameralı sürümle güncellenmemiştir. Çözüm: `./kurulum.sh` betiğini tekrar çalıştırıp Gazebo'yu yeniden başlatın. |
| **Gazebo açılırken siyah ekranda uzun süre bekliyor** | İlk çalıştırmada Gazebo Fuel sunucusundan `Rescue Randy` modelini indiriyordur (1–2 dk bekleyin) veya açık kalmış eski Gazebo süreci vardır (`killall -9 gz gz-sim-gui px4 ruby`). |
| **Gazebo ekranında `Boşluk (Space)` tuşuna basınca İHA dondu** | Gazebo penceresi seçiliyken `Space` tuşuna basmak fizik motorunu duraklatır (`Pause`). Gazebo sol alt köşedeki **Play (`▶`)** butonuna tıklayın. |
