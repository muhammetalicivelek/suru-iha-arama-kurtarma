# 🚁 Afet Arama-Kurtarma Operasyonları İçin Merkeziyetsiz Sürü İHA Simülasyonu, Uçta Yapay Zekâlı Hedef Tespiti ve Kamera Geometrisiyle Zemin Konumlandırması

**Karadeniz Teknik Üniversitesi — Lisans Bitirme Projesi & TÜBİTAK 2209-A Araştırma Projesi**
* **Proje Ekibi:** Muhammet Ali Civelek, Erkan Sert, Melih Çakmak
* **Akademik Danışman:** Öğr. Gör. / Dr. Bahar Hatipoğlu Yılmaz

---

## 📌 1. Proje Özeti

Afet sonrası arama-kurtarma operasyonlarında tek bir İHA ile geniş alanların taranması batarya ve görüş açısı nedeniyle uzun zaman almakta; birden fazla İHA'dan yer kontrol istasyonuna sürekli ham video aktarılması ise kablosuz ağı tıkamaktadır. Ayrıca literatürdeki pek çok çalışmada kazazede görüldüğünde doğrudan İHA'nın kendi GPS konumu kaydedildiği için metrelerce konum hatası oluşmaktadır.

Bu projede **ROS 2 Jazzy**, **Gazebo Harmonic (250 Hz ODE)** ve **PX4 Autopilot (SITL)** üzerinde çalışan, gerçekçi afet ve doğa koşullarına sahip bütünleşik bir otonom arama-kurtarma sistemi geliştirilmektedir:
1. **Gerçekçi Afet + Kırsal Simülasyon Dünyası ve Otonom Boustrophedon Tarama:** $220 \times 220\text{ m}$ 3B engebeli PBR arazi üzerindeki $80 \times 80\text{ m}$ ($6.400\text{ m}^2$) arama sahası (kentsel deprem enkazı mahallesi, kıvrımlı dere yatağı, ahşap/taş köprü, orman ve kayalıklar), fiziksel rüzgâr/türbülans (`3,5 – 5,0 m/s`) ve $7,5\text{ m}$ güvenli tarama irtifasında `%36` 3B şerit örtüşmesiyle (**10 paralel şerit**) otonom olarak taranır.
2. **Uçta Yapay Zekâ (`YOLOv8m-Pose` İskelet Modeli) + Görevli/Kazazede Ayrımı (`HSV`) + 2 Katmanlı Gölge Engelleyici:** Yere tam dik ($90^\circ$) bakan CMOS gürültülü kameradan alınan görüntüler GPU üzerinde işlenir. Anatomik eklem kontrolü ve çevre-zemin renk/parlaklık kıyasıyla İHA/bina gölgeleri elenir; OpenCV `HSV` kıyafet analizi ile **sabit ve yürüyen mavi üniformalı arama-kurtarma görevlileri** otomatik olarak atlanır.
3. **Ayak Temas Noktası Seçimli 3B Eğim Düzeltmeli Kamera Geometrisi ve WGS84 Konumlandırma:** Yerde yatan kazazedelerde gövde merkezi, **ayakta yürüyen hareketli kazazedelerde** ise doğrudan `Z = 0` zemine basan **ayak bileği noktası** seçilerek İHA'nın `Roll/Pitch/Yaw` açılarıyla düzeltilir ve küresel **WGS84 (Enlem/Boylam)** GPS koordinatına dönüştürülür (`0,34 m` ortalama yatay hata `< 1,0 m`).
4. **Dinamik Mesafe Korumalı 2 Saniye Hover Doğrulaması ve Tekilleştirme Hafızası:** Yeni kazazede algılandığında İHA optimal eğik görüş mesafesinde (`2,15 m`) fren yapar (`VERIFY_HOVER`); yürüyen kazazede İHA'nın dik altındaki kör noktaya yaklaşırsa dinamik olarak geri kayarak görüş açısını korur, 2 saniye boyunca konum ortalaması alır ve tekilleştirme hafızasına kaydederek taramaya kaldığı yerden devam eder.

![Sistem Mimarisi](docs/gorseller/sekil1_sistem_mimarisi.png)

---

## 📂 2. Depo Klasör Yapısı

```text
swarm_ws/
├── README.md                          # Kurulum, çalıştırma ve mimari rehberi (Bu dosya)
├── kurulum.sh                         # Sıfırdan kurulum ve model bağlama otomasyon betiği
├── requirements.txt                   # Python kütüphaneleri (YOLOv8, OpenCV, NumPy 1.26.4)
├── docs/                              # Teknik dokümantasyon, planlama ve mimari görseller
│   ├── TERMINAL_KOMUTLARI.md          # Hızlı terminal çalıştırma özet sayfası
│   ├── KODLAMA_PLANLAMASI_ASAMA_1_2_3.md  # Aşama 1, 2, 3 ve gece modu geliştirme yol haritası
│   └── gorseller/
│       └── sekil1_sistem_mimarisi.png # Sistem mimarisi diyagramı
├── weights/                           # YOLOv8 model ağırlıkları (kurulum.sh ile otomatik indirilir)
│   ├── yolov8m-pose.pt                # GPU iskelet ve ayak temas noktası tespit modeli
│   ├── yolov8m.pt                     # GPU kutu tespit modeli
│   └── yolov8n.pt                     # CPU yedek hafif tespit modeli
├── belgeler/                          # Resmi akademik raporlar (Yerel, Git deposuna dahil edilmez)
│   ├── KTU_Muhendislik_Tasarimi_Tez/  # KTÜ Mühendislik Tasarımı Tezi (.docx, .pdf, şekiller, betikler)
│   └── TUBITAK_2209A/                 # TÜBİTAK 2209-A başvuru formu ve görselleri
└── src/
    ├── worlds/
    │   ├── search_rescue.sdf          # 80x80 m saha (220x220 m arazi), 5 kazazede (3 sabit + 2 yürüyen), 3 görevli
    │   └── generate_world_assets.py   # 3B PBR arazi, dere, köprü, enkaz ve animasyonlu insan üretim betiği
    ├── models/
    │   ├── x500/model.sdf             # 90° dikey kamera (CMOS gürültülü) + fiziksel rüzgâr aktif x500 İHA modeli
    │   ├── disaster_terrain/          # 220x220 m 3B engebeli PBR arazi, şehir cadde ağı ve kıvrımlı dere yatağı
    │   ├── animated_humans/           # Fotogerçekçi yürüyen kazazedeler ve mavi üniformalı görevli modelleri
    │   ├── wooden_bridge/             # Dere üzerinde 3B ahşap ve taş kırsal köprü modeli
    │   ├── command_tent/              # AFAD / Kurtarma komuta üssü çadırı
    │   ├── collapsed_police_station_pbr/ # PBR uyumlu yıkılmış kamu binası / karakol enkazı
    │   ├── rescue_ambulance/ & rescue_fire_truck/ # Kurtarma ambulansı ve itfaiye araçları
    │   ├── rubble_cluster/, rural_cabin_ruin/, rural_stone_ruin/, bush_cluster/
    │   └── rescue_worker_blue/        # Sabit mavi üniformalı arama-kurtarma görevlisi modeli
    └── yolo_detector/                 # Ana ROS 2 Python paketi
        ├── launch/
        │   └── asama1_otonom_tarama.launch.py   # Tüm düğümleri ve Gazebo takip kamerasını başlatan launch dosyası
        └── yolo_detector/
            ├── detector_node.py                 # YOLOv8m-Pose + gölge engelleyici + HSV görevli filtresi + Pinhole
            ├── geodetic_converter_node.py       # Pusula rotasyonu + WGS84 GPS + Gazebo eşzamanlı Haversine hesabı
            ├── autonomous_sweeper_node.py       # 80x80m Boustrophedon + dinamik mesafeli 2sn Hover + Hafıza FSM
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
`search_rescue` dünyasını ($80 \times 80\text{ m}$ görev sahası, **3 sabit + 2 yürüyen kazazede**, **1 sabit + 2 yürüyen mavi görevli**, yıkık binalar, araçlar, dere, köprü ve fiziksel rüzgâr) ve dikey kameralı `x500` İHA'yı başlatır:
```bash
cd ~/PX4-Autopilot
PX4_GZ_WORLD=search_rescue make px4_sitl gz_x500
```

> ⚠️ **ÇOK ÖNEMLİ ADIM (Kumandasız Otonom Uçuş İzni — Yalnızca İlk Kurulumda 1 Kez):**
> Gazebo penceresi açılıp bu terminalde `INFO [tone_alarm] notify positive` satırını gördükten sonra, fiziksel kumanda (RC) olmadan otonom `Offboard` uçuşa izin vermek için **aynı terminal ekranına (`pxh>`)** şu komutları **bir kez** yapıştırıp `Enter` tuşuna basın (`param save` sayesinde sonraki uçuşlarda tekrar yazmanıza gerek kalmaz):
> ```text
> param set COM_RCL_EXCEPT 4
> param set NAV_RCL_ACT 0
> param set NAV_DLL_ACT 0
> param save
> ```

---

### 🧠🚁 Terminal 3: Otonom Arama-Kurtarma Sistemini Başlatın (`ros2 launch`)
Kamera görüntü köprüsünü (`image_bridge`), `YOLOv8m-Pose + HSV` algılama düğümünü, `WGS84` geodezik dönüştürücüyü ve otonom `Boustrophedon` tarama düğümünü **tek komutla** başlatır:
```bash
cd ~/swarm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch yolo_detector asama1_otonom_tarama.launch.py
```

*(İsteğe bağlı hız/irtifa parametresi değiştirmek isterseniz: `ros2 launch yolo_detector asama1_otonom_tarama.launch.py cruise_speed_mps:=3.5 altitude_m:=7.5`)*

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

1. **Isınma ve Kalkış (`WARMUP` $\rightarrow$ `TAKEOFF`):** İHA 1,5 saniye boyunca `20 Hz` hız akışı göndererek otopilotu `Offboard` moda alır, motorları `Arm` eder ve engellerin üzerindeki güvenli $7,5\text{ m}$ tarama irtifasına yükselir (Gazebo ekranı otomatik olarak İHA'yı takip etmeye başlar).
2. **Zikzak Tarama (`SWEEP`):** $80 \times 80\text{ m}$ alanı `8,06 m` aralıklı (`%36` 3B örtüşmeli) **10 paralel şerit** boyunca fiziksel rüzgâr ve türbülansa karşı $3,5\text{ m/s}$ hızla taramaya başlar.
3. **Sabit ve Yürüyen Mavi Görevlilerin Atlanması:**
   * Enkaz koridorunda ve dere kıyısında **yürüyerek arama yapan 2 mavi görevli** ile kavşakta **eğilmiş 1 sabit mavi görevli**, `HSV` filtresiyle tanınıp **`[GÖZCÜ] Mavi üniformalı Kurtarma Görevlisi görüldü -> Yaralı değil, atlandı`** bilgisiyle **hiç duraksamadan** geçilir.
4. **5 Kazazedenin (3 Sabit + 2 Yürüyen Hareketli) Doğrulanması:**
   * Yıkık binalar, taş duvar, ahşap köprü ve orman açıklıklarındaki **3 sabit yaralı** ile **2 yürüyen kazazede** görüldüğünde İHA dinamik görüş mesafesinde (`2,15 m`) fren yapar (`VERIFY_HOVER`), 2 saniye boyunca konum ortalaması alır ve **`[DOĞRULANDI] KAZAZEDE KAYDEDİLDİ`** çıktısıyla WGS84 koordinatını ve yatay hatasını (`0,34 m` ortalama hata) ekrana basar; ardından kaldığı şeritten uçuşuna devam eder.
5. **Görev Sonu Karnesi ve Eve Dönüş (`RETURN_HOME` $\rightarrow$ `AUTO LAND`):**
   * 10. şerit bittiğinde terminalde gerçek simülasyon görev süresi (**$T_1$**), şerit takip sapması (`RMSE`), bulunan 5 kazazedenin `[Sabit]` / `[Hareketli]` etiketli `WGS84` koordinatları ve ortalama konumlandırma hatası tablosu yazdırılır; İHA `(0, 0)` komuta üssüne dönüp otomatik iniş yapar.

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
