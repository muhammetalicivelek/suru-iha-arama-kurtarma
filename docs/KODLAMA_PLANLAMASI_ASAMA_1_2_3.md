# Sürü İHA Arama-Kurtarma Projesi — Güncel Kodlama ve Uygulama Planlaması

**Son Güncelleme:** 7 Aralık 2026  
**Durum:** TÜBİTAK 2209-A başvurusu, **Aşama 1** ve **Aşama 1.5 (80x80 m Ultra-Gerçekçi Karma Afet/Dere/Kırsal Dünya, Hareketli Yürüyen İnsanlar, YOLOv8m-Pose Ayak Temas Konumlandırması ve Saha Fiziği)** tamamlanıp uçuş testleriyle doğrulandı (**5/5 Kazazede, 0,34 m ortalama konum hatası**). Sıradaki aşama **Aşama 2 (Çift İHA Sürü Mimarisi)**.

---

## 1. Genel Öncelik Sıralaması

1. **[TAMAMLANDI] Hedef 1 (Ön Çalışma / Fizibilite):**
   - `detector_node.py` (YOLOv8n insan tespiti + Pinhole gövde sapması yayını `/search_rescue/target_body_offset`)
   - `geodetic_converter_node.py` (2B Pusula/Yaw rotasyonu + WGS84 GPS dönüşümü `/search_rescue/target_gps` + Haversine doğrulaması)
   - `teleop_drone.py` (`R` tuşu ile otonom kalkış ve 20 Hz `TrajectorySetpoint` hız kontrolü; $4,60\text{ m}$ irtifada $0,28\text{ m}$ yatay konumlandırma hatası doğrulandı).

2. **[TAMAMLANDI] AŞAMA 1 — Hedef 3:**
   - Tek İHA ($N = 1$) ile **Otonom Boustrophedon (Zikzak) Alan Tarama**, **Görevli/Kazazede Ayırt Etme (HSV Kıyafet Rengi Analizi + Kenar Koruması)**, **Çoklu Kazazede Hafızası ($4,0\text{ m}$ Tekilleştirme)** ve **2 Saniye Durağan Hover Konum Doğrulama** (`autonomous_sweeper_node.py`).

2.5. **[TAMAMLANDI — 5/5 KAZAZEDE, 0,34 m ORTALAMA HATA DOĞRULANDI] AŞAMA 1.5 — Genişletilmiş (80x80 m) Ultra-Gerçekçi Afet/Kırsal Dünya, Hareketli İnsanlar, YOLOv8-Pose Ayak Temas Konumlandırması ve Saha Fiziği:**
   - **Görsel Sahne (`220 x 220 m` Arazi, `80 x 80 m` Görev Alanı):** `2048 x 2048` PBR dokulu 3B engebeli arazi (`disaster_terrain`), `(0, 0)` AFAD Komuta Üssü (`command_tent`, `rescue_ambulance`, `rescue_fire_truck`, `H1/H2` kalkış pistleri), Batı yakasında (`Doğu 0–38 m`) **Kentsel Deprem Mahallesi** (şehir cadde ağı, `collapsed_police_station_pbr`, `Collapsed House`, 3B `rubble_cluster` molozlar, eğilmiş/devrilmiş `Lamp Post` sokak lambaları, `SUV`, `Pickup`, `civilian_hatchback`, `street_dumpster`, dubalar ve bariyerler) ve Doğu yakasında (`Doğu 38–80 m`) **Dere, Köprü ve Kırsal/Ormanlık Arazi** (parlak yansımalı kıvrımlı dere yatağı, `wooden_bridge` 3B ahşap/taş köprü, `rural_cabin_ruin` dağ kulübesi kalıntısı, `rural_stone_ruin` taş duvarlar, `bush_cluster` çalılıklar, `Pine Tree`, `Oak Tree` ve `Falling Rock 1/2` kayalıklar).
   - **Sabit + Hareketli (Yürüyen `<actor>`) İnsan Senaryosu (8 Kişi) & `YOLOv8m-Pose` Ayak Temas Geometrisi:** **3 ağır yaralı sabit kazazede** + **2 yürüyerek yardım arayan fotogerçekçi hareketli kazazede** (`FemaleVisitorWalk`, `CasualtyOrangeWalk`) + **1 sabit mavi görevli** + **2 yürüyerek devriye/arama yapan mavi üniformalı görevli** (`WorkerBlueWalk`). GPU aktifken `YOLOv8m-Pose` iskelet modeli kullanılarak: (1) eklem doğrulaması + çevre zemin renk/parlaklık kıyasıyla İHA/bina gölgeleri elenir, (2) ayakta yürüyen kazazedelerde göğüs merkezi yerine doğrudan `Z = 0` zemine basan **ayak bileği noktası** izdüşürülerek boy/perspektif hatası giderilir.
   - **Fizik, Rota ve Duruş Şartları:** İHA gövdesinde aktif fiziksel rüzgâr (`<enable_wind>true</enable_wind>`, `3,5 m/s` temel rüzgâr + `~5,0 m/s` darbe/türbülans), **`7,5 m` güvenli tarama irtifası**, 3B insan yüksekliği ve rüzgâr yatış payını kapatan **`%36` şerit örtüşmesi (`10` simetrik şerit)** ve yürüyen kazazedelerin `90°` tepe kör noktasına girmesini önleyen **`1,85 m` dinamik görüş mesafesi koruma (kameraman refleksi)**.

3. **[SIRADAKİ ÖNCELİK – AŞAMA 2] Hedef 4:**
   - Çift İHA'lı Sürü Mimarisi (`/drone1` ve `/drone2` isim alanı izolasyonu, $80 \times 80\text{ m}$ alanın iki eşit $40 \times 80\text{ m}$ sektöre [Kentsel Deprem Sektörü ve Kırsal Dere/Orman Sektörü] bölünmesi, paralel zikzak tarama ve $T_1$ ile $T_2$ tarama sürelerinin karşılaştırılması).

4. **[AŞAMA 3] Hedef 2 & Hedef 5:**
   - Yer Kontrol İstasyonu (YKİ) Harita ve Operatör Arayüzü (`gcs_gui_node.py`), Termal Kamera Ekran Modu entegrasyonu ve Ağ Bant Genişliği Ölçüm Betiği (`Senaryo A` vs `Senaryo B`).

5. **[AŞAMA 4 – İLERİ OPERASYON SENARYOSU] Gece Arama-Kurtarma Modu:**
   - Gece afet sahası (`22:30` ay ışığı + sokak aydınlatması) + **İHA Altı LED Arama Projektörü (`Spot Light`)** + **Termal Kamera (`37°C` ısı tespiti)** işbirliğiyle zifiri karanlıkta canlı insan yakalama ve projektör ışığında görevli/kazazede renk ayrımı testi.

---

## 2. Aşama 1 Detaylı Uygulama Planı (Tek İHA Otonom Tarama ve Çoklu/Seçici Hedef Tespiti)

### Adım 1.1: Gazebo Sahasını Çoklu İnsan ve Görevli İçin Hazırlama (`search_rescue.sdf`)
- Tarama sahasına toplam **3 insan modeli** yerleştirilecek:
  1. **`kazazede_1`:** 1. yaralı sivil (mevcut `Rescue Randy` modeli, örn. `X=12, Y=8` konumunda).
  2. **`kurtarma_gorevlisi`:** Mavi üniformalı arama-kurtarma personeli (mevcut modelin dokusu parlak mavi üniformaya dönüştürülerek oluşturulacak yerel model, örn. `X=20, Y=16` konumunda).
  3. **`kazazede_2`:** 2. yaralı sivil (mevcut `Rescue Randy` modeli, örn. `X=28, Y=24` konumunda).

### Adım 1.2: Uçta Yapay Zeka Düğümüne "Görevli vs. Kazazede" Ayrımı Ekleme (`detector_node.py`)
- YOLOv8 kamerada `person` sınıfı tespit ettiğinde, sınırlayıcı kutu (`crop = frame[y1:y2, x1:x2]`) OpenCV `HSV` renk uzayına çevrilerek kıyafet rengi analiz edilecek:
  - **Durum 1 — Arama-Kurtarma Görevlisi (Mavi Üniforma Oranı Yüksek):**
    - Kamera görüntüsünde **MAVİ KUTU** çizilecek ve **`GOREVLI PERSONEL (Atlandi)`** yazılacak.
    - Hedef koordinatı yayınlanmayacak; İHA duraksamadan zikzak rotasına devam edecek.
  - **Durum 2 — Kazazede (Sivil/Yaralı Model):**
    - Kamera görüntüsünde **KIRMIZI KUTU** çizilecek ve **`KAZAZEDE TESPIT EDILDI`** yazılacak.
    - İğne deliği kamera modeliyle hesaplanan `(d_ileri, d_sag)` sapması `/search_rescue/target_body_offset` topiğinden yayınlanacak.

### Adım 1.3: Geodezik Dönüştürücü (`geodetic_converter_node.py`)
- Gelen gövde sapmasını pusula açısı (`yaw`) ile Kuzey-Doğu `(X, Y)` metre koordinatına ve küresel `(Enlem, Boylam)` WGS84 koordinatına çevirip otonom uçuş düğümüne iletecek.

### Adım 1.4: Otonom Zikzak Tarama ve Doğrulama Düğümü (`autonomous_sweeper_node.py`)
- **Durum Makinesi (State Machine) Adımları:**
  1. **`TAKEOFF` (Otonom Kalkış):** `Offboard` moda geçiş, motorları `Arm` etme ve tarama irtifasına ($h = 5,0\text{ m}$) yükselme.
  2. **`SWEEP` (Boustrophedon Zikzak Tarama):** Kamera görüş açısına ($\text{HFOV} = 80^\circ$) ve $\%20$ şerit örtüşmesine göre üretilen paralel köşe noktalarını (`Waypoint 1 -> Waypoint 2 -> ...`) sabit hız vektörüyle sırayla takip etme.
  3. **`VERIFY_HOVER` (2 Saniye Bekleme ve Çoklu Kazazede Hafızası / 3 Metre Kuralı):**
     - Kamera bir **Kazazede** bildirdiğinde, İHA hafızasındaki `bulunan_kazazedeler` listesini kontrol eder:
       $$d = \sqrt{(\hat{X} - X_{\text{kayıtlı}})^2 + (\hat{Y} - Y_{\text{kayıtlı}})^2}$$
     - **Eğer $d < 3,0\text{ m}$ ise:** Bu kişi az önce kaydedilen kazazedenin devam eden görüntüsüdür; İHA tekrar durmaz ve yoluna devam eder (sonsuz döngü ve mükerrer kayıt engellenir).
     - **Eğer $d \ge 3,0\text{ m}$ ise (Yeni Kazazede):**
       - İHA anında fren yapar ve **2 saniye boyunca havada sabit bekler (`Hover`)**.
       - Bu 2 saniye boyunca gelen konum ölçümlerinin ortalamasını alarak hatayı minimize eder.
       - Kazazedeyi **`bulunan_kazazedeler`** listesine (`Kazazede #1`, `Kazazede #2`, ...) kaydeder ve terminale/YKİ'ye doğrulanmış WGS84 GPS koordinatını basar.
       - 2 saniye dolunca kaldığı zikzak köşe noktasından (`Waypoint`) taramaya devam eder.
  4. **`MISSION_COMPLETE` (Görev Tamamlandı):** Tüm zikzak şeritleri bittiğinde bulunan tüm kazazedelerin özet listesini ve konumlandırma doğruluklarını ekrana yazdırır.

---

## 3. Rapor Durumu Notu
- **TÜBİTAK 2209-A Başvurusu:** Tüm bölümler, görseller ve kaynakça tamamlandı ve resmi şablonla birlikte teslim aşamasına getirildi.

---

## 4. İlerleyen Aşamalarda Yapılacak İyileştirmeler ve Tespit Edilen Açıklar (Geliştirme Havuzu)

Proje boyunca tespit edilen sınır durumları (edge-case) ve ileri seviye geliştirmeler burada biriktirilerek uygun aşamalarda sisteme entegre edilecektir:

1. **[AÇIK #1 — Yakın Mesafeli (< 4 m) Çoklu Kazazede Ayrımı]:**
   - **Mevcut Durum:** Tekilleştirme hafızası (`dedup_radius_m = 4.0 m`) ve `VERIFY_HOVER` sepeti şu an `4,0 metre` yarıçap içindeki tespitleri aynı kazazedeye ait kabul edip ortalamasını alarak tek kayıt oluşturmaktadır. Bu nedenle birbirine `4 metreden` yakın (ör. `1,5 – 2,0 m` yan yana) yatan iki farklı kazazede varsa ikincisi atlanabilir.
   - **Uygulanacak Çözüm:**
     - **Aynı Kare Kümeleme:** Aynı kamera karesi (`timestamp` aynı) içinde birden fazla kırmızı `KAZAZEDE` kutusu tespit edildiğinde bunların kesin olarak farklı bireyler olduğu bilindiğinden aralarındaki tekilleştirme eşiği `~0,8 m` seviyesine indirilecek ve tek `VERIFY_HOVER` duruşunda ayrı ayrı (`Kazazede #1`, `Kazazede #2`) kaydedilecek.
     - **Nesne Takibi (`ByteTrack`):** Gerekirse `YOLOv8` modelinin yerleşik `model.track()` (`ByteTrack`) özelliğiyle her kazazedeye tekil `Track ID` atanarak hareket halindeki mükerrer okumalar mesafe çemberine bağımlı kalmadan ayrıştırılacak.

2. **[PLAN #2 — Termal Kamera (`37°C` Vücut Isısı) ve YKİ Termal Görüntü Modu]:**
   - Aşama 3 (Operatör Arayüzü / YKİ) aşamasında İHA'ya hafif (`320x240`, `15 FPS`) `thermal_camera` sensörü eklenerek hem `37°C` canlılık doğrulaması yapılacak hem de YKİ operatör panelinde **"Normal Renkli Kamera / Termal Kamera"** görünüm geçişi sunulacak.

3. **[PLAN #3 — Gece Arama-Kurtarma Operasyonu Modu (Termal + İHA Altı LED Arama Projektörü)]:**
   - Dünyanın gece moduna (`22:30` ay ışığı + sokak lambaları) alındığı senaryoda; **Termal Kamera** zifiri karanlıkta sıcak insanı kaçırmadan yakalayacak, İHA'nın karnındaki **LED Arama Projektörü (`Spot Light`)** ise kameranın baktığı yeri aydınlatarak `YOLOv8-Pose` iskelet tespitinin ve `HSV` mavi görevli / kazazede renk ayrımının gece şartlarında da çalışmasını doğrulayacak.
