#!/usr/bin/env bash
# ==============================================================================
#  Merkeziyetsiz Sürü İHA Arama-Kurtarma Simülasyonu — Otomatik Kurulum Betiği
#  Hedef Sistem: Ubuntu 24.04 LTS (Noble) + ROS 2 Jazzy + Gazebo Harmonic + PX4
#
#  Kullanım:
#    1) Sıfırdan yeni bir bilgisayara TÜM altyapıyı (ROS 2, PX4, Agent, AI) kurmak için:
#         chmod +x kurulum.sh
#         ./kurulum.sh --tam
#
#    2) ROS 2 Jazzy ve PX4-Autopilot zaten kuruluysa (yalnızca proje paketlerini,
#       kamera/dünya modellerini bağlamak ve derlemek için):
#         chmod +x kurulum.sh
#         ./kurulum.sh
# ==============================================================================

set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BLUE='\033[0;34m'
NC='\033[0m'

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
FULL_INSTALL=false

if [[ "${1:-}" == "--tam" || "${1:-}" == "--full" ]]; then
    FULL_INSTALL=true
fi

echo -e "${BLUE}======================================================================${NC}"
echo -e "${BLUE}  Sürü İHA Arama-Kurtarma Projesi Kurulum Betiği Başlatılıyor...      ${NC}"
echo -e "${BLUE}  Proje Dizini : ${WS_DIR}                                            ${NC}"
echo -e "${BLUE}  PX4 Dizini   : ${PX4_DIR}                                           ${NC}"
echo -e "${BLUE}======================================================================${NC}"

# ------------------------------------------------------------------------------
# ADIM 1: İsteğe Bağlı Tam Sistem Altyapısı Kurulumu (--tam parametresiyle)
# ------------------------------------------------------------------------------
if [ "$FULL_INSTALL" = true ]; then
    echo -e "\n${YELLOW}[1/6] Temel sistem paketleri ve ROS 2 Jazzy + Gazebo köprüleri kuruluyor...${NC}"
    sudo apt update
    sudo apt install -y software-properties-common curl gnupg lsb-release git cmake build-essential \
        python3-pip python3-colcon-common-extensions python3-rosdep python3-vcstool

    if [ ! -f /opt/ros/jazzy/setup.bash ]; then
        echo -e "${YELLOW}  -> ROS 2 Jazzy deposu ekleniyor ve kuruluyor...${NC}"
        sudo add-apt-repository universe -y
        sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
            -o /usr/share/keyrings/ros-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
            | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
        sudo apt update
        sudo apt install -y ros-jazzy-desktop
    fi

    sudo apt install -y \
        ros-jazzy-ros-gz \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-ros-gz-image \
        ros-jazzy-ros-gz-sim \
        ros-jazzy-rqt-image-view

    if ! grep -q "/opt/ros/jazzy/setup.bash" "$HOME/.bashrc"; then
        echo "source /opt/ros/jazzy/setup.bash" >> "$HOME/.bashrc"
    fi

    # Micro-XRCE-DDS-Agent kurulumu
    echo -e "\n${YELLOW}[2/6] Micro-XRCE-DDS-Agent kontrol ediliyor / kuruluyor...${NC}"
    if ! command -v MicroXRCEAgent &> /dev/null; then
        TMP_AGENT_DIR="$(mktemp -d)"
        git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$TMP_AGENT_DIR/Micro-XRCE-DDS-Agent"
        mkdir -p "$TMP_AGENT_DIR/Micro-XRCE-DDS-Agent/build"
        cd "$TMP_AGENT_DIR/Micro-XRCE-DDS-Agent/build"
        cmake ..
        make -j"$(nproc)"
        sudo make install
        sudo ldconfig /usr/local/lib/
        rm -rf "$TMP_AGENT_DIR"
        cd "$WS_DIR"
    else
        echo -e "${GREEN}  -> MicroXRCEAgent zaten kurulu: $(command -v MicroXRCEAgent)${NC}"
    fi

    # PX4-Autopilot ve Gazebo Harmonic kurulumu
    echo -e "\n${YELLOW}[3/6] PX4-Autopilot ve Gazebo Harmonic kontrol ediliyor / kuruluyor...${NC}"
    if [ ! -d "$PX4_DIR" ]; then
        git clone https://github.com/PX4/PX4-Autopilot.git --recursive "$PX4_DIR"
        bash "$PX4_DIR/Tools/setup/ubuntu.sh" --no-nuttx
    else
        echo -e "${GREEN}  -> PX4-Autopilot zaten mevcut: ${PX4_DIR}${NC}"
    fi
else
    echo -e "\n${YELLOW}[Bilgi] Hızlı çalışma alanı kurulumu seçildi (Sistemde ROS 2 Jazzy ve PX4 kurulu varsayılıyor).${NC}"
    echo -e "${YELLOW}        Sıfırdan kurulum gerekiyorsa: ./kurulum.sh --tam komutunu çalıştırın.${NC}"
fi

# ------------------------------------------------------------------------------
# ADIM 2: ROS 2 Jazzy ve Gazebo Köprü Paketlerinin Kontrolü
# ------------------------------------------------------------------------------
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo -e "${RED}[HATA] /opt/ros/jazzy/setup.bash bulunamadı! Lütfen önce './kurulum.sh --tam' çalıştırın.${NC}"
    exit 1
fi

if ! dpkg -s ros-jazzy-ros-gz-image &> /dev/null; then
    echo -e "${YELLOW}  -> Eksik ROS-Gazebo görüntü köprüsü (ros-jazzy-ros-gz-image) kuruluyor...${NC}"
    sudo apt update && sudo apt install -y ros-jazzy-ros-gz-image ros-jazzy-ros-gz-bridge ros-jazzy-rqt-image-view
fi

# ------------------------------------------------------------------------------
# ADIM 3: Python Yapay Zeka Paketleri (YOLOv8, OpenCV ve NumPy < 2.0 Uyumluluğu)
# ------------------------------------------------------------------------------
echo -e "\n${YELLOW}[Adım A] Python kütüphaneleri (ultralytics, opencv-python, numpy==1.26.4) kuruluyor...${NC}"
pip3 install --user --break-system-packages -r "${WS_DIR}/requirements.txt"
# Ultralytics kurulumu numpy>=2 yükseltmesi yaptıysa ROS 2 Jazzy uyumu için 1.26.4'e sabitle:
pip3 install --user --break-system-packages "numpy==1.26.4"

# YOLOv8n ve GPU destekli YOLOv8m ağırlık dosyalarını weights/ klasörüne önceden indir
mkdir -p "${WS_DIR}/weights"
cd "${WS_DIR}/weights"
for y_model in yolov8n.pt yolov8m.pt yolov8m-pose.pt; do
    if [ ! -f "${WS_DIR}/weights/${y_model}" ]; then
        echo -e "${YELLOW}  -> ${y_model} model ağırlığı weights/ klasörüne indiriliyor...${NC}"
        python3 -c "from ultralytics import YOLO; YOLO('${WS_DIR}/weights/${y_model}')"
    fi
done
cd "$WS_DIR"

# ------------------------------------------------------------------------------
# ADIM 4: px4_msgs Paketinin Klonlanması
# ------------------------------------------------------------------------------
echo -e "\n${YELLOW}[Adım B] src/px4_msgs paketi kontrol ediliyor...${NC}"
mkdir -p "${WS_DIR}/src"
if [ ! -d "${WS_DIR}/src/px4_msgs" ]; then
    git clone https://github.com/PX4/px4_msgs.git "${WS_DIR}/src/px4_msgs"
else
    echo -e "${GREEN}  -> src/px4_msgs zaten mevcut.${NC}"
fi

# ------------------------------------------------------------------------------
# ADIM 5: Özel Simülasyon Modellerinin ve Dünyasının PX4-Autopilot'a Bağlanması
# ------------------------------------------------------------------------------
echo -e "\n${YELLOW}[Adım C] Özel İHA kamerası (x500), mavi görevli modeli ve afet dünyası PX4'e bağlanıyor...${NC}"
if [ -d "${PX4_DIR}/Tools/simulation/gz" ]; then
    GZ_DIR="${PX4_DIR}/Tools/simulation/gz"

    # 1) search_rescue.sdf dünyasını sembolik bağla
    ln -sfn "${WS_DIR}/src/worlds/search_rescue.sdf" "${GZ_DIR}/worlds/search_rescue.sdf"
    echo -e "${GREEN}  -> Dünya bağlandı: ${GZ_DIR}/worlds/search_rescue.sdf${NC}"

    # 2) Tüm yerel 3B PBR afet, dere/köprü, kırsal ve fotogerçekçi yürüyen insan modellerini bağla
    for local_model in rescue_worker_blue disaster_terrain rubble_cluster rural_stone_ruin rescue_ambulance \
                       animated_humans collapsed_police_station_pbr rescue_fire_truck civilian_hatchback \
                       street_dumpster wooden_bridge rural_cabin_ruin command_tent bush_cluster; do
        ln -sfn "${WS_DIR}/src/models/${local_model}" "${GZ_DIR}/models/${local_model}"
        echo -e "${GREEN}  -> Model bağlandı: ${GZ_DIR}/models/${local_model}${NC}"
    done

    # 3) Yere tam dik (90°) bakan kameralı + fiziksel rüzgar ve CMOS gürültülü x500 model.sdf dosyasını kopyala
    if [ -f "${GZ_DIR}/models/x500/model.sdf" ] && [ ! -f "${GZ_DIR}/models/x500/model.sdf.orig" ]; then
        cp "${GZ_DIR}/models/x500/model.sdf" "${GZ_DIR}/models/x500/model.sdf.orig"
    fi
    cp "${WS_DIR}/src/models/x500/model.sdf" "${GZ_DIR}/models/x500/model.sdf"
    echo -e "${GREEN}  -> Dikey kameralı ve rüzgâr fizikli x500 İHA modeli güncellendi: ${GZ_DIR}/models/x500/model.sdf${NC}"
else
    echo -e "${RED}[UYARI] ${PX4_DIR}/Tools/simulation/gz bulunamadı!${NC}"
    echo -e "${RED}        PX4 farklı bir klasördeyse 'PX4_DIR=/yol/PX4-Autopilot ./kurulum.sh' şeklinde çalıştırın.${NC}"
fi

# Gazebo Fuel 3B afet ve kırsal çevre modellerini önbelleğe indir (İlk açılışta donmayı önler)
if command -v gz &> /dev/null; then
    echo -e "\n${YELLOW}[Adım D] Gazebo Fuel 3B afet ve kırsal modelleri önbelleğe kontrol ediliyor...${NC}"
    for fuel_model in "Rescue%20Randy" "Collapsed%20House" "Pickup" "SUV" "Jersey%20Barrier" \
                      "Lamp%20Post" "Construction%20Cone" "Pine%20Tree" "Oak%20Tree" \
                      "Falling%20Rock%201" "Falling%20Rock%202"; do
        gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/${fuel_model}" 2>/dev/null || true
    done
fi

# ------------------------------------------------------------------------------
# ADIM 6: ROS 2 Çalışma Alanının Derlenmesi (colcon build)
# ------------------------------------------------------------------------------
echo -e "\n${YELLOW}[Adım E] ROS 2 çalışma alanı (px4_msgs ve yolo_detector) derleniyor...${NC}"
cd "$WS_DIR"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

echo -e "\n${GREEN}======================================================================${NC}"
echo -e "${GREEN}  KURULUM BAŞARIYLA TAMAMLANDI!                                       ${NC}"
echo -e "${GREEN}  Simülasyonu çalıştırmak için README.md içindeki 3 Terminal adımını  ${NC}"
echo -e "${GREEN}  uygulayabilirsiniz.                                                 ${NC}"
echo -e "${GREEN}======================================================================${NC}"
