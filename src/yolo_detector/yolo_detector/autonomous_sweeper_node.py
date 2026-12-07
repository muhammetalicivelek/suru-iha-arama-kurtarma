#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleOdometry


class AutonomousSweeperNode(Node):
    """
    Asama 1 (Hedef 3 & 4 Temeli):
    - Boustrophedon (Zikzak) Hucresel Alan Tarama Rota Planlayici (%20 serit ortusmeli)
    - 20 Hz PX4 Offboard Hiz Kontrolcusu (Ruzgar sapmasina karsi capraz iz duzeltmeli)
    - Coklu Kazazede Hafizasi (3.0 m Mesafe Tekillestirme Kurali)
    - Tespit Aninda 2 Saniye Havada Asili Kalarak (VERIFY_HOVER) Konum Dogrulama
    """

    EARTH_RADIUS = 6378137.0

    STATE_WAIT_ODOM = "WAIT_ODOM"
    STATE_WARMUP = "WARMUP"
    STATE_TAKEOFF = "TAKEOFF"
    STATE_SWEEP = "SWEEP"
    STATE_VERIFY_HOVER = "VERIFY_HOVER"
    STATE_RETURN_HOME = "RETURN_HOME"
    STATE_COMPLETE = "MISSION_COMPLETE"

    def __init__(self):
        super().__init__('autonomous_sweeper_node')

        # --- Gorev ve Alan Parametreleri (Asama 1: 80x80m Tek IHA | Asama 2: 40x80m Sektorler) ---
        self.declare_parameter('drone_id', 'drone1')
        self.declare_parameter('target_system_id', 1)
        self.declare_parameter('north_min_m', 0.0)
        self.declare_parameter('north_max_m', 80.0)
        self.declare_parameter('east_min_m', 0.0)
        self.declare_parameter('east_max_m', 80.0)
        self.declare_parameter('altitude_m', 7.5)
        self.declare_parameter('cruise_speed_mps', 3.5)
        self.declare_parameter('hfov_deg', 80.0)
        # %36 Serit Ortusmesi: Ayakta/yuruyen insan yuksekligi (~1.7m) 3B kamera piramidi daralmasi
        # + ruzgarda IHA Roll yatis kaymasi (~0.6m) + kenar guvenlik payini matematiksel olarak kapatir.
        self.declare_parameter('overlap_ratio', 0.36)
        self.declare_parameter('dedup_radius_m', 4.0)
        self.declare_parameter('verify_hover_sec', 2.0)
        self.declare_parameter('min_verify_samples', 2)
        self.declare_parameter('waypoint_radius_m', 0.90)
        self.declare_parameter('return_home_after_sweep', True)

        # Ground Truth referanslari (5 kazazede: #1,#3,#5 Sabit | #2,#4 Hareketli Yuruyen)
        self.declare_parameter('ref_lat', 47.397742)
        self.declare_parameter('ref_lon', 8.545594)
        self.declare_parameter(
            'gt_casualties_ned',
            [16.0, 9.6, 50.0, 20.5, 66.0, 33.5, 34.0, 58.0, 64.0, 67.5]
        )

        # Konu (Topic) Parametreleri
        self.declare_parameter('odom_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('offboard_mode_topic', '/fmu/in/offboard_control_mode')
        self.declare_parameter('trajectory_setpoint_topic', '/fmu/in/trajectory_setpoint')
        self.declare_parameter('vehicle_command_topic', '/fmu/in/vehicle_command')
        self.declare_parameter('target_gps_topic', '/search_rescue/target_gps')
        self.declare_parameter('target_pos_topic', '/search_rescue/target_position')
        self.declare_parameter('confirmed_casualty_topic', '/search_rescue/confirmed_casualty')

        self.drone_id = str(self.get_parameter('drone_id').value)
        self.target_sys_id = int(self.get_parameter('target_system_id').value)
        self.north_min = float(self.get_parameter('north_min_m').value)
        self.north_max = float(self.get_parameter('north_max_m').value)
        self.east_min = float(self.get_parameter('east_min_m').value)
        self.east_max = float(self.get_parameter('east_max_m').value)
        self.altitude_m = float(self.get_parameter('altitude_m').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed_mps').value)
        self.hfov_rad = math.radians(float(self.get_parameter('hfov_deg').value))
        self.overlap_ratio = float(self.get_parameter('overlap_ratio').value)
        self.dedup_radius_m = float(self.get_parameter('dedup_radius_m').value)
        self.verify_hover_sec = float(self.get_parameter('verify_hover_sec').value)
        self.min_verify_samples = int(self.get_parameter('min_verify_samples').value)
        self.wp_radius = float(self.get_parameter('waypoint_radius_m').value)
        self.return_home_flag = bool(self.get_parameter('return_home_after_sweep').value)

        self.ref_lat = float(self.get_parameter('ref_lat').value)
        self.ref_lon = float(self.get_parameter('ref_lon').value)
        gt_flat = list(self.get_parameter('gt_casualties_ned').value)
        self.gt_targets = []
        for idx in range(0, len(gt_flat) - 1, 2):
            gn, ge = float(gt_flat[idx]), float(gt_flat[idx + 1])
            glat, glon = self.local_ned_to_wgs84(self.ref_lat, self.ref_lon, gn, ge)
            self.gt_targets.append({'id': (idx // 2) + 1, 'north_m': gn, 'east_m': ge, 'lat': glat, 'lon': glon})

        # --- Boustrophedon Serit Genisligi ve Rota Noktalari Hesabi (Denklem 8) ---
        self.swath_width_m = 2.0 * self.altitude_m * math.tan(self.hfov_rad / 2.0)
        self.strip_spacing_m = self.swath_width_m * (1.0 - self.overlap_ratio)
        self.waypoints, self.strip_east_coords = self.generate_boustrophedon_waypoints()
        self.wp_idx = 0

        # --- Drone Durum Degiskenleri ---
        self.state = self.STATE_WAIT_ODOM
        self.odom_received = False
        self.home_x = 0.0
        self.home_y = 0.0
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_z = 0.0
        self.drone_vx = 0.0
        self.drone_vy = 0.0
        self.drone_vz = 0.0
        self.sim_time_s = 0.0

        self.warmup_ticks = 0
        self.last_arm_cmd_time = 0.0
        self.mission_start_time = None
        self.mission_start_sim_s = None
        self.sweep_duration_s = 0.0
        self.summary_printed = False

        # Yorunge Izleme Hatasi (Cross-Track RMSE) biriktiricileri
        self.ct_sq_error_sum = 0.0
        self.ct_sample_count = 0

        # --- Coklu Kazazede Hafizasi ve 2 Saniye Hover Dogrulama Degiskenleri ---
        self.bulunan_kazazedeler = []  # [{'id', 'north_m', 'east_m', 'lat', 'lon', 'gt_id', 'error_m', 'samples'}]
        self.hover_anchor_x = 0.0
        self.hover_anchor_y = 0.0
        self.verify_enter_time = 0.0
        self.verify_collect_start = None
        self.verify_samples = []
        self.initial_trigger_sample = None
        self.last_gps_msg_time = 0.0
        self.resume_cooldown_until = 0.0

        # --- ROS 2 Abonelik ve Yayincilar ---
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.odom_sub = self.create_subscription(
            VehicleOdometry, self.get_parameter('odom_topic').value, self.odom_callback, qos_px4
        )
        self.target_gps_sub = self.create_subscription(
            NavSatFix, self.get_parameter('target_gps_topic').value, self.target_gps_callback, 10
        )
        self.target_pos_sub = self.create_subscription(
            PointStamped, self.get_parameter('target_pos_topic').value, self.target_pos_callback, 10
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, self.get_parameter('offboard_mode_topic').value, qos_px4
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, self.get_parameter('trajectory_setpoint_topic').value, qos_px4
        )
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, self.get_parameter('vehicle_command_topic').value, qos_px4
        )
        self.confirmed_pub = self.create_publisher(
            NavSatFix, self.get_parameter('confirmed_casualty_topic').value, 10
        )

        # 20 Hz Kontrol Dongusu (0.05 s)
        self.control_timer = self.create_timer(0.05, self.control_loop)

        area_m2 = (self.north_max - self.north_min) * (self.east_max - self.east_min)
        self.get_logger().info(
            f"\n----------------------------------------------------------------------\n"
            f"[PİLOT - {self.drone_id}] OTONOM BOUSTROPHEDON TARAYICI HAZIR\n"
            f"  Arama Alanı    : {self.north_max - self.north_min:.0f} x {self.east_max - self.east_min:.0f} m ({area_m2:.0f} m2)\n"
            f"  İrtifa ve Hız  : {self.altitude_m:.1f} m irtifa  |  {self.cruise_speed:.1f} m/s tarama hızı\n"
            f"  Şerit Planı    : {len(self.strip_east_coords)} paralel şerit (Şerit aralığı: {self.strip_spacing_m:.2f} m, %{self.overlap_ratio * 100:.0f} örtüşme)\n"
            f"----------------------------------------------------------------------"
        )

    def generate_boustrophedon_waypoints(self):
        """
        Verilen [north_min..north_max] x [east_min..east_max] bolgesi icin
        kor nokta birakmayan paralel zikzak (Boustrophedon) kose noktalarini uretir.
        """
        strip_easts = []
        first_y = self.east_min + (self.strip_spacing_m / 2.0)
        if first_y > self.east_max:
            strip_easts = [(self.east_min + self.east_max) / 2.0]
        else:
            y = first_y
            while y <= self.east_max:
                strip_easts.append(y)
                y += self.strip_spacing_m
            # Sag kenarda kor nokta kalmamasi icin son seridin gorus sinirini kontrol et
            if (strip_easts[-1] + self.swath_width_m / 2.0) < self.east_max:
                edge_y = max(self.east_min, self.east_max - (self.strip_spacing_m / 2.0))
                if abs(edge_y - strip_easts[-1]) > 0.5:
                    strip_easts.append(edge_y)

        waypoints = []
        for idx, y_east in enumerate(strip_easts):
            if idx % 2 == 0:
                waypoints.append((self.north_min, y_east))
                waypoints.append((self.north_max, y_east))
            else:
                waypoints.append((self.north_max, y_east))
                waypoints.append((self.north_min, y_east))
        return waypoints, strip_easts

    @classmethod
    def local_ned_to_wgs84(cls, origin_lat: float, origin_lon: float,
                           delta_north_m: float, delta_east_m: float):
        d_lat = (delta_north_m / cls.EARTH_RADIUS) * (180.0 / math.pi)
        d_lon = (delta_east_m / (cls.EARTH_RADIUS * math.cos(math.radians(origin_lat)))) * (180.0 / math.pi)
        return origin_lat + d_lat, origin_lon + d_lon

    @classmethod
    def haversine_distance_m(cls, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        d_phi = math.radians(lat2 - lat1)
        d_lam = math.radians(lon2 - lon1)
        a = math.sin(d_phi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lam / 2.0) ** 2
        return 2.0 * cls.EARTH_RADIUS * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))

    @staticmethod
    def eval_actor_loop_offset(sim_t: float) -> float:
        """search_rescue.sdf icindeki 8.6 sn periyotlu (+-0.75 m) yuruyen kazazede anlik konum farki."""
        if sim_t <= 0.0:
            return 0.0
        tm = sim_t % 8.6
        if tm < 3.5:
            return -0.75 + (tm / 3.5) * 1.50
        if tm < 4.3:
            return 0.75
        if tm < 7.8:
            return 0.75 - ((tm - 4.3) / 3.5) * 1.50
        return -0.75

    def evaluate_gt_for_samples(self, avg_lat: float, avg_lon: float, samples: list):
        """
        Toplanan n_samp fotograf karesinin her birinin GERCEK Gazebo kamera saatindeki (gz_t)
        anlik yuruyen kazazede konumuyla birebir ortalamasini karsilastirir (Sifir saat/faz kaymasi!).
        """
        best_gt = None
        best_err = float('inf')
        valid_ts = [float(s['gz_t']) for s in samples if 0.0 < float(s.get('gz_t', 0.0)) < 1.0e7]

        for gt in self.gt_targets:
            is_moving = gt['id'] in (2, 4)
            if is_moving and valid_ts:
                if gt['id'] == 2:
                    gn = sum(50.0 + self.eval_actor_loop_offset(t) for t in valid_ts) / len(valid_ts)
                    ge = gt['east_m']
                else:
                    gn = gt['north_m']
                    ge = sum(58.0 + self.eval_actor_loop_offset(t) for t in valid_ts) / len(valid_ts)
            else:
                gn, ge = gt['north_m'], gt['east_m']

            glat, glon = self.local_ned_to_wgs84(self.ref_lat, self.ref_lon, gn, ge)
            err = self.haversine_distance_m(avg_lat, avg_lon, glat, glon)
            if err < best_err:
                best_err = err
                best_gt = dict(gt, north_m=gn, east_m=ge, lat=glat, lon=glon, is_moving=is_moving)
        return best_gt, best_err

    def odom_callback(self, msg: VehicleOdometry):
        self.drone_x = float(msg.position[0])
        self.drone_y = float(msg.position[1])
        self.drone_z = float(msg.position[2])
        self.drone_vx = float(msg.velocity[0])
        self.drone_vy = float(msg.velocity[1])
        self.drone_vz = float(msg.velocity[2])
        if msg.timestamp > 0:
            self.sim_time_s = float(msg.timestamp) * 1e-6

        if not self.odom_received:
            self.home_x = self.drone_x
            self.home_y = self.drone_y
            self.odom_received = True
            self.state = self.STATE_WARMUP
            self.get_logger().info(
                f"[PİLOT] PX4 bağlantısı kuruldu (Ev konumu: {self.home_x:.1f}m, {self.home_y:.1f}m) -> 1.5 sn Offboard hazırlığı..."
            )

    def is_already_recorded(self, north_m: float, east_m: float) -> bool:
        """
        3.0 Metre Tekillestirme Kurali:
        Tespit edilen kazazede daha once kaydedilen kazazedelerden herhangi birine
        3.0 metreden daha yakinsa True dondurur (mukerrer kaydi ve sonsuz durmayi onler).
        """
        for rec in self.bulunan_kazazedeler:
            dist = math.hypot(north_m - rec['north_m'], east_m - rec['east_m'])
            if dist < self.dedup_radius_m:
                return True
        return False

    def compute_standoff_anchor(self, target_n: float, target_e: float, desired_dist: float = 2.15):
        """
        Ayakta/yuruyen bir insanin tam dik tepesine (90 derece kor noktaya - sadece sac tepesi gorunumu)
        binmemek icin IHA'yi hedefe ~2.15 m (~16 derece egik bakis acisi) yatay mesafede konumlandirir.
        """
        dx = self.drone_x - target_n
        dy = self.drone_y - target_e
        d = math.hypot(dx, dy)
        if d > 0.25:
            ux, uy = dx / d, dy / d
        else:
            ux, uy = -1.0, 0.0
        ax = self.clamp(target_n + desired_dist * ux, self.north_min - 2.5, self.north_max + 2.5)
        ay = self.clamp(target_e + desired_dist * uy, self.east_min - 2.5, self.east_max + 2.5)
        return ax, ay

    def handle_casualty_observation(self, north_m: float, east_m: float, lat: float, lon: float, gz_t: float = 0.0):
        """SWEEP veya VERIFY_HOVER sirasinda gelen kazazede gozlemlerini isler."""
        eff_t = gz_t if (0.0 < gz_t < 1.0e7) else self.sim_time_s
        sample = {'north_m': north_m, 'east_m': east_m, 'lat': lat, 'lon': lon, 'gz_t': eff_t}

        if self.state == self.STATE_SWEEP:
            if time.monotonic() < self.resume_cooldown_until:
                return
            if self.is_already_recorded(north_m, east_m):
                return

            # YENI KAZAZEDE ADAYI! Aninda fren yap ve 2.15m optimal egik bakis mesafesinde VERIFY_HOVER baslat
            self.state = self.STATE_VERIFY_HOVER
            self.verify_enter_time = time.monotonic()
            self.verify_collect_start = None
            self.verify_samples = []
            self.initial_trigger_sample = sample

            self.hover_anchor_x, self.hover_anchor_y = self.compute_standoff_anchor(
                north_m, east_m, desired_dist=2.15
            )

            self.get_logger().info(
                f"\n[YENİ KAZAZEDE ADAYI] Yaklaşık konum: ({north_m:.2f}m Kuzey, {east_m:.2f}m Doğu)\n"
                f"  -> İHA fren yapıyor, hedefin üzerinde durması bekleniyor..."
            )

        elif self.state == self.STATE_VERIFY_HOVER:
            if self.initial_trigger_sample is not None:
                d_trig = math.hypot(
                    north_m - self.initial_trigger_sample['north_m'],
                    east_m - self.initial_trigger_sample['east_m']
                )
                if d_trig <= self.dedup_radius_m:
                    # Dinamik Kor Nokta Korumasi: Eger yuruyen kazazede IHA'nin tam dik altina (<1.55m)
                    # dogru yururse, IHA kameraman gibi yarim adim geri cekilerek ~2.15m bakis acisini korur!
                    cur_standoff = math.hypot(self.hover_anchor_x - north_m, self.hover_anchor_y - east_m)
                    if cur_standoff < 1.55 or cur_standoff > 3.35:
                        ix, iy = self.compute_standoff_anchor(north_m, east_m, desired_dist=2.15)
                        self.hover_anchor_x = 0.70 * self.hover_anchor_x + 0.30 * ix
                        self.hover_anchor_y = 0.70 * self.hover_anchor_y + 0.30 * iy

                    if self.verify_collect_start is not None:
                        self.verify_samples.append(sample)

    def target_gps_callback(self, msg: NavSatFix):
        """geodetic_converter_node tarafindan uretilen WGS84 + NED kazazede mesajini dinler."""
        self.last_gps_msg_time = time.monotonic()
        est_north = float(msg.position_covariance[2])
        est_east = float(msg.position_covariance[3])
        gz_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
        self.handle_casualty_observation(est_north, est_east, float(msg.latitude), float(msg.longitude), gz_t=gz_t)

    def target_pos_callback(self, msg: PointStamped):
        """Eger geodetic_converter calismiyorsa dogrudan yerel NED konumundan yedek hesaplama yapar."""
        if (time.monotonic() - self.last_gps_msg_time) < 1.0:
            return  # Zaten target_gps aktif olarak geliyor, cift isleme yapma
        est_north = float(msg.point.x)
        est_east = float(msg.point.y)
        est_lat, est_lon = self.local_ned_to_wgs84(self.ref_lat, self.ref_lon, est_north, est_east)
        gz_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
        self.handle_casualty_observation(est_north, est_east, est_lat, est_lon, gz_t=gz_t)

    def finalize_verified_casualty(self):
        """2 saniyelik duragan hover suresi doldugunda olcumlerin ortalamasini alir veya yanlis alarmi eler."""
        if len(self.verify_samples) < self.min_verify_samples:
            self.get_logger().info(
                f"[YANLIŞ ALARM ELENDİ] 2.0 sn sabit bekleme sırasında yerde yaralı doğrulanamadı "
                f"({len(self.verify_samples)}/{self.min_verify_samples} kare) -> Kaydedilmedi, taramaya devam ediliyor."
            )
            self.resume_cooldown_until = time.monotonic() + 2.0
            self.state = self.STATE_SWEEP
            return

        samples = self.verify_samples
        n_samp = len(samples)
        avg_north = sum(s['north_m'] for s in samples) / n_samp
        avg_east = sum(s['east_m'] for s in samples) / n_samp
        avg_lat = sum(s['lat'] for s in samples) / n_samp
        avg_lon = sum(s['lon'] for s in samples) / n_samp

        # Son bir kez tekillestirme kontrolu
        if not self.is_already_recorded(avg_north, avg_east):
            nearest_gt, err_m = self.evaluate_gt_for_samples(avg_lat, avg_lon, samples)
            gt_id = nearest_gt['id'] if nearest_gt is not None else 0
            gt_tip = "Hareketli" if (nearest_gt and nearest_gt.get('is_moving')) else "Sabit"
            kazazede_no = len(self.bulunan_kazazedeler) + 1

            record = {
                'id': kazazede_no,
                'north_m': avg_north,
                'east_m': avg_east,
                'lat': avg_lat,
                'lon': avg_lon,
                'gt_id': gt_id,
                'gt_tip': gt_tip,
                'error_m': err_m,
                'samples': n_samp,
            }
            self.bulunan_kazazedeler.append(record)

            # YKI Operator Arayuzu icin dogrulanmis tekil kazazede paketi yayinla (~128 Bayt)
            conf_msg = NavSatFix()
            conf_msg.header.stamp = self.get_clock().now().to_msg()
            conf_msg.header.frame_id = f"{self.drone_id}/kazazede_{kazazede_no}"
            conf_msg.status.status = NavSatStatus.STATUS_FIX
            conf_msg.status.service = NavSatStatus.SERVICE_GPS
            conf_msg.latitude = float(avg_lat)
            conf_msg.longitude = float(avg_lon)
            conf_msg.altitude = float(self.altitude_m)
            conf_msg.position_covariance[0] = float(err_m)
            conf_msg.position_covariance[1] = float(kazazede_no)
            conf_msg.position_covariance[2] = float(avg_north)
            conf_msg.position_covariance[3] = float(avg_east)
            conf_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            self.confirmed_pub.publish(conf_msg)

            cur_strip = (self.wp_idx // 2) + 1
            tot_strips = len(self.strip_east_coords)
            durum_etiketi = "BAŞARILI (< 1.00 m)" if err_m < 1.0 else "SINIR ÜSTÜ"
            self.get_logger().info(
                f"\n----------------------------------------------------------------------\n"
                f"[DOĞRULANDI] KAZAZEDE #{kazazede_no} KAYDEDİLDİ ({n_samp} fotoğraf ortalaması)\n"
                f"  Saha Konumu (Metre) : {avg_north:.2f} m Kuzey  |  {avg_east:.2f} m Doğu\n"
                f"  Küresel GPS (WGS84) : {avg_lat:.7f} K  |  {avg_lon:.7f} D\n"
                f"  Gerçek Hedefe Farkı : {err_m:.2f} metre hata (Gerçek Yaralı #{gt_id} - {gt_tip}) -> {durum_etiketi}\n"
                f"----------------------------------------------------------------------\n"
                f"[TARAMAYA DEVAM] Kaldığı yerden (Şerit {cur_strip}/{tot_strips}) uçuş sürdürülüyor..."
            )

        self.resume_cooldown_until = time.monotonic() + 2.0
        self.state = self.STATE_SWEEP

    def publish_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(msg)

    def publish_velocity_setpoint(self, vx: float, vy: float, vz: float, yaw: float = 0.0):
        msg = TrajectorySetpoint()
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [float(vx), float(vy), float(vz)]
        msg.yaw = float(yaw)
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0):
        msg = VehicleCommand()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = self.target_sys_id
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_cmd_pub.publish(msg)

    @staticmethod
    def clamp(val: float, low: float, high: float) -> float:
        return max(low, min(high, val))

    def compute_hold_velocity(self, target_x: float, target_y: float, target_alt_m: float, max_xy: float = 2.0):
        """Verilen (target_x, target_y, -target_alt_m) noktasinda sabit durmak icin P-hiz komutu uretir."""
        vx = self.clamp(1.25 * (target_x - self.drone_x), -max_xy, max_xy)
        vy = self.clamp(1.25 * (target_y - self.drone_y), -max_xy, max_xy)
        target_z = -abs(target_alt_m)
        vz = self.clamp(1.20 * (target_z - self.drone_z), -1.5, 1.0)
        return vx, vy, vz

    def compute_line_follow_velocity(self, prev_wp, target_wp):
        """
        (prev_wp -> target_wp) dogru parcasini sabit hizla ve ruzgara karsi
        capraz iz hatasi (cross-track error) duzeltmesiyle takip eder.
        """
        px, py = prev_wp
        tx, ty = target_wp

        dx_to_target = tx - self.drone_x
        dy_to_target = ty - self.drone_y
        dist_to_target = math.hypot(dx_to_target, dy_to_target)

        seg_dx = tx - px
        seg_dy = ty - py
        seg_len = math.hypot(seg_dx, seg_dy)

        # Koseye son 2 metrede yumusak yavaslama (savrulmayi onler)
        desired_speed = min(self.cruise_speed, max(1.0, 1.35 * dist_to_target))

        if seg_len < 0.2:
            if dist_to_target > 1e-3:
                vx = desired_speed * (dx_to_target / dist_to_target)
                vy = desired_speed * (dy_to_target / dist_to_target)
            else:
                vx, vy = 0.0, 0.0
        else:
            ux = seg_dx / seg_len
            uy = seg_dy / seg_len
            # Birim dik vektor
            nx = -uy
            ny = ux

            # Drone'un dogru parcasina dik capraz sapmasi (isaretli mesafe)
            rx = self.drone_x - px
            ry = self.drone_y - py
            cross_track_err = rx * nx + ry * ny

            # Yorunge izleme RMSE istatistigi (Denklem 1 benzeri yorunge kararliligi)
            self.ct_sq_error_sum += cross_track_err ** 2
            self.ct_sample_count += 1

            # Dogru uzerindeki izdüsümden hedefe kalan mesafe
            along_progress = rx * ux + ry * uy
            rem_along = seg_len - along_progress

            if rem_along < 0.0:
                # Koseyi hafif gectiyse dogrudan hedef noktaya yonel
                vx = desired_speed * (dx_to_target / max(dist_to_target, 1e-3))
                vy = desired_speed * (dy_to_target / max(dist_to_target, 1e-3))
            else:
                v_corr = self.clamp(-1.6 * cross_track_err, -1.5, 1.5)
                v_fwd = math.sqrt(max(0.25, desired_speed ** 2 - v_corr ** 2))
                vx = v_fwd * ux + v_corr * nx
                vy = v_fwd * uy + v_corr * ny

        target_z = -abs(self.altitude_m)
        vz = self.clamp(1.20 * (target_z - self.drone_z), -1.2, 1.2)
        return vx, vy, vz, dist_to_target

    def print_mission_summary(self):
        if self.summary_printed:
            return
        self.summary_printed = True

        ct_rmse = math.sqrt(self.ct_sq_error_sum / max(1, self.ct_sample_count))
        area_m2 = (self.north_max - self.north_min) * (self.east_max - self.east_min)

        lines = [
            "",
            "==========================================================================",
            f"   AŞAMA 1 - OTONOM ALAN TARAMA GÖREV SONU KARNESİ ({self.drone_id})",
            "==========================================================================",
            f"  Taranan Alan            : {self.north_max - self.north_min:.0f} x {self.east_max - self.east_min:.0f} m ({area_m2:.0f} m2 - {len(self.strip_east_coords)} paralel şerit)",
            f"  Toplam Görev Süresi (T1): {self.sweep_duration_s:.2f} saniye ({self.sweep_duration_s / 60.0:.2f} dakika)",
            f"  Şerit Takip Sapması     : {ct_rmse:.2f} metre (Rüzgâra karşı RMSE)",
            f"  Bulunan Kazazede Sayısı : {len(self.bulunan_kazazedeler)} kişi",
            "--------------------------------------------------------------------------",
        ]
        if len(self.bulunan_kazazedeler) == 0:
            lines.append("  Hiç kazazede kaydedilmedi.")
        else:
            mean_err = sum(r['error_m'] for r in self.bulunan_kazazedeler) / len(self.bulunan_kazazedeler)
            for r in self.bulunan_kazazedeler:
                tip = r.get('gt_tip', 'Sabit')
                lines.append(
                    f"  Kazazede #{r['id']} [{tip:9s}] -> Konum: ({r['north_m']:.2f}m K, {r['east_m']:.2f}m D) | "
                    f"GPS: ({r['lat']:.6f}, {r['lon']:.6f}) | Hata: {r['error_m']:.2f} m"
                )
            lines.append("--------------------------------------------------------------------------")
            basari = "BAŞARILI" if mean_err < 1.0 else "KONTROL GEREKLİ"
            lines.append(f"  Ortalama Konum Hatası   : {mean_err:.2f} metre (TÜBİTAK Hedefi: < 1.00 m) -> {basari}")
        lines.append("==========================================================================")
        self.get_logger().info("\n".join(lines))

    def control_loop(self):
        """20 Hz ana durum makinesi (State Machine) dongusu."""
        if not self.odom_received:
            return

        # PX4 Offboard modunun kesilmemesi icin 20 Hz'de surekli heartbeat yayinla
        if self.state != self.STATE_COMPLETE:
            self.publish_offboard_heartbeat()

        current_alt = -self.drone_z
        now = time.monotonic()

        # 1. WARMUP: Offboard mod oncesi 1.5 saniye (30 adim) sifir hiz akisi gonder
        if self.state == self.STATE_WARMUP:
            self.publish_velocity_setpoint(0.0, 0.0, 0.0, yaw=0.0)
            self.warmup_ticks += 1
            if self.warmup_ticks >= 30:
                self.state = self.STATE_TAKEOFF
                self.last_arm_cmd_time = 0.0
                self.get_logger().info(f"[KALKIŞ] Motorlar çalıştırılıyor -> {self.altitude_m:.1f} metre tarama irtifasına çıkılıyor...")

        # 2. TAKEOFF: Offboard + Arm komutu ver ve hedef irtifaya (5.0 m) yuksel
        elif self.state == self.STATE_TAKEOFF:
            if current_alt < 0.40 and (now - self.last_arm_cmd_time) >= 1.5:
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)
                self.last_arm_cmd_time = now

            vx, vy, _ = self.compute_hold_velocity(self.home_x, self.home_y, self.altitude_m, max_xy=1.2)
            vz = self.clamp(1.15 * (-self.altitude_m - self.drone_z), -1.8, 0.6)
            self.publish_velocity_setpoint(vx, vy, vz, yaw=0.0)

            if abs(current_alt - self.altitude_m) <= 0.30 and abs(self.drone_vz) < 0.50:
                self.mission_start_time = now
                self.mission_start_sim_s = self.sim_time_s if self.sim_time_s > 0.0 else None
                self.state = self.STATE_SWEEP
                self.get_logger().info(
                    f"[TARAMA BAŞLADI] İrtifa {current_alt:.1f} m sabitlendi (Süre sayacı başladı) "
                    f"-> Şerit 1/{len(self.strip_east_coords)} taranıyor..."
                )

        # 3. SWEEP: Paralel Boustrophedon seritlerini sirayla takip et
        elif self.state == self.STATE_SWEEP:
            if self.wp_idx >= len(self.waypoints):
                if self.mission_start_sim_s is not None and self.sim_time_s > self.mission_start_sim_s:
                    self.sweep_duration_s = self.sim_time_s - self.mission_start_sim_s
                else:
                    self.sweep_duration_s = now - (self.mission_start_time or now)
                self.print_mission_summary()
                if self.return_home_flag:
                    self.state = self.STATE_RETURN_HOME
                    self.get_logger().info("[EVE DÖNÜŞ] Tüm şeritler bitti -> Başlangıç noktasına (0, 0) dönülüyor...")
                else:
                    self.state = self.STATE_COMPLETE
                return

            target_wp = self.waypoints[self.wp_idx]
            prev_wp = (self.home_x, self.home_y) if self.wp_idx == 0 else self.waypoints[self.wp_idx - 1]
            vx, vy, vz, dist = self.compute_line_follow_velocity(prev_wp, target_wp)
            self.publish_velocity_setpoint(vx, vy, vz, yaw=0.0)

            if dist <= self.wp_radius:
                strip_no = (self.wp_idx // 2) + 1
                tot_strips = len(self.strip_east_coords)
                # Sadece şerit tamamlandığında (tek indeksli bitiş köşesinde) net bilgi ver
                if self.wp_idx % 2 == 1:
                    if strip_no < tot_strips:
                        self.get_logger().info(
                            f"[ŞERİT {strip_no}/{tot_strips} TAMAMLANDI] -> Şerit {strip_no + 1}/{tot_strips} taranıyor "
                            f"(Doğu: {self.strip_east_coords[strip_no]:.1f} m)..."
                        )
                    else:
                        self.get_logger().info(
                            f"[ŞERİT {strip_no}/{tot_strips} TAMAMLANDI] -> Tüm saha taraması bitti!"
                        )
                self.wp_idx += 1

        # 4. VERIFY_HOVER: Yeni kazazede uzerinde 2 saniye sabit bekle ve konum ortalamasi al
        elif self.state == self.STATE_VERIFY_HOVER:
            vx, vy, vz = self.compute_hold_velocity(
                self.hover_anchor_x, self.hover_anchor_y, self.altitude_m, max_xy=2.0
            )
            self.publish_velocity_setpoint(vx, vy, vz, yaw=0.0)

            horiz_speed = math.hypot(self.drone_vx, self.drone_vy)
            dist_anchor = math.hypot(self.hover_anchor_x - self.drone_x, self.hover_anchor_y - self.drone_y)
            elapsed_since_enter = now - self.verify_enter_time

            # IHA duraganlasana kadar (veya yuruyen hedefi yumusakca takip hizina inene kadar) bekle, sonra 2 sn veri topla
            if self.verify_collect_start is None:
                if (elapsed_since_enter >= 0.70 and horiz_speed < 0.32 and dist_anchor < 0.65) or elapsed_since_enter >= 2.0:
                    self.verify_collect_start = now
                    self.get_logger().info(
                        f"[HAVADA SABİTLENDİ] Hız sıfırlandı -> {self.verify_hover_sec:.1f} sn boyunca hassas GPS ortalaması alınıyor..."
                    )
            else:
                if (now - self.verify_collect_start) >= self.verify_hover_sec:
                    self.finalize_verified_casualty()

        # 5. RETURN_HOME: Baslangic (0, 0) noktasina don ve inis yap
        elif self.state == self.STATE_RETURN_HOME:
            vx, vy, vz, dist = self.compute_line_follow_velocity(
                self.waypoints[-1], (self.home_x, self.home_y)
            )
            self.publish_velocity_setpoint(vx, vy, vz, yaw=0.0)
            if dist <= 0.80:
                self.get_logger().info("[İNİŞ] Başlangıç noktasına ulaşıldı -> Otomatik iniş (AUTO LAND) başlatıldı. Görev tamamlandı!")
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.state = self.STATE_COMPLETE


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousSweeperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
