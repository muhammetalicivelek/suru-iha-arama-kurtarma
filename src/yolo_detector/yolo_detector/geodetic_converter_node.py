#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from px4_msgs.msg import VehicleGlobalPosition, VehicleAttitude, VehicleOdometry


class GeodeticConverterNode(Node):
    """
    Kamera igne deligi modelinden gelen yerel metrik govde sapmalarini (dx_body, dy_body),
    PX4 anlik GPS konumu (VehicleGlobalPosition) ve yonelimi (VehicleAttitude / Yaw)
    ile harmanlayarak WGS84 (Lat, Lon) hedef koordinatini hesaplayan ve sahadaki
    coklu kazazede gercek konumlariyla (Ground Truth) Haversine hatasini olcen ROS 2 dugumu.
    """

    EARTH_RADIUS = 6378137.0  # WGS84 dunya ekvatoral yaricapi (metre)

    def __init__(self):
        super().__init__('geodetic_converter_node')

        # Simulasyon referans baslangic GPS'i ve Coklu Kazazede Ground Truth konumlari (PX4 NED: [Kuzey_m, Dogu_m])
        self.declare_parameter('ref_lat', 47.397742)
        self.declare_parameter('ref_lon', 8.545594)
        # search_rescue.sdf (80x80m saha) icindeki 5 kazazede merkezi (3 Sabit + 2 Hareketli Yuruyen):
        #   #1 Sabit: (16.0, 9.6), #2 Hareketli: (50.0, 20.5), #3 Sabit: (66.0, 33.5),
        #   #4 Hareketli: (34.0, 58.0), #5 Sabit: (64.0, 67.5)
        self.declare_parameter(
            'gt_casualties_ned',
            [16.0, 9.6, 50.0, 20.5, 66.0, 33.5, 34.0, 58.0, 64.0, 67.5]
        )

        # Ileriye donuk (Asama 2 Suru) uyumluluk icin parametrik konu adlari
        self.declare_parameter('global_pos_topic', '/fmu/out/vehicle_global_position')
        self.declare_parameter('attitude_topic', '/fmu/out/vehicle_attitude')
        self.declare_parameter('odom_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('body_offset_topic', '/search_rescue/target_body_offset')
        self.declare_parameter('target_gps_topic', '/search_rescue/target_gps')
        self.declare_parameter('verbose_detections', True)

        self.verbose_detections = bool(self.get_parameter('verbose_detections').value)
        ref_lat = float(self.get_parameter('ref_lat').value)
        ref_lon = float(self.get_parameter('ref_lon').value)
        gt_flat = list(self.get_parameter('gt_casualties_ned').value)

        self.gt_targets = []
        for idx in range(0, len(gt_flat) - 1, 2):
            gt_n = float(gt_flat[idx])
            gt_e = float(gt_flat[idx + 1])
            gt_lat, gt_lon = self.local_ned_to_wgs84(ref_lat, ref_lon, gt_n, gt_e)
            self.gt_targets.append({
                'id': (idx // 2) + 1,
                'north_m': gt_n,
                'east_m': gt_e,
                'lat': gt_lat,
                'lon': gt_lon,
            })

        # Anlik IHA telemetri degiskenleri
        self.drone_lat = 0.0
        self.drone_lon = 0.0
        self.drone_alt = 0.0
        self.gps_valid = False

        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_yaw = 0.0
        self.attitude_valid = False

        # PX4 Micro-XRCE-DDS uyumlu QoS profili
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.global_pos_sub = self.create_subscription(
            VehicleGlobalPosition,
            self.get_parameter('global_pos_topic').value,
            self.global_pos_callback,
            qos_px4
        )
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            self.get_parameter('attitude_topic').value,
            self.attitude_callback,
            qos_px4
        )
        self.odom_sub = self.create_subscription(
            VehicleOdometry,
            self.get_parameter('odom_topic').value,
            self.odom_callback,
            qos_px4
        )
        self.offset_sub = self.create_subscription(
            PointStamped,
            self.get_parameter('body_offset_topic').value,
            self.offset_callback,
            10
        )
        self.target_gps_pub = self.create_publisher(
            NavSatFix,
            self.get_parameter('target_gps_topic').value,
            10
        )

        gt_summary = ", ".join(
            f"Kazazede #{t['id']} ({t['north_m']:.1f}m K, {t['east_m']:.1f}m D)" for t in self.gt_targets
        )
        self.get_logger().info(f"[HARİTACI - WGS84] Küresel GPS dönüştürücü hazır | Sahadaki gerçek hedefler: {gt_summary}")

    @classmethod
    def local_ned_to_wgs84(cls, origin_lat: float, origin_lon: float,
                           delta_north_m: float, delta_east_m: float):
        """Kuzey ve Dogu metrik farklarini WGS84 Enlem ve Boylam derecesine donusturur (Denklem 6)."""
        d_lat = (delta_north_m / cls.EARTH_RADIUS) * (180.0 / math.pi)
        d_lon = (delta_east_m / (cls.EARTH_RADIUS * math.cos(math.radians(origin_lat)))) * (180.0 / math.pi)
        return origin_lat + d_lat, origin_lon + d_lon

    @classmethod
    def haversine_distance_m(cls, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """Iki WGS84 GPS koordinati arasindaki yatay mesafeyi metre cinsinden hesaplar (Denklem 7)."""
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        d_phi = math.radians(lat2 - lat1)
        d_lam = math.radians(lon2 - lon1)
        a = math.sin(d_phi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lam / 2.0) ** 2
        return 2.0 * cls.EARTH_RADIUS * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))

    @staticmethod
    def quaternion_to_yaw(q) -> float:
        """Hamilton kuaterniyonundan (w, x, y, z) NED cercevesinde Yaw (psi) acisini hesaplar (Denklem 4)."""
        w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def eval_actor_loop_offset(gz_t: float) -> float:
        """search_rescue.sdf icindeki 8.6 sn periyotlu (+-0.75 m) yuruyen kazazede anlik Gazebo konum farki."""
        if gz_t <= 0.0 or gz_t > 1.0e7:
            return 0.0
        tm = gz_t % 8.6
        if tm < 3.5:
            return -0.75 + (tm / 3.5) * 1.50
        if tm < 4.3:
            return 0.75
        if tm < 7.8:
            return 0.75 - ((tm - 4.3) / 3.5) * 1.50
        return -0.75

    def find_nearest_gt(self, target_lat: float, target_lon: float, gz_t: float = 0.0):
        """Tahmin edilen WGS84 konumuna en yakin gercek kazazedeyi (Gazebo saatiyle eszamanli) bulur."""
        best_gt = None
        best_err = float('inf')
        ref_lat = float(self.get_parameter('ref_lat').value)
        ref_lon = float(self.get_parameter('ref_lon').value)
        for gt in self.gt_targets:
            gn, ge = gt['north_m'], gt['east_m']
            if gt['id'] == 2 and 0.0 < gz_t < 1.0e7:
                gn = 50.0 + self.eval_actor_loop_offset(gz_t)
            elif gt['id'] == 4 and 0.0 < gz_t < 1.0e7:
                ge = 58.0 + self.eval_actor_loop_offset(gz_t)
            glat, glon = self.local_ned_to_wgs84(ref_lat, ref_lon, gn, ge)
            err = self.haversine_distance_m(target_lat, target_lon, glat, glon)
            if err < best_err:
                best_err = err
                best_gt = gt
        return best_gt, best_err

    def global_pos_callback(self, msg: VehicleGlobalPosition):
        self.drone_lat = float(msg.lat)
        self.drone_lon = float(msg.lon)
        self.drone_alt = float(msg.alt)
        self.gps_valid = bool(msg.lat_lon_valid) or (abs(self.drone_lat) > 0.001 and abs(self.drone_lon) > 0.001)

    def attitude_callback(self, msg: VehicleAttitude):
        self.drone_yaw = self.quaternion_to_yaw(msg.q)
        self.attitude_valid = True

    def odom_callback(self, msg: VehicleOdometry):
        self.drone_x = float(msg.position[0])
        self.drone_y = float(msg.position[1])
        if not self.attitude_valid:
            self.drone_yaw = self.quaternion_to_yaw(msg.q)
            self.attitude_valid = True

    def offset_callback(self, msg: PointStamped):
        if not (self.gps_valid and self.attitude_valid):
            self.get_logger().warn(
                "Hedef sapmasi alindi ancak PX4 GPS veya Attitude verisi henuz hazir degil!",
                throttle_duration_sec=2.0
            )
            return

        dx_body = float(msg.point.x)
        dy_body = float(msg.point.y)
        h = float(msg.point.z)

        # 1. IHA Yatay Govde Ekseninden -> Yerel Dunya Eksenine (NED: Kuzey, Dogu) 2B Rotasyon (Denklem 5)
        delta_north = dx_body * math.cos(self.drone_yaw) - dy_body * math.sin(self.drone_yaw)
        delta_east = dx_body * math.sin(self.drone_yaw) + dy_body * math.cos(self.drone_yaw)

        est_north = self.drone_x + delta_north
        est_east = self.drone_y + delta_east

        # 2. Anlik IHA GPS konumuna (Lat, Lon) metrik Kuzey ve Dogu sapmalarini ekle (Denklem 6)
        target_lat, target_lon = self.local_ned_to_wgs84(
            self.drone_lat, self.drone_lon, delta_north, delta_east
        )

        # 3. En yakin Ground Truth kazazede ile Gazebo sim saati (t_gz) eszamanli Haversine hatasi (Denklem 7)
        gz_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
        nearest_gt, error_m = self.find_nearest_gt(target_lat, target_lon, gz_t=gz_t)
        gt_id = float(nearest_gt['id']) if nearest_gt is not None else 0.0

        # 4. Standart sensor_msgs/NavSatFix mesajini olustur ve yayinla
        gps_msg = NavSatFix()
        gps_msg.header.stamp = msg.header.stamp
        gps_msg.header.frame_id = 'wgs84'
        gps_msg.status.status = NavSatStatus.STATUS_FIX
        gps_msg.status.service = NavSatStatus.SERVICE_GPS
        gps_msg.latitude = float(target_lat)
        gps_msg.longitude = float(target_lon)
        gps_msg.altitude = 0.0
        # Ek metrik bilgileri position_covariance dizisinde tasiyoruz (Sweeper ve YKI arayuzu icin):
        #   [0]: Haversine Ground Truth hatasi (m)
        #   [1]: Eslestirilen GT Kazazede ID
        #   [2]: Yerel NED Kuzey tahmini (m)
        #   [3]: Yerel NED Dogu tahmini (m)
        gps_msg.position_covariance[0] = float(error_m)
        gps_msg.position_covariance[1] = float(gt_id)
        gps_msg.position_covariance[2] = float(est_north)
        gps_msg.position_covariance[3] = float(est_east)
        gps_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.target_gps_pub.publish(gps_msg)

        if self.verbose_detections:
            self.get_logger().info(
                f"[HARİTACI - Anlık -> GT #{int(gt_id)}] GPS: ({target_lat:.7f}, {target_lon:.7f}) | "
                f"Konum: ({est_north:.2f}m K, {est_east:.2f}m D) | Hata: {error_m:.2f} m",
                throttle_duration_sec=1.0
            )


def main(args=None):
    rclpy.init(args=args)
    node = GeodeticConverterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
