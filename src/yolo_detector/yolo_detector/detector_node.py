#!/usr/bin/env python3
import math
import os
import time
import cv2
import numpy as np
import torch
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import VehicleOdometry
from ultralytics import YOLO


class YoloDetectorNode(Node):
    """
    Ucta (Onboard) Gercek Zamanli Insan Tespiti, Gorevli/Kazazede Ayrimi (HSV),
    Kenar/Ardisik Kare Filtresi ve Igne Deligi (Pinhole) Kamera Konumlandirma Dugumu.
    """

    def __init__(self):
        super().__init__('yolo_detector_node')

        ws_weights = os.path.abspath(
            os.path.join(os.path.dirname(__file__), '..', '..', '..', '..', 'yolov8n.pt')
        )
        home_weights = os.path.expanduser('~/swarm_ws/yolov8n.pt')
        if os.path.exists(ws_weights):
            default_weights = ws_weights
        elif os.path.exists(home_weights):
            default_weights = home_weights
        else:
            default_weights = 'yolov8n.pt'

        # Ileriye donuk (Asama 2 Suru) uyumluluk icin parametrik konu adlari
        self.declare_parameter('camera_topic', '/drone/camera/image_raw')
        self.declare_parameter('odom_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('annotated_image_topic', '/yolo/image_annotated')
        self.declare_parameter('target_pos_topic', '/search_rescue/target_position')
        self.declare_parameter('body_offset_topic', '/search_rescue/target_body_offset')
        self.declare_parameter('model_path', default_weights)
        self.declare_parameter('conf_threshold', 0.35)
        self.declare_parameter('blue_uniform_ratio_threshold', 0.07)
        self.declare_parameter('min_color_saturation_ratio', 0.08)
        self.declare_parameter('edge_margin_px', 14)
        self.declare_parameter('min_consecutive_frames', 3)
        self.declare_parameter('verbose_detections', True)

        camera_topic = self.get_parameter('camera_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        annotated_topic = self.get_parameter('annotated_image_topic').value
        target_pos_topic = self.get_parameter('target_pos_topic').value
        body_offset_topic = self.get_parameter('body_offset_topic').value
        model_path = self.get_parameter('model_path').value
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.blue_ratio_thresh = float(self.get_parameter('blue_uniform_ratio_threshold').value)
        self.min_color_ratio = float(self.get_parameter('min_color_saturation_ratio').value)
        self.edge_margin_px = int(self.get_parameter('edge_margin_px').value)
        self.min_consec = int(self.get_parameter('min_consecutive_frames').value)
        self.verbose_detections = bool(self.get_parameter('verbose_detections').value)

        self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        hw_label = torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU (Ekran karti pasif)'
        self.model = YOLO(model_path)
        self.get_logger().info(
            f"[GÖZCÜ - YOLOv8n] Model yüklendi ({hw_label}) -> İnsan tespiti ve Mavi Görevli ayrımı hazır."
        )

        # Kamera Parametreleri (640x480, HFOV = 80 derece, Pitch = -90 derece yere tam dik)
        self.img_w = 640
        self.img_h = 480
        self.hfov = 1.3962634  # 80.0 derece (radyan)
        self.focal_length = (self.img_w / 2.0) / math.tan(self.hfov / 2.0)  # ~381.36 piksel

        # Drone Telemetrisi (PX4 NED: +X Kuzey, +Y Dogu, +Z Asagi)
        self.drone_x = 0.0
        self.drone_y = 0.0
        self.drone_z = 0.0
        self.drone_roll = 0.0
        self.drone_pitch = 0.0
        self.drone_yaw = 0.0
        self.odometry_received = False

        # Ardisik kare dogrulamasi ve bilinen kurtarma gorevlisi konumlari hafizasi
        self.consec_casualty_count = 0
        self.last_casualty_ned = None
        self.known_workers_ned = []  # [(north_m, east_m), ...]

        # Cikarim FPS olcumu
        self.fps_ema = 0.0

        # PX4 Micro-XRCE-DDS Uyumlu QoS
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Abonelikler (depth=1 ile her zaman en guncel kamera karesi islenir)
        self.image_sub = self.create_subscription(
            Image, camera_topic, self.image_callback, 1
        )
        self.odom_sub = self.create_subscription(
            VehicleOdometry, odom_topic, self.odom_callback, qos_px4
        )

        # Yayincilar
        self.image_pub = self.create_publisher(Image, annotated_topic, 10)
        self.target_pub = self.create_publisher(PointStamped, target_pos_topic, 10)
        self.body_offset_pub = self.create_publisher(PointStamped, body_offset_topic, 10)

    @staticmethod
    def quaternion_to_euler_zyx(q):
        """Hamilton kuaterniyonundan (w, x, y, z) Roll, Pitch, Yaw (radyan, FRD-NED) hesaplar."""
        w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])

        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    def odom_callback(self, msg: VehicleOdometry):
        self.drone_x = float(msg.position[0])
        self.drone_y = float(msg.position[1])
        self.drone_z = float(msg.position[2])
        self.drone_roll, self.drone_pitch, self.drone_yaw = self.quaternion_to_euler_zyx(msg.q)
        self.odometry_received = True

    def classify_blue_uniform(self, bgr_frame: np.ndarray, x1: int, y1: int, x2: int, y2: int):
        """
        Sinirlayici kutu icindeki kiyafet piksellerini HSV renk uzayinda analiz ederek
        mavi uniformali arama-kurtarma gorevlisi olup olmadigini belirler.
        """
        h_img, w_img = bgr_frame.shape[:2]
        x1_c = max(0, min(w_img - 1, x1))
        x2_c = max(0, min(w_img, x2))
        y1_c = max(0, min(h_img - 1, y1))
        y2_c = max(0, min(h_img, y2))

        if (x2_c - x1_c) < 6 or (y2_c - y1_c) < 6:
            return False, 0.0, True

        crop = bgr_frame[y1_c:y2_c, x1_c:x2_c]
        hsv_crop = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)

        # 1) Golge / Gri zemin elenmesi: Insan modelinde ten+kiyafet doygunlugu (S>=35) yuksektir (~%63), golgede %0'dir
        colored_mask = hsv_crop[:, :, 1] >= 35
        colored_ratio = float(np.count_nonzero(colored_mask)) / float(crop.shape[0] * crop.shape[1])

        # 2) Mavi uniforma araligi (OpenCV HSV: H in [95..135], S >= 75, V >= 45)
        blue_mask = cv2.inRange(hsv_crop, (95, 75, 45), (135, 255, 255))
        blue_ratio = float(np.count_nonzero(blue_mask)) / float(crop.shape[0] * crop.shape[1])
        is_shadow = (colored_ratio < self.min_color_ratio)
        return (blue_ratio >= self.blue_ratio_thresh), blue_ratio, is_shadow

    def is_touching_border(self, x1: int, y1: int, x2: int, y2: int) -> bool:
        """
        Kutu goruntu kenarina cok yakinsa (vucudun yalnizca basi/eli kadraja girmisse)
        kismi gorunum yanilgisini onlemek icin True dondurur.
        """
        m = self.edge_margin_px
        return (x1 <= m) or (y1 <= m) or (x2 >= (self.img_w - m)) or (y2 >= (self.img_h - m))

    def register_worker_ned(self, north_m: float, east_m: float):
        for wx, wy in self.known_workers_ned:
            if math.hypot(north_m - wx, east_m - wy) < 2.5:
                return
        self.known_workers_ned.append((north_m, east_m))

    def is_near_known_worker(self, north_m: float, east_m: float) -> bool:
        for wx, wy in self.known_workers_ned:
            if math.hypot(north_m - wx, east_m - wy) < 2.5:
                return True
        return False

    def project_pixel_to_level_frame(self, u: float, v: float, h: float):
        """
        Igne deligi (pinhole) kamera modeli + govde Roll/Pitch egim duzeltmesi ile
        piksel merkezini yatay govde eksenindeki (d_ileri, d_sag) metre farkina cevirir.
        """
        delta_u = u - (self.img_w / 2.0)
        delta_v = v - (self.img_h / 2.0)

        rx_b = -delta_v / self.focal_length
        ry_b = delta_u / self.focal_length
        rz_b = 1.0

        cr, sr = math.cos(self.drone_roll), math.sin(self.drone_roll)
        cp, sp = math.cos(self.drone_pitch), math.sin(self.drone_pitch)

        rx_1 = rx_b
        ry_1 = ry_b * cr - rz_b * sr
        rz_1 = ry_b * sr + rz_b * cr

        rx_l = rx_1 * cp + rz_1 * sp
        ry_l = ry_1
        rz_l = -rx_1 * sp + rz_1 * cp

        if rz_l < 0.25:
            return None, None

        dx_level = h * (rx_l / rz_l)
        dy_level = h * (ry_l / rz_l)
        return dx_level, dy_level

    def image_callback(self, msg: Image):
        try:
            t0 = time.monotonic()

            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, -1))
            if 'rgb' in msg.encoding.lower():
                cv_image = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            else:
                cv_image = frame.copy()

            results = self.model(
                cv_image, classes=[0], conf=self.conf_threshold, device=self.device, verbose=False
            )
            annotated_frame = cv_image.copy()
            h = abs(self.drone_z)

            boxes = results[0].boxes
            casualty_seen_this_frame = False

            if len(boxes) > 0:
                # 1. Gecis: Once tum mavi uniformali gorevlileri isle ve konumlarini kaydet
                parsed_detections = []
                for box_obj in boxes:
                    xyxy = box_obj.xyxy[0].cpu().numpy()
                    conf = float(box_obj.conf[0].cpu().numpy())
                    x1, y1, x2, y2 = int(xyxy[0]), int(xyxy[1]), int(xyxy[2]), int(xyxy[3])
                    u = (xyxy[0] + xyxy[2]) / 2.0
                    v = (xyxy[1] + xyxy[3]) / 2.0
                    is_worker, blue_ratio, is_shadow = self.classify_blue_uniform(cv_image, x1, y1, x2, y2)
                    if is_shadow:
                        # IHA'nin yerdeki gri golgesi veya sinir cizgisi -> Yok say
                        continue

                    dx_level, dy_level, target_x, target_y = None, None, None, None
                    if self.odometry_received and h > 0.5:
                        dx_level, dy_level = self.project_pixel_to_level_frame(u, v, h)
                        if dx_level is not None:
                            target_x = self.drone_x + (
                                dx_level * math.cos(self.drone_yaw) - dy_level * math.sin(self.drone_yaw)
                            )
                            target_y = self.drone_y + (
                                dx_level * math.sin(self.drone_yaw) + dy_level * math.cos(self.drone_yaw)
                            )
                            if is_worker:
                                self.register_worker_ned(target_x, target_y)

                    parsed_detections.append(
                        (x1, y1, x2, y2, u, v, conf, is_worker, blue_ratio, dx_level, dy_level, target_x, target_y)
                    )

                # 2. Gecis: Gorsellestirme ve dogrulanmis kazazede yayini
                for (x1, y1, x2, y2, u, v, conf, is_worker, blue_ratio,
                     dx_level, dy_level, target_x, target_y) in parsed_detections:

                    near_worker = (target_x is not None) and self.is_near_known_worker(target_x, target_y)

                    if is_worker or near_worker:
                        # DURUM 1: Arama-Kurtarma Gorevlisi (Mavi Kutu - Hedef Yayinlanmaz!)
                        box_color = (255, 110, 0)
                        cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), box_color, 2)
                        label = f"GOREVLI PERSONEL ({conf:.2f}) [Atlandi]"
                        cv2.putText(
                            annotated_frame, label, (max(5, x1), max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.52, box_color, 2
                        )
                        if is_worker:
                            loc_str = f" (~{target_x:.1f}m K, {target_y:.1f}m D)" if target_x is not None else ""
                            self.get_logger().info(
                                f"[GÖZCÜ] Mavi üniformalı Kurtarma Görevlisi görüldü{loc_str} "
                                f"(Mavi oranı: %{blue_ratio * 100:.0f}, Güven: %{conf * 100:.0f}) "
                                f"-> Yaralı değil, atlandı (durmadan devam ediliyor).",
                                throttle_duration_sec=8.0
                            )
                        continue

                    if self.is_touching_border(x1, y1, x2, y2):
                        # Vucudun tamami kadraja girene kadar bekle (kenar yanilgisini onler)
                        cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), (0, 200, 255), 2)
                        cv2.putText(
                            annotated_frame, "KENAR GORUNUM (Tam Kadraj Bekleniyor)",
                            (max(5, x1), max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1
                        )
                        continue

                    # DURUM 2: Kazazede (Kirmizi Kutu + Ardisik Kare Filtreli Konum Yayini)
                    box_color = (0, 0, 255)
                    cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), box_color, 2)
                    cv2.drawMarker(
                        annotated_frame, (int(u), int(v)), box_color,
                        markerType=cv2.MARKER_CROSS, markerSize=12, thickness=2
                    )

                    if target_x is not None:
                        casualty_seen_this_frame = True
                        if self.last_casualty_ned is not None and math.hypot(
                            target_x - self.last_casualty_ned[0], target_y - self.last_casualty_ned[1]
                        ) < 3.0:
                            self.consec_casualty_count += 1
                        else:
                            self.consec_casualty_count = 1
                        self.last_casualty_ned = (target_x, target_y)

                        label_top = f"KAZAZEDE ({conf:.2f})"
                        label_bot = f"Kuzey:{target_x:.1f}m Dogu:{target_y:.1f}m"
                        cv2.putText(
                            annotated_frame, label_top, (max(5, x1), max(20, y1 - 24)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, box_color, 2
                        )
                        cv2.putText(
                            annotated_frame, label_bot, (max(5, x1), max(38, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 255, 255), 2
                        )

                        if self.consec_casualty_count >= self.min_consec:
                            stamp = self.get_clock().now().to_msg()

                            point_msg = PointStamped()
                            point_msg.header.stamp = stamp
                            point_msg.header.frame_id = "map"
                            point_msg.point.x = float(target_x)
                            point_msg.point.y = float(target_y)
                            point_msg.point.z = float(conf)
                            self.target_pub.publish(point_msg)

                            offset_msg = PointStamped()
                            offset_msg.header.stamp = stamp
                            offset_msg.header.frame_id = "base_link"
                            offset_msg.point.x = float(dx_level)
                            offset_msg.point.y = float(dy_level)
                            offset_msg.point.z = float(h)
                            self.body_offset_pub.publish(offset_msg)

                            if self.verbose_detections:
                                self.get_logger().info(
                                    f"[GÖZCÜ - Anlık] Kuzey: {target_x:.2f} m | "
                                    f"Doğu: {target_y:.2f} m | İrtifa: {h:.2f} m | Güven: %{conf * 100:.0f}",
                                    throttle_duration_sec=1.0
                                )

            if not casualty_seen_this_frame:
                self.consec_casualty_count = 0

            dt = max(1e-4, time.monotonic() - t0)
            inst_fps = 1.0 / dt
            self.fps_ema = inst_fps if self.fps_ema == 0.0 else (0.85 * self.fps_ema + 0.15 * inst_fps)
            hud_text = f"YOLOv8n FPS: {self.fps_ema:.1f} | Irtifa: {h:.2f}m | Konum: ({self.drone_x:.1f}, {self.drone_y:.1f})m"
            cv2.rectangle(annotated_frame, (0, 0), (self.img_w, 26), (25, 25, 25), -1)
            cv2.putText(
                annotated_frame, hud_text, (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 180), 1
            )

            out_msg = Image()
            out_msg.header = msg.header
            out_msg.height = annotated_frame.shape[0]
            out_msg.width = annotated_frame.shape[1]
            out_msg.encoding = 'bgr8'
            out_msg.is_bigendian = False
            out_msg.step = annotated_frame.shape[1] * 3
            out_msg.data = annotated_frame.tobytes()
            self.image_pub.publish(out_msg)

        except Exception as e:
            self.get_logger().error(f"Goruntu isleme hatasi: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
