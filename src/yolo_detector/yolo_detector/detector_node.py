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

        ws_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
        home_root = os.path.expanduser('~/swarm_ws')
        if torch.cuda.is_available():
            candidate_names = ['yolov8m-pose.pt', 'yolov8m.pt', 'yolov8n.pt']
        else:
            candidate_names = ['yolov8n-pose.pt', 'yolov8n.pt']

        default_weights = 'yolov8n.pt'
        search_dirs = [
            os.path.join(ws_root, 'weights'),
            os.path.join(home_root, 'weights'),
            ws_root,
            home_root,
        ]
        for cand_name in candidate_names:
            for root_dir in search_dirs:
                cand_path = os.path.join(root_dir, cand_name)
                if os.path.exists(cand_path):
                    default_weights = cand_path
                    break
            if os.path.exists(default_weights):
                break

        # Ileriye donuk (Asama 2 Suru) uyumluluk icin parametrik konu adlari
        self.declare_parameter('camera_topic', '/drone/camera/image_raw')
        self.declare_parameter('odom_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('annotated_image_topic', '/yolo/image_annotated')
        self.declare_parameter('target_pos_topic', '/search_rescue/target_position')
        self.declare_parameter('body_offset_topic', '/search_rescue/target_body_offset')
        self.declare_parameter('model_path', default_weights)
        self.declare_parameter('conf_threshold', 0.30)
        self.declare_parameter('blue_uniform_ratio_threshold', 0.07)
        self.declare_parameter('min_color_saturation_ratio', 0.08)
        self.declare_parameter('edge_margin_px', 22)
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
        self.model_label = os.path.splitext(os.path.basename(model_path))[0].upper()
        self.get_logger().info(
            f"[GÖZCÜ - {self.model_label}] Model yüklendi ({hw_label}) -> Sabit/Hareketli İnsan tespiti ve Mavi Görevli ayrımı hazır."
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

    def classify_blue_uniform(self, bgr_frame: np.ndarray, x1: int, y1: int, x2: int, y2: int, kp_xyc=None):
        """
        Sinirlayici kutu icindeki pikselleri ve iskelet eklemlerini analiz ederek:
          1) Renkli araziye (cimen/toprak) veya gri zemine dusen IHA/bina golgelerini eler,
          2) Mavi uniformali arama-kurtarma gorevlisi olup olmadigini belirler.
        """
        h_img, w_img = bgr_frame.shape[:2]
        x1_c = max(0, min(w_img - 1, x1))
        x2_c = max(0, min(w_img, x2))
        y1_c = max(0, min(h_img - 1, y1))
        y2_c = max(0, min(h_img, y2))

        if (x2_c - x1_c) < 6 or (y2_c - y1_c) < 6:
            return False, 0.0, True

        # Katman 1 (Anatomik Eklem Korumasi): Pose modeli aktifse golgede insan eklemi cikmaz (< 4 eklem -> golge)
        if kp_xyc is not None and len(kp_xyc) >= 17:
            valid_kp_count = int(np.count_nonzero(kp_xyc[:, 2] >= 0.30))
            if valid_kp_count < 4:
                return False, 0.0, True

        crop = bgr_frame[y1_c:y2_c, x1_c:x2_c]
        hsv_crop = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)

        # Katman 2A: Saf gri zemin golgesi elenmesi
        colored_mask = hsv_crop[:, :, 1] >= 35
        colored_ratio = float(np.count_nonzero(colored_mask)) / float(crop.shape[0] * crop.shape[1])
        is_shadow = (colored_ratio < self.min_color_ratio)

        # Katman 2B: Renkli zemine (yesil cimen / toprak) dusen IHA golgesi elenmesi
        # Golge, hemen disindaki zeminle ayni renk tonuna (Hue) sahiptir ama sadece daha karanlik ve tekduzedir!
        if not is_shadow:
            pad = 12
            ox1, oy1 = max(0, x1_c - pad), max(0, y1_c - pad)
            ox2, oy2 = min(w_img, x2_c + pad), min(h_img, y2_c + pad)
            outer_hsv = cv2.cvtColor(bgr_frame[oy1:oy2, ox1:ox2], cv2.COLOR_BGR2HSV)
            ring_mask = np.ones((oy2 - oy1, ox2 - ox1), dtype=bool)
            ring_mask[(y1_c - oy1):(y2_c - oy1), (x1_c - ox1):(x2_c - ox1)] = False
            if np.count_nonzero(ring_mask) > 30:
                ring_pixels = outer_hsv[ring_mask]
                mean_v_in = float(np.mean(hsv_crop[:, :, 2]))
                mean_v_out = float(np.mean(ring_pixels[:, 2]))
                med_h_in = float(np.median(hsv_crop[:, :, 0]))
                med_h_out = float(np.median(ring_pixels[:, 0]))
                hue_diff = min(abs(med_h_in - med_h_out), 180.0 - abs(med_h_in - med_h_out))
                std_s_in = float(np.std(hsv_crop[:, :, 1]))
                std_v_in = float(np.std(hsv_crop[:, :, 2]))
                if (mean_v_in < 0.78 * mean_v_out) and (hue_diff < 11.0) and (std_s_in < 22.0) and (std_v_in < 24.0):
                    is_shadow = True

        # 3) Mavi uniforma araligi (OpenCV HSV: H in [95..135], S >= 75, V >= 45)
        blue_mask = cv2.inRange(hsv_crop, (95, 75, 45), (135, 255, 255))
        blue_ratio = float(np.count_nonzero(blue_mask)) / float(crop.shape[0] * crop.shape[1])
        return (blue_ratio >= self.blue_ratio_thresh), blue_ratio, is_shadow

    def select_ground_contact_pixel(self, xyxy, kp_xyc, h: float):
        """
        Yerde yatan kazazedede govde merkezini, ayakta duran/yuruyen kazazedede ise
        dogrudan Z=0 topraga basan ayak bilegi noktasini secerek boy/golge uzamasi hatasini sifirlar.
        """
        u_box = float(xyxy[0] + xyxy[2]) / 2.0
        v_box = float(xyxy[1] + xyxy[3]) / 2.0
        if kp_xyc is None or len(kp_xyc) < 17 or h < 1.0:
            return u_box, v_box, "MERKEZ"

        # Ayak bilekleri (15: sol ayak bilegi, 16: sag ayak bilegi)
        ankles = [kp_xyc[i, :2] for i in (15, 16) if kp_xyc[i, 2] >= 0.38]
        # Bas/omuz referansi (0: burun, 1-2: gozler, 5-6: omuzlar)
        heads = [kp_xyc[i, :2] for i in (0, 1, 2) if kp_xyc[i, 2] >= 0.38]
        if not heads:
            heads = [kp_xyc[i, :2] for i in (5, 6) if kp_xyc[i, 2] >= 0.38]

        if ankles and heads:
            ank_xy = np.mean(ankles, axis=0)
            head_xy = np.mean(heads, axis=0)
            span_px = float(math.hypot(head_xy[0] - ank_xy[0], head_xy[1] - ank_xy[1]))
            approx_span_m = (span_px / self.focal_length) * h

            # Yatay boy uzanimi < 1.15m ise kisi AYAKTADIR -> dogrudan topraga basan ayak bilegini sec!
            if approx_span_m < 1.15:
                u_ank = float(np.clip(ank_xy[0], xyxy[0], xyxy[2]))
                v_ank = float(np.clip(ank_xy[1], xyxy[1], xyxy[3]))
                return u_ank, v_ank, "AYAK"

        return u_box, v_box, "GOVDE"

    def is_touching_border(self, x1: int, y1: int, x2: int, y2: int) -> bool:
        """
        Kutu goruntu kenarina cok yakinsa (vucudun yalnizca basi/eli kadraja girmisse)
        kismi gorunum yanilgisini onlemek icin True dondurur.
        """
        m = self.edge_margin_px
        return (x1 <= m) or (y1 <= m) or (x2 >= (self.img_w - m)) or (y2 >= (self.img_h - m))

    def register_worker_ned(self, north_m: float, east_m: float):
        now = time.monotonic()
        self.known_workers_ned = [
            (wx, wy, wt) for (wx, wy, wt) in self.known_workers_ned if (now - wt) < 6.0
        ]
        for idx, (wx, wy, _) in enumerate(self.known_workers_ned):
            if math.hypot(north_m - wx, east_m - wy) < 2.8:
                self.known_workers_ned[idx] = (north_m, east_m, now)
                return
        self.known_workers_ned.append((north_m, east_m, now))

    def is_near_known_worker(self, north_m: float, east_m: float) -> bool:
        now = time.monotonic()
        for wx, wy, wt in self.known_workers_ned:
            if (now - wt) < 6.0 and math.hypot(north_m - wx, east_m - wy) < 2.8:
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
            kps_all = (
                results[0].keypoints.data.cpu().numpy()
                if (results[0].keypoints is not None and len(results[0].keypoints.data) == len(boxes))
                else None
            )
            casualty_seen_this_frame = False

            if len(boxes) > 0:
                # 1. Gecis: Once tum mavi uniformali gorevlileri isle ve konumlarini kaydet
                parsed_detections = []
                for idx_b, box_obj in enumerate(boxes):
                    xyxy = box_obj.xyxy[0].cpu().numpy()
                    conf = float(box_obj.conf[0].cpu().numpy())
                    x1, y1, x2, y2 = int(xyxy[0]), int(xyxy[1]), int(xyxy[2]), int(xyxy[3])
                    kp_xyc = kps_all[idx_b] if kps_all is not None else None
                    is_worker, blue_ratio, is_shadow = self.classify_blue_uniform(
                        cv_image, x1, y1, x2, y2, kp_xyc=kp_xyc
                    )
                    if is_shadow:
                        # IHA'nin veya cevre nesnelerin yerdeki golgesi -> Yok say
                        continue

                    u, v, contact_tag = self.select_ground_contact_pixel(xyxy, kp_xyc, h if h > 0.5 else 7.5)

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
                            # Dogrudan Gazebo kamerasinin gercek simulasyon zaman damgasini (t_gz) koru!
                            if msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0:
                                stamp = msg.header.stamp
                            else:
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
                self.consec_casualty_count = max(0, min(self.consec_casualty_count, self.min_consec) - 1)

            dt = max(1e-4, time.monotonic() - t0)
            inst_fps = 1.0 / dt
            self.fps_ema = inst_fps if self.fps_ema == 0.0 else (0.85 * self.fps_ema + 0.15 * inst_fps)
            hud_text = f"{self.model_label} FPS: {self.fps_ema:.1f} | Irtifa: {h:.2f}m | Konum: ({self.drone_x:.1f}, {self.drone_y:.1f})m"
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
