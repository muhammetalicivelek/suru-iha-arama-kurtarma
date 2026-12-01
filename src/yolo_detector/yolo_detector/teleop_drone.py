#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
import sys, select, termios, tty

msg_banner = """
=========================================================
          PX4 SERBEST KLAVYE KONTROLÜ (TELEOP)
=========================================================
   R: OTOMATIK KALKIS (Arm + Offboard + Yuksel + Otomatik Dur)
   W: Ileri (+X)       E: Yuksel (-Z)
   S: Geri  (-X)       Q: Alcal  (+Z)
   A: Sola  (-Y)       F veya Bosluk: Havada Dur (Fren)
   D: Saga  (+Y)       Ctrl+C: Cikis
=========================================================
NOT: Tuslara basarken fareyle BU TERMINAL EKRANINA tiklamis
oldugunuzdan emin olun (Gazebo ekranina tiklayip Bosluk'a
basarsaniz Gazebo fizik simulasyonunu duraklatir!).
=========================================================
"""


class TeleopDrone(Node):
    def __init__(self):
        super().__init__('teleop_drone')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0

        # Otomatik kalkis (R tusu) sayaci: 80 adim x 0.05s = 4.0 saniye yukselip otomatik durur
        self.takeoff_steps_remaining = 0

    def timer_callback(self):
        # 1. Offboard heartbeat yayini (Yalnizca Hiz Modu Aktif)
        offboard_msg = OffboardControlMode()
        offboard_msg.position = False
        offboard_msg.velocity = True
        offboard_msg.acceleration = False
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(offboard_msg)

        # Otomatik kalkis devam ediyorsa geri sayim yap ve sure bitince otomatik frenle
        if self.takeoff_steps_remaining > 0:
            self.takeoff_steps_remaining -= 1
            # Ilk 1 saniye boyunca Arm ve Offboard komutlarini pekistir
            if self.takeoff_steps_remaining in (75, 65, 55):
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)
            if self.takeoff_steps_remaining == 0:
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0
                print("\r\n[OTOMATIK KALKIS TAMAMLANDI] IHA havada sabitlendi! W/A/S/D/E/Q ile surebilirsiniz.\r")

        # 2. Hiz komutu yayini
        traj_msg = TrajectorySetpoint()
        traj_msg.position = [float('nan'), float('nan'), float('nan')]
        traj_msg.acceleration = [float('nan'), float('nan'), float('nan')]
        traj_msg.yaw = float('nan')
        traj_msg.velocity = [float(self.vx), float(self.vy), float(self.vz)]
        traj_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(traj_msg)

    def ensure_offboard_mode(self):
        """Her yon tusuna basildiginda IHA'nin Offboard modunda oldugundan emin olur."""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def update_velocity(self, vx, vy, vz, label=""):
        self.takeoff_steps_remaining = 0  # Manuel tusa basilirsa otomatik kalkis sayacini iptal et
        self.ensure_offboard_mode()
        self.vx = vx
        self.vy = vy
        self.vz = vz
        if label:
            print(f"\r[KONTROL] {label:<18} | Hiz -> vx: {vx:+.1f}, vy: {vy:+.1f}, vz: {vz:+.1f} m/s   ", end="", flush=True)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """PX4 otopilotuna MAVLink tabanli VehicleCommand (Arm, Offboard vb.) gonderir."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

    def arm_and_offboard(self, takeoff_vz=-1.5):
        """Tek tusla (R) Offboard moduna gecer, motorlari Arm eder, 4 sn yukselir ve otomatik durur."""
        # Guvenlik kilitlerini devre disi birakma ve Offboard + Arm
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)
        self.vx = 0.0
        self.vy = 0.0
        self.vz = takeoff_vz
        self.takeoff_steps_remaining = 80  # 4 saniye (80 x 0.05s) yukselip otomatik duracak
        print("\r\n[KALKIS BASLADI] OFFBOARD + ARM aktif! 4 saniye yukselip otomatik duracak...\r")


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.02)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main(args=None):
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init(args=args)
    drone_teleop = TeleopDrone()
    print(msg_banner)

    speed = 3.5      # Yatay hiz (m/s)
    v_speed = 1.5    # Dikey hiz (m/s)

    try:
        while rclpy.ok():
            rclpy.spin_once(drone_teleop, timeout_sec=0.01)
            key = get_key(settings).lower()

            if key == 'r':
                drone_teleop.arm_and_offboard(takeoff_vz=-v_speed)
            elif key == 'w':
                drone_teleop.update_velocity(speed, 0.0, 0.0, "ILERI (+X)")
            elif key == 's':
                drone_teleop.update_velocity(-speed, 0.0, 0.0, "GERI (-X)")
            elif key == 'a':
                drone_teleop.update_velocity(0.0, -speed, 0.0, "SOLA (-Y)")
            elif key == 'd':
                drone_teleop.update_velocity(0.0, speed, 0.0, "SAGA (+Y)")
            elif key == 'e':
                drone_teleop.update_velocity(0.0, 0.0, -v_speed, "YUKSEL (-Z)")
            elif key == 'q':
                drone_teleop.update_velocity(0.0, 0.0, v_speed, "ALCAL (+Z)")
            elif key in (' ', 'f', 'x'):
                drone_teleop.update_velocity(0.0, 0.0, 0.0, "FREN / HAVADA DUR")
            elif key == '\x03':
                break

    except Exception as e:
        print(f"\r\nHata: {e}")
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        drone_teleop.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
