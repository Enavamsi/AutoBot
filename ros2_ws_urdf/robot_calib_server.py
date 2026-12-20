#!/usr/bin/env python3
"""
Robot-side calibration server (ROS 2). Runs on the robot, NO GUI.

  python3 robot_calib_server.py --imu-topic /imu/data --odom-topic /odom --cmd-topic /cmd_vel

It listens on 127.0.0.1:8765 only. Reach it from your PC through an SSH tunnel
(calib_gui.py can open the tunnel for you).

IMPORTANT
 * --odom-topic should be RAW wheel odometry (your driver's output), not the EKF output,
   otherwise the IMU is already mixed into the numbers you are trying to check.
 * Stop teleop / nav2 / velocity smoother nodes that also publish cmd_vel while testing.
 * If the GUI disconnects, the robot is stopped automatically.
"""
import argparse
import json
import math
import os
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class Unwrap:
    """Turns wrapped angles (-pi..pi) into a continuous running total."""

    def __init__(self):
        self.last = None
        self.total = 0.0

    def update(self, a):
        if self.last is None:
            self.total = a
        else:
            self.total += (a - self.last + math.pi) % (2 * math.pi) - math.pi
        self.last = a
        return self.total


class CalNode(Node):
    def __init__(self, args):
        super().__init__('robot_calibration_server')
        self.lock = threading.Lock()
        self.imu = None
        self.odom = None
        self.iq = Unwrap()          # IMU yaw from quaternion
        self.od = Unwrap()          # odom yaw
        self.gyro_yaw = 0.0         # fallback: integrated gyro z
        self.last_imu_t = None
        self.q_valid = False
        self.samples = None
        self.events = []
        self.status = 'idle'
        self.task = None
        self.stop_evt = threading.Event()
        self.create_subscription(Imu, args.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, args.cmd_topic, 10)

    # ---------------- subscriptions ----------------
    def on_imu(self, m):
        now = time.monotonic()
        q, a, g = m.orientation, m.linear_acceleration, m.angular_velocity
        valid = (q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2) > 0.5
        with self.lock:
            if self.last_imu_t is not None:
                self.gyro_yaw += g.z * (now - self.last_imu_t)
            self.last_imu_t = now
            rpy = None
            if valid:
                r, p, y = quat_to_rpy(q.x, q.y, q.z, q.w)
                self.iq.update(y)
                rpy = [math.degrees(r), math.degrees(p), math.degrees(y)]
            self.q_valid = valid
            self.imu = {'rpy': rpy, 'acc': [a.x, a.y, a.z], 'gyro': [g.x, g.y, g.z], 't': now}
            if self.samples is not None:
                self.samples.append((a.x, a.y, a.z, g.x, g.y, g.z))

    def on_odom(self, m):
        p = m.pose.pose
        q = p.orientation
        _, _, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        with self.lock:
            self.od.update(yaw)
            self.odom = {'x': p.position.x, 'y': p.position.y, 'yaw': math.degrees(yaw),
                         'vx': m.twist.twist.linear.x, 'wz': m.twist.twist.angular.z,
                         't': time.monotonic()}

    def imu_yaw(self):  # call with lock held
        return self.iq.total if self.q_valid else self.gyro_yaw

    # ---------------- helpers ----------------
    def add(self, ev):
        with self.lock:
            self.events.append(ev)

    def drive(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def halt(self, secs=1.5):
        end = time.time() + secs
        while time.time() < end:
            self.drive(0, 0)
            time.sleep(0.05)

    def emergency_stop(self):
        self.stop_evt.set()
        self.drive(0, 0)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            imu = dict(self.imu) if self.imu else None
            odom = dict(self.odom) if self.odom else None
            for d in (imu, odom):
                if d:
                    d['age'] = round(now - d.pop('t'), 2)
            ev, self.events = self.events, []
            return {'type': 'state', 'imu': imu, 'odom': odom, 'status': self.status, 'events': ev}

    # ---------------- tasks ----------------
    def t_imu(self, secs):
        with self.lock:
            self.samples = []
        self.status = 'Measuring IMU - keep the robot still'
        self.stop_evt.wait(secs)
        with self.lock:
            s, self.samples = self.samples, None
        if self.stop_evt.is_set():
            return
        if len(s) < 10:
            return self.add({'type': 'error', 'msg': 'Too few IMU samples - is the IMU topic publishing?'})
        n = len(s)
        cols = list(zip(*s))
        m = [sum(c) / n for c in cols]
        sd = [math.sqrt(sum((x - mu) ** 2 for x in c) / n) for c, mu in zip(cols, m)]
        ax, ay, az, gx, gy, gz = m
        self.add({
            'type': 'imu_calib',
            'roll_deg': math.degrees(math.atan2(ay, az)),
            'pitch_deg': math.degrees(math.atan2(-ax, math.hypot(ay, az))),
            'g': math.sqrt(ax * ax + ay * ay + az * az),
            'gyro_bias': [gx, gy, gz],
            'n': n,
            'moving': max(sd[:3]) > 0.15 or max(sd[3:]) > 0.02,
        })

    def t_spin(self, turns, speed):
        with self.lock:
            if self.odom is None or self.imu is None:
                return self.add({'type': 'error', 'msg': 'No IMU or odom data yet'})
            i0, o0 = self.imu_yaw(), self.od.total
        target, sgn, sp = abs(turns) * 2 * math.pi, (1 if speed >= 0 else -1), abs(speed)
        self.status = 'Spinning...'
        t0 = time.time()
        try:
            while not self.stop_evt.is_set() and time.time() - t0 < 150:
                with self.lock:
                    rem = target - abs(self.imu_yaw() - i0)
                if rem <= 0.03:
                    break
                self.drive(0, sgn * min(sp, max(0.15, rem * 1.2)))  # slow down near the end
                time.sleep(0.05)
        finally:
            self.status = 'Settling...'
            self.halt(2.0)
        if self.stop_evt.is_set():
            return self.add({'type': 'info', 'msg': 'Spin test stopped'})
        with self.lock:
            di, do = self.imu_yaw() - i0, self.od.total - o0
            src = 'quaternion' if self.q_valid else 'gyro integration'
        self.add({'type': 'spin', 'imu_deg': math.degrees(di), 'odom_deg': math.degrees(do), 'src': src})

    def t_drive(self, dist, speed):
        with self.lock:
            if self.odom is None or self.imu is None:
                return self.add({'type': 'error', 'msg': 'No IMU or odom data yet'})
            x0, y0 = self.odom['x'], self.odom['y']
            i0, o0 = self.imu_yaw(), self.od.total
        self.status = 'Driving straight...'
        t0 = time.time()
        try:
            while not self.stop_evt.is_set() and time.time() - t0 < 120:
                with self.lock:
                    d = math.hypot(self.odom['x'] - x0, self.odom['y'] - y0)
                rem = dist - d
                if rem <= 0.005:
                    break
                self.drive(min(speed, max(0.05, rem * 0.8)), 0)
                time.sleep(0.05)
        finally:
            self.status = 'Settling...'
            self.halt(2.0)
        if self.stop_evt.is_set():
            return self.add({'type': 'info', 'msg': 'Drive test stopped'})
        with self.lock:
            d = math.hypot(self.odom['x'] - x0, self.odom['y'] - y0)
            di, do = self.imu_yaw() - i0, self.od.total - o0
        self.add({'type': 'drive', 'odom_dist': d, 'imu_dyaw_deg': math.degrees(di),
                  'odom_dyaw_deg': math.degrees(do)})

    def start(self, fn, *args):
        if self.task and self.task.is_alive():
            return self.add({'type': 'error', 'msg': 'A test is already running'})
        self.stop_evt.clear()

        def run():
            try:
                fn(*args)
            except Exception as e:  # noqa
                self.add({'type': 'error', 'msg': f'{fn.__name__}: {e}'})
            finally:
                self.drive(0, 0)
                self.status = 'idle'

        self.task = threading.Thread(target=run, daemon=True)
        self.task.start()

    def command(self, m):
        c = m.get('cmd')
        clamp = lambda v, lo, hi: max(lo, min(hi, float(v)))
        if c == 'stop':
            self.emergency_stop()
        elif c == 'imu_calib':
            self.start(self.t_imu, clamp(m.get('secs', 3), 1, 30))
        elif c == 'spin':
            self.start(self.t_spin, clamp(m.get('turns', 1), 0.25, 5), clamp(m.get('speed', 0.4), -1.0, 1.0))
        elif c == 'drive':
            self.start(self.t_drive, clamp(m.get('dist', 1.0), 0.2, 3.0), clamp(m.get('speed', 0.1), 0.03, 0.3))
        elif c == 'save_yaml':
            path = os.path.expanduser(m.get('path') or '~/robot_calibration.yaml')
            with open(path, 'w') as f:
                f.write(m['text'])
            self.add({'type': 'info', 'msg': f'Saved on robot: {path}'})


def handle(node, conn):
    f = conn.makefile('r')
    alive = [True]

    def reader():
        try:
            for line in f:
                try:
                    node.command(json.loads(line))
                except Exception as e:  # noqa
                    node.add({'type': 'error', 'msg': str(e)})
        finally:
            alive[0] = False

    threading.Thread(target=reader, daemon=True).start()
    try:
        while alive[0]:
            conn.sendall((json.dumps(node.snapshot()) + '\n').encode())
            time.sleep(0.1)
    except OSError:
        pass
    finally:
        node.emergency_stop()  # GUI gone -> stop the robot
        conn.close()


def serve(node, host, port):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    print(f'Calibration server listening on {host}:{port}')
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=handle, args=(node, conn), daemon=True).start()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--imu-topic', default='/imu/data')
    ap.add_argument('--odom-topic', default='/odom')
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8765)
    args = ap.parse_args()
    rclpy.init()
    node = CalNode(args)
    threading.Thread(target=serve, args=(node, args.host, args.port), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.emergency_stop()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa
            pass


if __name__ == '__main__':
    main()
