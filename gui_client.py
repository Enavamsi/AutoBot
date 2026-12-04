#!/usr/bin/env python3
"""
Calibration GUI - runs on YOUR COMPUTER (needs only python3-tk: sudo apt install python3-tk).

Connect to the robot either by
  a) typing "user@robot-ip" in the SSH field (needs key-based login, the GUI opens the tunnel), or
  b) opening your own tunnel:  ssh -L 8765:localhost:8765 user@robot-ip   and leaving the SSH field empty.
Then press Connect (host stays 127.0.0.1). Esc = STOP.
"""
import json
import math
import queue
import socket
import subprocess
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

DEFAULTS = {
    'wheel_radius': '0.0425', 'wheel_separation': '0.28', 'ticks_per_rev': '876.0',
    'imu_roll_rad': '0.0', 'imu_pitch_rad': '0.0', 'imu_yaw_rad': '0.0',
    'gyro_bias_x': '0.0', 'gyro_bias_y': '0.0', 'gyro_bias_z': '0.0',
}


def fmt(v, n=2):
    return '-' if v is None else f'{v:+.{n}f}'


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Robot IMU / odometry calibration')
        self.geometry('920x700')
        self.sock = None
        self.ssh = None
        self.q = queue.Queue()
        self.p = {k: tk.StringVar(value=v) for k, v in DEFAULTS.items()}
        self.ext = {'ax': [0.0, 0.0], 'ay': [0.0, 0.0], 'gz': [0.0, 0.0]}
        self.ok = set()
        self.tilt = None
        self.spin_runs = []
        self.drive_res = None
        self._top()
        nb = ttk.Notebook(self)
        nb.pack(fill='both', expand=True, padx=6, pady=4)
        for name, fn in (('1. Live & axes', self._tab_live), ('2. IMU tilt', self._tab_tilt),
                         ('3. Wheels / encoders', self._tab_wheels), ('4. Parameters / export', self._tab_params)):
            fr = ttk.Frame(nb, padding=8)
            nb.add(fr, text=name)
            fn(fr)
        self.msg = tk.StringVar(value='Not connected')
        ttk.Label(self, textvariable=self.msg, relief='sunken', anchor='w').pack(fill='x')
        self.bind('<Escape>', lambda e: self.stop())
        self.after(50, self.poll)

    # ------------------------------------------------------------ helpers
    def val(self, k):
        return float(self.p[k].get())

    def send(self, m):
        if not self.sock:
            self.msg.set('Not connected')
            return False
        try:
            self.sock.sendall((json.dumps(m) + '\n').encode())
            return True
        except OSError:
            self.disconnect()
            return False

    def stop(self):
        self.send({'cmd': 'stop'})

    def setp(self, k, v):
        self.p[k].set(f'{v:.6g}')

    # ------------------------------------------------------------ connection
    def _top(self):
        f = ttk.Frame(self, padding=6)
        f.pack(fill='x')
        self.host = tk.StringVar(value='127.0.0.1')
        self.port = tk.StringVar(value='8765')
        self.ssh_t = tk.StringVar(value='')
        ttk.Label(f, text='Host').pack(side='left')
        ttk.Entry(f, textvariable=self.host, width=12).pack(side='left', padx=3)
        ttk.Label(f, text='Port').pack(side='left')
        ttk.Entry(f, textvariable=self.port, width=6).pack(side='left', padx=3)
        ttk.Label(f, text='SSH (user@ip, optional)').pack(side='left', padx=(10, 0))
        ttk.Entry(f, textvariable=self.ssh_t, width=20).pack(side='left', padx=3)
        self.btn = ttk.Button(f, text='Connect', command=self.connect)
        self.btn.pack(side='left', padx=6)
        tk.Button(f, text='STOP (Esc)', bg='#c62828', fg='white', command=self.stop).pack(side='right')

    def connect(self):
        if self.sock:
            return self.disconnect()
        port = int(self.port.get())
        tgt = self.ssh_t.get().strip()
        if tgt:
            self.ssh = subprocess.Popen(['ssh', '-N', '-o', 'ExitOnForwardFailure=yes',
                                         '-L', f'{port}:127.0.0.1:{port}', tgt])
        s = None
        for _ in range(20 if tgt else 1):
            try:
                s = socket.create_connection((self.host.get(), port), timeout=3)
                break
            except OSError:
                time.sleep(0.5)
        if not s:
            self.msg.set('Could not connect (is robot_calib_server.py running? tunnel open?)')
            return self._kill_ssh()
        s.settimeout(None)
        self.sock = s
        threading.Thread(target=self._reader, args=(s,), daemon=True).start()
        self.btn.config(text='Disconnect')
        self.msg.set('Connected')

    def _kill_ssh(self):
        if self.ssh:
            self.ssh.terminate()
            self.ssh = None

    def disconnect(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self._kill_ssh()
        self.btn.config(text='Connect')
        self.msg.set('Disconnected')

    def _reader(self, s):
        buf = b''
        try:
            while True:
                d = s.recv(65536)
                if not d:
                    break
                buf += d
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    self.q.put(json.loads(line))
        except Exception:  # noqa
            pass
        self.q.put({'type': 'disconnected'})

    def poll(self):
        last = None
        try:
            while True:
                m = self.q.get_nowait()
                if m['type'] == 'state':
                    last = m
                    for e in m.get('events', []):
                        self.event(e)
                elif m['type'] == 'disconnected' and self.sock:
                    self.disconnect()
        except queue.Empty:
            pass
        if last:
            self.live(last)
        self.after(50, self.poll)

    # ------------------------------------------------------------ tab 1
    def _tab_live(self, f):
        rows = [('Roll / Pitch / Yaw  (deg, IMU quaternion)', 'rpy'), ('Accel x y z  (m/s²)', 'acc'),
                ('|accel|  (m/s², should be ~9.81)', 'g'), ('Gyro x y z  (rad/s)', 'gyro'),
                ('Odom x y (m)  yaw (deg)', 'odom'), ('Odom vx (m/s)  wz (rad/s)', 'vel'),
                ('Robot / data status', 'status')]
        self.lv = {}
        for i, (t, k) in enumerate(rows):
            ttk.Label(f, text=t).grid(row=i, column=0, sticky='w', padx=4, pady=2)
            self.lv[k] = tk.StringVar(value='-')
            ttk.Label(f, textvariable=self.lv[k], font=('Courier', 11)).grid(row=i, column=1, sticky='w')
        r = len(rows)
        ttk.Label(f, text='\nAxis check  (ROS REP-103: x = front, y = left, z = up, yaw CCW = +)',
                  font=('TkDefaultFont', 10, 'bold')).grid(row=r, column=0, columnspan=2, sticky='w')
        self.chk = {}
        items = [('flat', 'Robot flat & still on the floor: az close to +9.8'),
                 ('nose', 'Lift the FRONT (nose up): ax must go positive'),
                 ('left', 'Lift the LEFT side: ay must go positive'),
                 ('ccw', 'Turn the robot LEFT / CCW by hand: gz must go positive')]
        for i, (k, t) in enumerate(items):
            v = tk.StringVar(value='☐ ' + t)
            self.chk[k] = (v, t)
            ttk.Label(f, textvariable=v).grid(row=r + 1 + i, column=0, columnspan=2, sticky='w', padx=8)
        self.extv = tk.StringVar()
        ttk.Label(f, textvariable=self.extv, font=('Courier', 10)).grid(row=r + 6, column=0, columnspan=2,
                                                                       sticky='w', padx=8, pady=4)
        ttk.Label(f, text='If a value goes NEGATIVE instead, that axis points the opposite way '
                          '(fix with the IMU rpy in the URDF or by re-mounting).',
                  wraplength=800).grid(row=r + 7, column=0, columnspan=2, sticky='w', padx=8)
        ttk.Button(f, text='Reset checks', command=self._reset_checks).grid(row=r + 8, column=0, sticky='w', pady=6)

    def _reset_checks(self):
        self.ok.clear()
        self.ext = {'ax': [0.0, 0.0], 'ay': [0.0, 0.0], 'gz': [0.0, 0.0]}

    def live(self, st):
        imu, od = st.get('imu'), st.get('odom')
        if imu:
            ax, ay, az = imu['acc']
            gx, gy, gz = imu['gyro']
            rpy = imu['rpy']
            self.lv['rpy'].set('no orientation in message' if not rpy else '  '.join(fmt(v, 1) for v in rpy))
            self.lv['acc'].set('  '.join(fmt(v) for v in (ax, ay, az)))
            self.lv['g'].set(f'{math.sqrt(ax * ax + ay * ay + az * az):.2f}')
            self.lv['gyro'].set('  '.join(fmt(v, 3) for v in (gx, gy, gz)))
            for k, v in (('ax', ax), ('ay', ay), ('gz', gz)):
                self.ext[k][0], self.ext[k][1] = min(self.ext[k][0], v), max(self.ext[k][1], v)
            if az > 8.5 and abs(ax) < 2 and abs(ay) < 2:
                self.ok.add('flat')
            if ax > 1.5:
                self.ok.add('nose')
            if ay > 1.5:
                self.ok.add('left')
            if gz > 0.3:
                self.ok.add('ccw')
            for k, (v, t) in self.chk.items():
                v.set(('☑ ' if k in self.ok else '☐ ') + t)
            e = self.ext
            self.extv.set(f"seen  ax: {e['ax'][0]:+.1f}..{e['ax'][1]:+.1f}   ay: {e['ay'][0]:+.1f}..{e['ay'][1]:+.1f}"
                          f"   gz: {e['gz'][0]:+.2f}..{e['gz'][1]:+.2f}")
        else:
            for k in ('rpy', 'acc', 'g', 'gyro'):
                self.lv[k].set('no IMU data')
        if od:
            self.lv['odom'].set(f"{od['x']:+.3f}  {od['y']:+.3f}   {od['yaw']:+.1f}")
            self.lv['vel'].set(f"{od['vx']:+.3f}  {od['wz']:+.3f}")
        else:
            self.lv['odom'].set('no odom data')
            self.lv['vel'].set('-')
        ages = f"imu age {imu['age']}s  " if imu else ''
        ages += f"odom age {od['age']}s" if od else ''
        self.lv['status'].set(f"{st.get('status')}   {ages}")

    # ------------------------------------------------------------ tab 2
    def _tab_tilt(self, f):
        ttk.Label(f, wraplength=820, text=(
            'Put the robot on its normal flat floor, engine/motors quiet, and do not touch it. The tool averages the '
            'accelerometer to find how much the IMU is slanted (roll/pitch) relative to gravity, and the gyro bias. '
            'Yaw cannot be found from gravity, so it stays 0 unless you set it by hand.')).pack(anchor='w')
        r = ttk.Frame(f)
        r.pack(anchor='w', pady=8)
        self.tilt_secs = tk.StringVar(value='4')
        ttk.Label(r, text='Seconds').pack(side='left')
        ttk.Entry(r, textvariable=self.tilt_secs, width=5).pack(side='left', padx=4)
        ttk.Button(r, text='Measure tilt', command=lambda: self.send(
            {'cmd': 'imu_calib', 'secs': float(self.tilt_secs.get())})).pack(side='left', padx=6)
        self.tilt_out = tk.Text(f, height=12, width=100, font=('Courier', 10))
        self.tilt_out.pack(anchor='w')
        ttk.Button(f, text='Use these values in Parameters tab', command=self._apply_tilt).pack(anchor='w', pady=6)

    def _apply_tilt(self):
        if not self.tilt:
            return
        e = self.tilt
        self.setp('imu_roll_rad', math.radians(e['roll_deg']))
        self.setp('imu_pitch_rad', math.radians(e['pitch_deg']))
        for k, v in zip('xyz', e['gyro_bias']):
            self.setp(f'gyro_bias_{k}', v)
        self.msg.set('Tilt values copied to the Parameters tab')

    # ------------------------------------------------------------ tab 3
    def _tab_wheels(self, f):
        ttk.Label(f, wraplength=850, text=(
            'Uses the values in the Parameters tab as "currently in the robot driver". Clear floor space needed. '
            'Use RAW wheel odometry on the server (--odom-topic). Do the STRAIGHT test first (fixes wheel_radius / '
            'ticks_per_rev), then the SPIN test (fixes wheel_separation).')).pack(anchor='w')
        # straight
        d = ttk.LabelFrame(f, text='A. Straight drive  (wheel radius / ticks per rev)', padding=6)
        d.pack(fill='x', pady=6)
        self.d_dist, self.d_speed, self.d_meas = tk.StringVar(value='1.0'), tk.StringVar(value='0.1'), tk.StringVar()
        r = ttk.Frame(d)
        r.pack(anchor='w')
        for t, v, w in (('Distance (m)', self.d_dist, 6), ('Speed (m/s)', self.d_speed, 6)):
            ttk.Label(r, text=t).pack(side='left')
            ttk.Entry(r, textvariable=v, width=w).pack(side='left', padx=4)
        ttk.Button(r, text='Drive forward', command=lambda: self.send(
            {'cmd': 'drive', 'dist': float(self.d_dist.get()), 'speed': float(self.d_speed.get())})).pack(side='left', padx=6)
        self.d_out = tk.StringVar(value='Mark the start of a wheel on the floor, run, then measure the real distance with a tape.')
        ttk.Label(d, textvariable=self.d_out, wraplength=820).pack(anchor='w', pady=3)
        r2 = ttk.Frame(d)
        r2.pack(anchor='w')
        ttk.Label(r2, text='Measured distance (m)').pack(side='left')
        ttk.Entry(r2, textvariable=self.d_meas, width=8).pack(side='left', padx=4)
        ttk.Button(r2, text='Compute', command=self._calc_drive).pack(side='left')
        self.d_sug = tk.StringVar()
        ttk.Label(d, textvariable=self.d_sug, wraplength=820, font=('Courier', 10)).pack(anchor='w', pady=3)
        r3 = ttk.Frame(d)
        r3.pack(anchor='w')
        self.new_r = self.new_t = None
        ttk.Button(r3, text='Apply new wheel_radius', command=lambda: self._apply('wheel_radius', self.new_r)).pack(side='left')
        ttk.Button(r3, text='Apply new ticks_per_rev', command=lambda: self._apply('ticks_per_rev', self.new_t)).pack(side='left', padx=6)
        # spin
        s = ttk.LabelFrame(f, text='B. Spin in place  (wheel separation) - IMU yaw is the reference', padding=6)
        s.pack(fill='both', expand=True, pady=6)
        self.s_turns, self.s_speed = tk.StringVar(value='1'), tk.StringVar(value='0.4')
        r = ttk.Frame(s)
        r.pack(anchor='w')
        for t, v in (('Turns', self.s_turns), ('Speed (rad/s)', self.s_speed)):
            ttk.Label(r, text=t).pack(side='left')
            ttk.Entry(r, textvariable=v, width=6).pack(side='left', padx=4)
        ttk.Button(r, text='Spin CCW', command=lambda: self._spin(1)).pack(side='left', padx=6)
        ttk.Button(r, text='Spin CW', command=lambda: self._spin(-1)).pack(side='left')
        ttk.Button(r, text='Clear runs', command=self._clear_spin).pack(side='left', padx=6)
        self.s_out = tk.Text(s, height=7, width=100, font=('Courier', 10))
        self.s_out.pack(anchor='w', pady=4)
        self.s_sug = tk.StringVar()
        ttk.Label(s, textvariable=self.s_sug, font=('Courier', 10), wraplength=820).pack(anchor='w')
        self.new_sep = None
        ttk.Button(s, text='Apply new wheel_separation', command=lambda: self._apply('wheel_separation', self.new_sep)).pack(anchor='w', pady=4)

    def _spin(self, sgn):
        self.send({'cmd': 'spin', 'turns': float(self.s_turns.get()), 'speed': sgn * abs(float(self.s_speed.get()))})

    def _clear_spin(self):
        self.spin_runs = []
        self.s_out.delete('1.0', 'end')
        self.s_sug.set('')
        self.new_sep = None

    def _apply(self, key, v):
        if v is None:
            return
        self.setp(key, v)
        if key == 'wheel_separation':
            self._clear_spin()
        self.msg.set(f'{key} = {v:.6g} set in Parameters tab. Put it in your robot driver, restart it, '
                     f'and re-run the test to confirm (ratio should become ~1.00).')

    def _calc_drive(self):
        if not self.drive_res:
            return
        try:
            meas = float(self.d_meas.get())
        except ValueError:
            return
        od = self.drive_res['odom_dist']
        scale = meas / od
        self.new_r = self.val('wheel_radius') * scale
        self.new_t = self.val('ticks_per_rev') / scale
        self.d_sug.set(f'real/odom scale = {scale:.4f}\n'
                       f'  -> wheel_radius   {self.val("wheel_radius"):.5f} -> {self.new_r:.5f}   (if ticks_per_rev is verified)\n'
                       f'  -> ticks_per_rev  {self.val("ticks_per_rev"):.1f} -> {self.new_t:.1f}   (if wheel radius is verified)\n'
                       f'Change only ONE of them.')

    # ------------------------------------------------------------ tab 4
    def _tab_params(self, f):
        ttk.Label(f, text='Values currently in your robot driver / URDF (edit freely). Corrections in the other tabs '
                          'are computed from these.', wraplength=820).grid(row=0, column=0, columnspan=3, sticky='w')
        labels = [('wheel_radius', 'wheel_radius (m)'), ('wheel_separation', 'wheel_separation (m)'),
                  ('ticks_per_rev', 'ticks_per_rev'), ('imu_roll_rad', 'IMU roll offset (rad)'),
                  ('imu_pitch_rad', 'IMU pitch offset (rad)'), ('imu_yaw_rad', 'IMU yaw offset (rad)'),
                  ('gyro_bias_x', 'gyro bias x (rad/s)'), ('gyro_bias_y', 'gyro bias y (rad/s)'),
                  ('gyro_bias_z', 'gyro bias z (rad/s)')]
        for i, (k, t) in enumerate(labels):
            ttk.Label(f, text=t).grid(row=i + 1, column=0, sticky='w', padx=4, pady=2)
            ttk.Entry(f, textvariable=self.p[k], width=14).grid(row=i + 1, column=1, sticky='w')
        b = ttk.Frame(f)
        b.grid(row=11, column=0, columnspan=3, sticky='w', pady=6)
        ttk.Button(b, text='Generate YAML', command=self._gen).pack(side='left')
        ttk.Button(b, text='Save on this PC', command=self._save_local).pack(side='left', padx=6)
        ttk.Button(b, text='Save on robot (~/robot_calibration.yaml)', command=self._save_robot).pack(side='left')
        self.yaml = tk.Text(f, height=16, width=100, font=('Courier', 10))
        self.yaml.grid(row=12, column=0, columnspan=3, sticky='w')

    def _gen(self):
        try:
            g = self.val
            txt = (f"# calibration {time.strftime('%Y-%m-%d %H:%M')}\n"
                   f"wheel_radius: {g('wheel_radius'):.6g}\n"
                   f"wheel_separation: {g('wheel_separation'):.6g}\n"
                   f"ticks_per_rev: {g('ticks_per_rev'):.6g}\n"
                   f"imu:\n  roll_offset_rad: {g('imu_roll_rad'):.6g}\n  pitch_offset_rad: {g('imu_pitch_rad'):.6g}\n"
                   f"  yaw_offset_rad: {g('imu_yaw_rad'):.6g}\n"
                   f"  gyro_bias: [{g('gyro_bias_x'):.6g}, {g('gyro_bias_y'):.6g}, {g('gyro_bias_z'):.6g}]\n"
                   f"# URDF: <joint name=\"imu_joint\" ...> <origin xyz=\"...\" rpy=\"{g('imu_roll_rad'):.5f} "
                   f"{g('imu_pitch_rad'):.5f} {g('imu_yaw_rad'):.5f}\"/>\n")
        except ValueError:
            messagebox.showerror('Error', 'A parameter is not a number')
            return None
        self.yaml.delete('1.0', 'end')
        self.yaml.insert('1.0', txt)
        return txt

    def _save_local(self):
        txt = self._gen()
        if txt:
            p = filedialog.asksaveasfilename(defaultextension='.yaml', initialfile='robot_calibration.yaml')
            if p:
                open(p, 'w').write(txt)

    def _save_robot(self):
        txt = self._gen()
        if txt:
            self.send({'cmd': 'save_yaml', 'text': txt})

    # ------------------------------------------------------------ events from robot
    def event(self, e):
        t = e.get('type')
        if t == 'imu_calib':
            self.tilt = e
            w = '\n!! Robot seemed to move during sampling - repeat.' if e['moving'] else ''
            gerr = abs(e['g'] - 9.81)
            self.tilt_out.delete('1.0', 'end')
            self.tilt_out.insert('1.0', (
                f"samples: {e['n']}     |g| = {e['g']:.3f} m/s² {'(ok)' if gerr < 0.4 else '(off - accel scale/calibration?)'}\n"
                f"IMU roll  = {e['roll_deg']:+.3f} deg  ({math.radians(e['roll_deg']):+.5f} rad)\n"
                f"IMU pitch = {e['pitch_deg']:+.3f} deg  ({math.radians(e['pitch_deg']):+.5f} rad)\n"
                f"gyro bias x y z = {e['gyro_bias'][0]:+.5f} {e['gyro_bias'][1]:+.5f} {e['gyro_bias'][2]:+.5f} rad/s\n\n"
                f"Meaning: with the base level, the IMU is tilted by these angles. Put them in the imu_link joint:\n"
                f"  <origin xyz=\"...\" rpy=\"{math.radians(e['roll_deg']):.5f} {math.radians(e['pitch_deg']):.5f} 0\"/>\n"
                f"(assuming the floor is level).{w}"))
            self.msg.set('IMU tilt measured')
        elif t == 'spin':
            i, o = e['imu_deg'], e['odom_deg']
            if abs(i) < 30:
                return self.msg.set('Spin too small / IMU did not turn - check IMU yaw')
            line = f"IMU {i:+8.1f} deg   odom {o:+8.1f} deg   ratio odom/IMU = {abs(o) / abs(i):.4f}   [{e['src']}]"
            if i * o < 0:
                line += '   !! opposite signs: IMU/odom yaw direction mismatch'
            self.s_out.insert('end', line + '\n')
            self.spin_runs.append(abs(o) / abs(i))
            ratio = sum(self.spin_runs) / len(self.spin_runs)
            self.new_sep = self.val('wheel_separation') * ratio
            self.s_sug.set(f'mean ratio {ratio:.4f} over {len(self.spin_runs)} run(s)  ->  wheel_separation '
                           f'{self.val("wheel_separation"):.5f} -> {self.new_sep:.5f}   '
                           f'(odom > IMU means separation was too small). Run CW and CCW, average.')
        elif t == 'drive':
            self.drive_res = e
            self.d_out.set(f"odom distance {e['odom_dist']:.4f} m   heading change: IMU {e['imu_dyaw_deg']:+.2f} deg, "
                           f"odom {e['odom_dyaw_deg']:+.2f} deg  (IMU drift on a straight line hints at left/right "
                           f"wheel mismatch). Now measure the real distance.")
        elif t in ('info', 'error'):
            self.msg.set(e['msg'])
            if t == 'error':
                messagebox.showwarning('Robot', e['msg'])


if __name__ == '__main__':
    App().mainloop()
