#!/usr/bin/env python3
'''AGV control panel: one window instead of many terminals.

Starts and stops all programs of the lab tasks (on the robot over ssh, and on the PC), shows their
output in tabs, shows the cart angle and the topic rates live, has a STOP button and keyboard
driving (instead of teleop_twist_keyboard).

Start it with   ~/AGV-lab/panel.sh          (lab: real robot)
                ~/AGV-lab/panel.sh --sim    (simulation on this PC only, cannot reach the robot)

The robot programs are started with `ssh pic@<robot> ...`. That needs ssh without a password, set
up once with:   ssh-copy-id pic@10.8.134.125

Safety rules built in (from WORKLOG.md):
- only one controller (control_line / control_point_odom) at a time: starting one stops the other;
- localisation_gps and set_odom_frame both place the odom frame: starting one stops the other;
- agv: only one at a time; "Restart" = odometry back to 0;
- recordings get a new file name every time (never overwritten).
'''
import os
import re
import signal
import subprocess
import sys
import threading
import time
import queue
import tkinter as tk
from tkinter import ttk, messagebox

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from amsagv.ams import qos_sensor, qos_cmd

ROBOT = os.environ.get('AGV_ROBOT', 'pic@10.8.134.125')
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REC_DIR = os.path.join(REPO, 'recordings')
SIM = '--sim' in sys.argv
NS = os.environ.get('ROS_NAMESPACE', '').strip()
if NS in ('', '/'):
    NS = ''
ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
MAX_LOG_LINES = 600

# teleop_twist_keyboard layout: key -> (v sign, w sign)
DRIVE_KEYS = {
    'u': (1, 1), 'i': (1, 0), 'o': (1, -1),
    'j': (0, 1), 'k': (0, 0), 'l': (0, -1),
    'm': (-1, -1), ',': (-1, 0), '.': (-1, 1),
}
ARROWS = {'Up': 'i', 'Down': ',', 'Left': 'j', 'Right': 'l', 'space': 'k'}



def ros_run(exe, params=()):
    '''Command for a node of the amsagv package on the PC, in our namespace.'''
    cmd = ['ros2', 'run', 'amsagv', exe, '--ros-args']
    if NS:
        cmd += ['-r', f'__ns:={NS}']
    for name, value in params:
        cmd += ['-p', f'{name}:={value}']
    return cmd



class Proc(object):
    '''One program: started locally or on the robot (ssh), output collected into a queue.'''

    def __init__(self, key, title, remote=False):
        self.key, self.title, self.remote = key, title, remote
        self.p = None
        self.stopping = False

    @property
    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, cmd, out):
        env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
        if self.remote:
            remote_cmd = ' '.join(cmd)
            # -tt: the remote program gets a terminal, so Ctrl+C (sent as a byte) stops it cleanly,
            # and it is also stopped (SIGHUP) if the connection breaks.
            cmd = ['ssh', '-tt', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', ROBOT,
                   f"bash -c 'source ~/ros/setup.bash >/dev/null && exec {remote_cmd}'"]
        out.put((self.key, '$ ' + ' '.join(cmd)))
        self.stopping = False
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, env=env, start_new_session=True)
        threading.Thread(target=self._read, args=(self.p, out), daemon=True).start()

    def _read(self, p, out):
        for raw in iter(p.stdout.readline, b''):
            line = ANSI.sub('', raw.decode(errors='replace')).replace('\r', '').rstrip('\n')
            if line:
                out.put((self.key, line))
        code = p.wait()
        out.put((self.key, f'[{self.title} ended, exit code {code}]'))

    def stop(self):
        '''Like Ctrl+C. Escalates to terminate/kill if the program does not end.'''
        if not self.running:
            return
        self.stopping = True
        p = self.p
        try:
            if self.remote:
                p.stdin.write(b'\x03')
                p.stdin.flush()
            else:
                os.killpg(p.pid, signal.SIGINT)
        except (OSError, ValueError):
            pass

        def escalate():
            for sig, wait in ((signal.SIGTERM, 6.0), (signal.SIGKILL, 3.0)):
                try:
                    p.wait(timeout=wait)
                    return
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(p.pid, sig)
                    except OSError:
                        return
        threading.Thread(target=escalate, daemon=True).start()

    def wait_stopped(self, timeout=10.0):
        if self.p is not None:
            try:
                self.p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                pass



class RosLink(object):
    '''Small ROS node inside the panel: cmd_vel for driving/STOP, odom/gps rates and the cart angle.'''

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('agv_panel', namespace=NS or '/')
        self.pub_cmd = self.node.create_publisher(Twist, 'cmd_vel', qos_cmd)
        self.lock = threading.Lock()
        self.stamps = {'odom': [], 'gps': [], 'estimate': []}
        self.gamma = None
        self.node.create_subscription(Odometry, 'odom', self._odom, qos_sensor)
        self.node.create_subscription(PointStamped, 'gps', lambda m: self._tick('gps'), qos_sensor)
        self.node.create_subscription(Odometry, 'estimate', lambda m: self._tick('estimate'), qos_sensor)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    def _tick(self, name):
        with self.lock:
            self.stamps[name].append(time.monotonic())

    def _odom(self, msg):
        self.gamma = msg.pose.pose.position.z
        self._tick('odom')

    def rates(self):
        now = time.monotonic()
        with self.lock:
            for name in self.stamps:
                self.stamps[name] = [t for t in self.stamps[name] if now - t < 2.0]
            return {name: len(s)/2.0 for name, s in self.stamps.items()}

    def drive(self, v, w, repeat=1):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        for _ in range(repeat):
            self.pub_cmd.publish(msg)

    def close(self):
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass



class Panel(object):

    def __init__(self, root):
        self.root = root
        self.out = queue.Queue()
        self.ros = RosLink()
        self.last_h = None
        # Every program's output is also saved: recordings/logs/<date>/<time>_<program>.log
        self.log_dir = os.path.join(REC_DIR, 'logs', time.strftime('%Y-%m-%d'))
        os.makedirs(self.log_dir, exist_ok=True)
        self.log_files = {}
        root.title(f'AGV panel  ({"SIMULATION, local only" if SIM else ROBOT}, namespace {NS or "/"})')

        self.procs = {}
        for key, title, remote in [
                ('agv', 'agv', not SIM), ('tag_reader', 'tag_reader', not SIM), ('front', 'front', not SIM),
                ('rviz', 'RViz', False), ('set_odom_frame', 'set_odom_frame', False),
                ('controller', 'controller', False), ('path_planning', 'path_planning', False),
                ('display', 'display', False), ('localisation', 'localisation_gps', False),
                ('record', 'recording', False)]:
            self.procs[key] = Proc(key, title, remote)
        self.buttons = {}

        self._build()
        self.log('panel', __doc__.strip().split('\n\n')[0])
        if SIM:
            self.log('panel', 'SIMULATION: "agv" starts sim_path_agv on this PC (fake line + tags, no odometry/GPS).')
        else:
            self.log('panel', f'Robot programs run on {ROBOT} over ssh. Press "Check robot" first.')
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        root.bind_all('<Key>', self.on_key)
        self.root.after(100, self.poll)

    # ---------- layout ----------

    def _build(self):
        r = self.root
        r.columnconfigure(0, weight=1)
        r.rowconfigure(2, weight=1)

        # Top: STOP + status
        top = ttk.Frame(r, padding=4)
        top.grid(row=0, column=0, sticky='ew')
        tk.Button(top, text='STOP ROBOT\n(Esc)', bg='#d22', fg='white', activebackground='#f44',
                  font=('TkDefaultFont', 14, 'bold'), width=12, command=self.stop_robot).pack(side='left', padx=4)
        self.status = ttk.Label(top, text='', font=('TkFixedFont', 12))
        self.status.pack(side='left', padx=10)
        ttk.Button(top, text='Stop all PC programs', command=self.stop_all_pc).pack(side='right', padx=4)

        mid = ttk.Frame(r, padding=4)
        mid.grid(row=1, column=0, sticky='ew')

        # Robot
        f = ttk.LabelFrame(mid, text='Robot', padding=4)
        f.grid(row=0, column=0, sticky='nsew', padx=3)
        ttk.Button(f, text='Check robot', command=self.check_robot).grid(row=0, column=0, columnspan=2, sticky='ew')
        ttk.Label(f, text='heading_offset').grid(row=1, column=0, sticky='w')
        self.heading = tk.StringVar(value='1749')
        ttk.Entry(f, textvariable=self.heading, width=7).grid(row=1, column=1, sticky='w')
        self._toggle(f, 'agv', self.start_agv).grid(row=2, column=0, sticky='ew')
        ttk.Button(f, text='Restart (odom = 0)', command=self.restart_agv).grid(row=2, column=1, sticky='ew')
        ttk.Button(f, text='Cart is straight: use current H', command=self.use_current_h).grid(row=3, column=0, columnspan=2, sticky='ew')
        self._toggle(f, 'tag_reader', lambda: self.start_simple('tag_reader', 'tag_reader')).grid(row=4, column=0, sticky='ew')
        self._toggle(f, 'front', lambda: self.start_simple('front', 'front')).grid(row=4, column=1, sticky='ew')

        # Drive
        f = ttk.LabelFrame(mid, text='Drive (keys u i o / j k l / m , .  or arrows, space = stop)', padding=4)
        f.grid(row=0, column=1, sticky='nsew', padx=3)
        labels = [('u', '↖'), ('i', '↑'), ('o', '↗'), ('j', '↺'), ('k', '■'), ('l', '↻'), ('m', '↙'), (',', '↓'), ('.', '↘')]
        for n, (key, sym) in enumerate(labels):
            ttk.Button(f, text=f'{sym} {key}', width=5, command=lambda k=key: self.drive_key(k)).grid(row=n//3, column=n % 3)
        self.v = tk.StringVar(value='0.10')
        self.w = tk.StringVar(value='1.0')
        ttk.Label(f, text='v [m/s]').grid(row=0, column=3, sticky='e')
        ttk.Entry(f, textvariable=self.v, width=5).grid(row=0, column=4)
        ttk.Label(f, text='w [rad/s]').grid(row=1, column=3, sticky='e')
        ttk.Entry(f, textvariable=self.w, width=5).grid(row=1, column=4)

        # Tasks
        tasks = ttk.Notebook(mid)
        tasks.grid(row=0, column=2, sticky='nsew', padx=3)
        mid.columnconfigure(2, weight=1)

        t = ttk.Frame(tasks, padding=4)
        tasks.add(t, text='1 Odometry')
        self._toggle(t, 'rviz', lambda: self.start_cmd('rviz', ['ros2', 'launch', 'amsagv', 'rviz.launch.xml'])).grid(row=0, column=0, sticky='ew')
        self._toggle(t, 'set_odom_frame', self.start_set_odom_frame).grid(row=0, column=1, sticky='ew')
        ttk.Label(t, text='After every agv (re)start: in RViz untick+tick Odometry,\n'
                          'then "2D Pose Estimate" on our (cyan) robot. Drive with the keys.').grid(row=1, column=0, columnspan=3, sticky='w')
        self.rec_name = tk.StringVar(value='line')
        ttk.Label(t, text='Recording name').grid(row=2, column=0, sticky='w')
        ttk.Entry(t, textvariable=self.rec_name, width=10).grid(row=2, column=1, sticky='w')
        self._toggle(t, 'record', self.start_record).grid(row=3, column=0, columnspan=2, sticky='ew')
        ttk.Label(t, text='Recording = odometry vs camera. Stop it to see the errors.').grid(row=4, column=0, columnspan=3, sticky='w')

        t = ttk.Frame(tasks, padding=4)
        tasks.add(t, text='2 Line / point')
        ttk.Label(t, text='mode').grid(row=0, column=0, sticky='w')
        self.mode = tk.StringVar(value='left')
        ttk.Combobox(t, textvariable=self.mode, values=['center', 'left', 'right'], width=7, state='readonly').grid(row=0, column=1, sticky='w')
        ttk.Label(t, text='v').grid(row=0, column=2, sticky='e')
        self.line_v = tk.StringVar(value='0.10')
        ttk.Entry(t, textvariable=self.line_v, width=5).grid(row=0, column=3, sticky='w')
        ttk.Button(t, text='Follow the line', command=self.start_line).grid(row=0, column=4, sticky='ew')
        self.x_ref, self.y_ref, self.phi_ref = tk.StringVar(value='0.5'), tk.StringVar(value='0.2'), tk.StringVar(value='')
        for col, (name, var) in enumerate([('x', self.x_ref), ('y', self.y_ref), ('phi° (empty = point)', self.phi_ref)]):
            ttk.Label(t, text=name).grid(row=1, column=2*col, sticky='e')
            ttk.Entry(t, textvariable=var, width=6).grid(row=1, column=2*col+1, sticky='w')
        ttk.Button(t, text='Drive to point / pose', command=self.start_point).grid(row=2, column=0, columnspan=3, sticky='ew')
        self.points = tk.StringVar(value='0.42, 0.15, 0.72, -0.15')
        ttk.Label(t, text='points x1,y1,x2,y2,..').grid(row=3, column=0, columnspan=2, sticky='w')
        ttk.Entry(t, textvariable=self.points, width=24).grid(row=3, column=2, columnspan=3, sticky='w')
        ttk.Button(t, text='Drive through points', command=self.start_points).grid(row=4, column=0, columnspan=3, sticky='ew')
        ttk.Label(t, text='Point/pose: press "Restart (odom = 0)" first (coordinates are from the start pose).').grid(row=5, column=0, columnspan=6, sticky='w')

        t = ttk.Frame(tasks, padding=4)
        tasks.add(t, text='3 Path')
        ttk.Button(t, text='Start Task 3 (tag_reader, front, path_planning, control_line, display)',
                   command=self.start_task3).grid(row=0, column=0, columnspan=3, sticky='ew')
        self._toggle(t, 'path_planning', lambda: self.start_cmd('path_planning', ros_run('path_planning'))).grid(row=1, column=0, sticky='ew')
        self._toggle(t, 'display', lambda: self.start_cmd('display', ros_run('display'))).grid(row=1, column=1, sticky='ew')
        ttk.Button(t, text='control_line (path)', command=self.start_path_follow).grid(row=1, column=2, sticky='ew')
        ttk.Label(t, text='Robot on the line before the start tag. In display: RIGHT click = start, then\n'
                          'LEFT click = goal. After "GOAL tag X reached" only left-click the next goal.').grid(row=2, column=0, columnspan=3, sticky='w')

        t = ttk.Frame(tasks, padding=4)
        tasks.add(t, text='4 EKF')
        ttk.Label(t, text='phi_init° (empty = find it after 0.5 m)').grid(row=0, column=0, sticky='w')
        self.phi_init = tk.StringVar(value='')
        ttk.Entry(t, textvariable=self.phi_init, width=6).grid(row=0, column=1, sticky='w')
        self.use_gps = tk.BooleanVar(value=True)
        ttk.Checkbutton(t, text='use GPS (off = odometry only)', variable=self.use_gps).grid(row=0, column=2, sticky='w')
        self._toggle(t, 'localisation', self.start_localisation).grid(row=1, column=0, columnspan=2, sticky='ew')
        ttk.Label(t, text='Order: start agv (or Restart) FIRST, then localisation_gps, then drive\n'
                          '(keys or "Follow the line"). Stops set_odom_frame (both move the odom frame).\n'
                          'RViz: tick "Estimate".').grid(row=2, column=0, columnspan=3, sticky='w')

        ttk.Label(mid, text='Controller:').grid(row=1, column=0, sticky='e')
        self._toggle(mid, 'controller', None).grid(row=1, column=1, sticky='ew')

        # Logs
        self.logs = ttk.Notebook(r)
        self.logs.grid(row=2, column=0, sticky='nsew', padx=4, pady=4)
        self.texts, self.tabs = {}, {}
        for key in ['panel'] + list(self.procs):
            frame = ttk.Frame(self.logs)
            text = tk.Text(frame, height=18, wrap='none', font=('TkFixedFont', 10))
            sb = ttk.Scrollbar(frame, command=text.yview)
            text.configure(yscrollcommand=sb.set)
            sb.pack(side='right', fill='y')
            text.pack(side='left', fill='both', expand=True)
            # Logs are read-only: keys typed there drive the robot instead (Ctrl+C still copies)
            text.bind('<Key>', lambda e: None if e.state & 0x4 else (self.on_key(e), 'break')[1])
            self.logs.add(frame, text=self.procs[key].title if key in self.procs else 'panel')
            self.texts[key], self.tabs[key] = text, frame

    def _toggle(self, parent, key, start_fn):
        '''Start/Stop button for one program (start_fn None: stop only).'''
        def press():
            if self.procs[key].running:
                self.procs[key].stop()
            elif start_fn is not None:
                start_fn()
        b = tk.Button(parent, command=press, width=16)
        self.buttons[key] = b
        return b

    # ---------- helpers ----------

    def log(self, key, line):
        text = self.texts[key]
        at_end = text.yview()[1] > 0.999
        text.insert('end', line + '\n')
        n = int(text.index('end-1c').split('.')[0])
        if n > MAX_LOG_LINES:
            text.delete('1.0', f'{n - MAX_LOG_LINES}.0')
        if at_end:
            text.see('end')

    def save_line(self, key, line):
        if line.startswith('$ '):   # a program (re)starts -> new log file
            f = self.log_files.pop(key, None)
            if f:
                f.close()
        f = self.log_files.get(key)
        if f is None:
            name = re.sub(r'[^\w-]', '_', self.procs[key].title if key in self.procs else key)
            f = open(os.path.join(self.log_dir, f'{time.strftime("%H%M%S")}_{name}.log'), 'a', buffering=1)
            self.log_files[key] = f
        f.write(f'{time.time():.3f} {line}\n')

    def show(self, key):
        self.logs.select(self.tabs[key])

    def num(self, var, name):
        try:
            return float(var.get().replace(',', '.'))
        except ValueError:
            messagebox.showerror('AGV panel', f'{name}: "{var.get()}" is not a number')
            raise

    def start_cmd(self, key, cmd):
        proc = self.procs[key]
        if proc.running:
            self.log('panel', f'{proc.title} is already running')
            return
        try:
            proc.start(cmd, self.out)
        except OSError as e:
            self.log('panel', f'Could not start {proc.title}: {e}')
        self.show(key)

    def start_simple(self, key, exe):
        if SIM:
            self.log('panel', f'Simulation: {exe} is not needed (sim_path_agv fakes the tags)')
            return
        self.start_cmd(key, ['ros2', 'run', 'amsagv', exe] + (['--ros-args', '-r', f'__ns:={NS}'] if NS else []))

    def replace(self, key, cmd, label):
        '''Start a program in a slot, stopping what runs there first (e.g. only one controller).'''
        proc = self.procs[key]
        if proc.running:
            self.log('panel', f'Stopping the running {proc.title} first')
            proc.stop()
            proc.wait_stopped()
        proc.title = label
        self.logs.tab(self.tabs[key], text=label)
        self.start_cmd(key, cmd)

    # ---------- robot ----------

    def check_robot(self):
        if SIM:
            self.log('panel', 'Simulation: no robot.')
            return
        self.show('panel')
        self.log('panel', f'Checking {ROBOT} ...')

        def run():
            try:
                r = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', ROBOT,
                                    'cd ~/ros && git rev-parse --abbrev-ref HEAD && git log --oneline -1 && '
                                    'echo "--- amsagv programs running on the robot:" && '
                                    '(pgrep -af lib/amsagv || echo none)'],
                                   capture_output=True, text=True, timeout=15)
                msg = (r.stdout + r.stderr).strip()
                if r.returncode != 0 and 'Permission denied' in msg:
                    msg += (f'\n>>> ssh needs a password. Run once in a terminal:  ssh-copy-id {ROBOT}'
                            '\n    (enter the robot password), then press "Check robot" again.')
            except subprocess.TimeoutExpired:
                msg = 'Robot did not answer (switched on? same network?)'
            self.out.put(('panel', msg))
        threading.Thread(target=run, daemon=True).start()

    def agv_cmd(self):
        if SIM:
            return ros_run('sim_path_agv')
        h = int(self.num(self.heading, 'heading_offset'))
        return ['ros2', 'run', 'amsagv', 'agv', '--ros-args'] + (['-r', f'__ns:={NS}'] if NS else []) + \
               ['-p', f'heading_offset:={h}']

    def start_agv(self):
        self.start_cmd('agv', self.agv_cmd())

    def restart_agv(self):
        self.log('panel', 'Restarting agv (odometry = 0). In RViz: untick+tick Odometry, 2D Pose Estimate.')
        self.replace('agv', self.agv_cmd(), 'agv')

    def use_current_h(self):
        if self.last_h is None:
            messagebox.showinfo('AGV panel', 'No "enc: ... H=" line from agv yet. Start agv first.')
            return
        if not messagebox.askyesno('AGV panel', f'Is the front cart straight now?\n\n'
                                   f'Then heading_offset = {self.last_h} and agv restarts.'):
            return
        self.heading.set(str(self.last_h))
        self.restart_agv()

    # ---------- driving ----------

    def drive_key(self, key):
        sv, sw = DRIVE_KEYS[key]
        try:
            v, w = sv*self.num(self.v, 'v'), sw*self.num(self.w, 'w')
        except ValueError:
            return
        if self.procs['controller'].running and key != 'k':
            self.log('panel', 'A controller is running: stop it first (STOP or the controller button).')
            self.show('panel')
            return
        self.ros.drive(v, w)

    def on_key(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Combobox)):
            return
        if event.keysym == 'Escape':
            self.stop_robot()
            return
        key = ARROWS.get(event.keysym, event.char)
        if key in DRIVE_KEYS:
            self.drive_key(key)

    def stop_robot(self):
        self.procs['controller'].stop()
        self.ros.drive(0.0, 0.0, repeat=5)
        self.root.after(300, lambda: self.ros.drive(0.0, 0.0, repeat=5))
        self.log('panel', 'STOP: controller stopped, zero velocity sent')

    # ---------- tasks ----------

    def start_set_odom_frame(self):
        if self.procs['localisation'].running:
            self.log('panel', 'Stopping localisation_gps (it also moves the odom frame)')
            self.procs['localisation'].stop()
        self.start_cmd('set_odom_frame', ros_run('set_odom_frame'))

    def start_localisation(self):
        if self.procs['set_odom_frame'].running:
            self.log('panel', 'Stopping set_odom_frame (localisation_gps moves the odom frame itself)')
            self.procs['set_odom_frame'].stop()
        params = []
        if self.phi_init.get().strip():
            try:
                params.append(('phi_init', self.num(self.phi_init, 'phi_init')))
            except ValueError:
                return
        if not self.use_gps.get():
            params.append(('use_gps', 'false'))
            if not self.phi_init.get().strip():
                messagebox.showinfo('AGV panel', 'Odometry only: the start pose is still taken from the GPS fit '
                                    'after 0.5 m, then GPS is no longer used.')
        if self.ros.rates()['odom'] < 1.0:
            self.log('panel', 'Warning: no odometry arriving. Is agv running?')
        self.start_cmd('localisation', ros_run('localisation_gps', params))

    def start_record(self):
        os.makedirs(REC_DIR, exist_ok=True)
        name = re.sub(r'[^\w-]', '_', self.rec_name.get().strip() or 'rec')
        path = os.path.join(REC_DIR, f'{name}_{time.strftime("%m%d_%H%M%S")}.csv')
        self.start_cmd('record', [sys.executable, os.path.join(REPO, 'tools', 'odom_calib.py'), 'record', path])

    def start_line(self):
        try:
            v = self.num(self.line_v, 'v')
        except ValueError:
            return
        self.replace('controller', ros_run('control_line', [('wait_path', 'false'), ('mode', self.mode.get()), ('v', v)]),
                     f'control_line {self.mode.get()}')

    def start_path_follow(self):
        self.replace('controller', ros_run('control_line'), 'control_line path')

    def start_point(self):
        try:
            params = [('x_ref', self.num(self.x_ref, 'x')), ('y_ref', self.num(self.y_ref, 'y'))]
            if self.phi_ref.get().strip():
                params.append(('phi_ref', self.num(self.phi_ref, 'phi')))
        except ValueError:
            return
        self.replace('controller', ros_run('control_point_odom', params),
                     'control_point_odom ' + ('pose' if len(params) == 3 else 'point'))

    def start_points(self):
        try:
            values = [float(s) for s in re.split(r'[\s,;]+', self.points.get().strip()) if s]
        except ValueError:
            messagebox.showerror('AGV panel', 'points: numbers separated by commas')
            return
        if len(values) < 2 or len(values) % 2:
            messagebox.showerror('AGV panel', 'points: pairs x, y')
            return
        self.replace('controller', ros_run('control_point_odom', [('points', '[' + ', '.join(str(v) for v in values) + ']')]),
                     'control_point_odom points')

    def start_task3(self):
        if not SIM:
            for key in ('tag_reader', 'front'):
                if not self.procs[key].running:
                    self.start_simple(key, key)
        for key in ('path_planning', 'display'):
            if not self.procs[key].running:
                self.start_cmd(key, ros_run(key))
        self.start_path_follow()

    # ---------- stopping ----------

    def stop_all_pc(self):
        self.stop_robot()
        for proc in self.procs.values():
            if not proc.remote:
                proc.stop()

    def on_close(self):
        running = [p.title for p in self.procs.values() if p.running]
        if running and not messagebox.askyesno('AGV panel', 'Stop everything and close?\n\nRunning: ' + ', '.join(running)):
            return
        self.ros.drive(0.0, 0.0, repeat=5)
        for proc in self.procs.values():
            proc.stop()
        for proc in self.procs.values():
            proc.wait_stopped(timeout=8.0)
        self.ros.close()
        self.root.destroy()

    # ---------- periodic update ----------

    def poll(self):
        try:
            while True:
                key, line = self.out.get_nowait()
                if key == 'agv':
                    m = re.search(r'H=\s*(-?\d+)', line)
                    if m:
                        self.last_h = int(m.group(1))
                self.log(key, line)
                self.save_line(key, line)
        except queue.Empty:
            pass

        for key, b in self.buttons.items():
            proc = self.procs[key]
            if proc.running:
                b.configure(text=f'■ Stop {proc.title}', bg='#9d9')
            else:
                b.configure(text=f'▶ {proc.title}' if key != 'controller' else '(no controller)', bg='#ddd')
        for key, proc in self.procs.items():
            self.logs.tab(self.tabs[key], text=('● ' if proc.running else '') + proc.title)

        rates = self.ros.rates()
        g = self.ros.gamma
        gamma_txt = 'gamma   ---  ' if g is None or rates['odom'] == 0 else f'gamma {g*57.29578:+6.1f}°'
        h_txt = f'H={self.last_h}' if self.last_h is not None else 'H=?'
        self.status.configure(text=f'{gamma_txt} {h_txt}   odom {rates["odom"]:4.0f} Hz   '
                                   f'gps {rates["gps"]:3.1f} Hz   estimate {rates["estimate"]:4.0f} Hz')
        self.root.after(200, self.poll)



def main():
    root = tk.Tk()
    Panel(root)
    root.mainloop()


if __name__ == '__main__':
    main()
