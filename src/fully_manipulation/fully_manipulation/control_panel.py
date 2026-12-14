"""Operator Tkinter control panel for 5-DOF manipulator tracking, grasping, and 360° transport."""

import os
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Callable, List

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger


class ControlPanelNode(Node):
    """ROS 2 client node backing the Tkinter operator control panel."""

    def __init__(self) -> None:
        super().__init__('manipulator_control_panel')
        self.on_status_cb: Callable[[str], None] = lambda _: None
        self.on_state_cb: Callable[[str], None] = lambda _: None
        self.on_cube_cb: Callable[[str], None] = lambda _: None
        self.on_contact_cb: Callable[[str], None] = lambda _: None
        self.on_gripper_cb: Callable[[str], None] = lambda _: None
        self.on_progress_cb: Callable[[float], None] = lambda _: None

        self._last_cube_rx = 0.0
        self.create_subscription(String, '/pick_and_place/status', lambda m: self.on_status_cb(m.data), 10)
        self.create_subscription(String, '/pick_and_place/state', lambda m: self.on_state_cb(m.data), 10)
        self.create_subscription(String, '/grasp_detector/contacts', lambda m: self.on_contact_cb(m.data), 10)
        self.create_subscription(Float32, '/pick_and_place/circular_progress', lambda m: self.on_progress_cb(m.data), 10)
        self.create_subscription(PoseStamped, '/object_tracker/object_pose', self._on_cube_pose, 10)
        self.create_subscription(String, '/object_tracker/status', self._on_tracker_status, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self._param_cli = self.create_client(SetParameters, '/pick_and_place_node/set_parameters')

    def _on_cube_pose(self, msg: PoseStamped) -> None:
        self._last_cube_rx = time.monotonic()
        p = msg.pose.position
        self.on_cube_cb(f'X={p.x:.4f}, Y={p.y:.4f}, Z={p.z:.4f} (live)')

    def _on_tracker_status(self, msg: String) -> None:
        if msg.data.startswith(('STOPPED', 'MISSING', 'STALE')) or (time.monotonic() - self._last_cube_rx) > 1.5:
            self.on_cube_cb(msg.data)

    def _on_js(self, msg: JointState) -> None:
        m = dict(zip(msg.name, msg.position))
        if 'gripper_gear_1_joint' in m:
            g = float(m['gripper_gear_1_joint'])
            tag = 'OPEN' if g > 0.45 else ('CLOSED' if g < 0.25 else 'MID')
            self.on_gripper_cb(f'{tag} ({g:.3f} rad)')

    def call_trigger(self, srv_name: str, done_cb) -> None:
        cli = self.create_client(Trigger, srv_name)
        if not cli.wait_for_service(timeout_sec=2.0):
            done_cb(False, f'Service {srv_name} unavailable. Start manipulation launch first.')
            return
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(
            lambda f: done_cb(f.result().success, f.result().message)
            if f.result() is not None
            else done_cb(False, 'Service call failed')
        )

    def set_manipulation_params(
        self,
        place_xyz: List[float],
        radius: float,
        height: float,
        speed: float,
        clockwise: bool,
        enable_circular: bool = True,
    ) -> None:
        if not self._param_cli.wait_for_service(timeout_sec=1.5):
            return
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='place_position',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=[float(v) for v in place_xyz],
                ),
            ),
            Parameter(
                name='circular_radius',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(radius)),
            ),
            Parameter(
                name='circular_height',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(height)),
            ),
            Parameter(
                name='circular_speed',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(speed)),
            ),
            Parameter(
                name='circular_clockwise',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(clockwise)),
            ),
            Parameter(
                name='enable_circular_transport',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(enable_circular)),
            ),
        ]
        self._param_cli.call_async(req)


class ManipulatorGUI:
    """Desktop panel displaying live telemetry and driving tracking, grasp, circular transport, and place."""

    def __init__(self, ros_node: ControlPanelNode) -> None:
        self.node = ros_node
        self.ws_dir = os.path.expanduser('~/arm_ws')
        self.root = tk.Tk()
        self.root.title('5-DOF Manipulator Control & Telemetry Panel')
        self.root.geometry('520x700')

        self.state_var = tk.StringVar(value='IDLE')
        self.cube_var = tk.StringVar(value='Waiting for /object_tracker/object_pose...')
        self.gripper_var = tk.StringVar(value='Unknown')
        self.contact_var = tk.StringVar(value='F1:NONE | F2:NONE | IDLE')
        self.progress_var = tk.DoubleVar(value=0.0)
        self.progress_lbl = tk.StringVar(value='0.0 %')
        self.status_var = tk.StringVar(value='Ready')

        self.node.on_status_cb = lambda t: self.root.after(0, self.status_var.set, t)
        self.node.on_state_cb = lambda t: self.root.after(0, self.state_var.set, t)
        self.node.on_cube_cb = lambda t: self.root.after(0, self.cube_var.set, t)
        self.node.on_gripper_cb = lambda t: self.root.after(0, self.gripper_var.set, t)
        self.node.on_contact_cb = lambda t: self.root.after(0, self.contact_var.set, t)
        self.node.on_progress_cb = lambda v: self.root.after(0, self._set_progress, v)

        frame = ttk.Frame(self.root, padding=10)
        frame.pack(fill=tk.BOTH, expand=True)

        # System launch
        ttk.Label(frame, text='System Launch', font=('Sans', 10, 'bold')).pack(anchor='w')
        row0 = ttk.Frame(frame)
        row0.pack(fill='x', pady=3)
        ttk.Button(row0, text='Start Simulation', command=lambda: self._run_script('start_simulation.sh')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row0, text='Start MoveIt', command=lambda: self._run_script('start_moveit.sh')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row0, text='Stop All', command=lambda: self._run_script('stop_all.sh')).pack(side='left', expand=True, fill='x', padx=2)

        # Live Object Tracking
        ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=6)
        ttk.Label(frame, text='Live Object Tracking', font=('Sans', 10, 'bold')).pack(anchor='w')
        row_trk = ttk.Frame(frame)
        row_trk.pack(fill='x', pady=3)
        ttk.Button(row_trk, text='Start Tracking', command=lambda: self._trigger('/object_tracker/start')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row_trk, text='Stop Tracking', command=lambda: self._trigger('/object_tracker/stop')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row_trk, text='Refresh Target', command=lambda: self._trigger('/object_tracker/refresh')).pack(side='left', expand=True, fill='x', padx=2)

        # Manual Controls
        ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=6)
        ttk.Label(frame, text='Manual Controls & Scene', font=('Sans', 10, 'bold')).pack(anchor='w')
        row1 = ttk.Frame(frame)
        row1.pack(fill='x', pady=3)
        ttk.Button(row1, text='Return Home', command=lambda: self._trigger('/pick_and_place/home')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row1, text='Open Gripper', command=lambda: self._trigger('/pick_and_place/open_gripper')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row1, text='Close Gripper', command=lambda: self._trigger('/pick_and_place/close_gripper')).pack(side='left', expand=True, fill='x', padx=2)
        row_obs = ttk.Frame(frame)
        row_obs.pack(fill='x', pady=3)
        ttk.Button(row_obs, text='Add Obstacle', command=lambda: self._trigger('/pick_and_place/add_obstacle')).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row_obs, text='Remove Obstacle', command=lambda: self._trigger('/pick_and_place/remove_obstacle')).pack(side='left', expand=True, fill='x', padx=2)

        # Placement & Circular Parameters
        ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=6)
        ttk.Label(frame, text='Placement & Circular Trajectory Config', font=('Sans', 10, 'bold')).pack(anchor='w')
        grid = ttk.Frame(frame)
        grid.pack(fill='x', pady=4)
        self.place_vars = [tk.StringVar(value='0.00'), tk.StringVar(value='0.22'), tk.StringVar(value='0.02')]
        ttk.Label(grid, text='Place XYZ (m):').grid(row=0, column=0, sticky='w', padx=3)
        for c in range(3):
            ttk.Entry(grid, textvariable=self.place_vars[c], width=8).grid(row=0, column=c + 1, padx=3, pady=2)

        self.radius_var = tk.StringVar(value='0.19')
        self.height_var = tk.StringVar(value='0.085')
        self.speed_var = tk.StringVar(value='0.5')
        self.dir_var = tk.StringVar(value='Anticlockwise')
        ttk.Label(grid, text='Radius (m):').grid(row=1, column=0, sticky='w', padx=3)
        ttk.Entry(grid, textvariable=self.radius_var, width=8).grid(row=1, column=1, padx=3, pady=2)
        ttk.Label(grid, text='Height (m):').grid(row=1, column=2, sticky='w', padx=3)
        ttk.Entry(grid, textvariable=self.height_var, width=8).grid(row=1, column=3, padx=3, pady=2)
        ttk.Label(grid, text='Speed (0.1-1):').grid(row=2, column=0, sticky='w', padx=3)
        ttk.Entry(grid, textvariable=self.speed_var, width=8).grid(row=2, column=1, padx=3, pady=2)
        ttk.Label(grid, text='Direction:').grid(row=2, column=2, sticky='w', padx=3)
        ttk.Combobox(grid, textvariable=self.dir_var, values=['Anticlockwise', 'Clockwise'], state='readonly', width=12).grid(row=2, column=3, padx=3, pady=2)

        # Manipulation Execution
        ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=6)
        ttk.Label(frame, text='Manipulation Operations', font=('Sans', 10, 'bold')).pack(anchor='w')
        row_act1 = ttk.Frame(frame)
        row_act1.pack(fill='x', pady=3)
        ttk.Button(row_act1, text='Start Grasp Only', command=lambda: self._start_op('/pick_and_place/grasp_only', False)).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row_act1, text='Start Pick-and-Place', command=lambda: self._start_op('/pick_and_place/run', False)).pack(side='left', expand=True, fill='x', padx=2)
        row_act2 = ttk.Frame(frame)
        row_act2.pack(fill='x', pady=3)
        ttk.Button(row_act2, text='Start 360° Circular Pick-Place', command=lambda: self._start_op('/pick_and_place/circular_transport', True)).pack(side='left', expand=True, fill='x', padx=2)
        ttk.Button(row_act2, text='STOP MOTION', command=lambda: self._trigger('/pick_and_place/stop')).pack(side='left', expand=True, fill='x', padx=2)

        # Live Telemetry
        ttk.Separator(frame, orient='horizontal').pack(fill='x', pady=6)
        ttk.Label(frame, text='Live Telemetry', font=('Sans', 10, 'bold')).pack(anchor='w')
        tel = ttk.Frame(frame)
        tel.pack(fill='x', pady=4)
        rows = [
            ('Robot State:', self.state_var),
            ('Cube Pose:', self.cube_var),
            ('Gripper:', self.gripper_var),
            ('Contacts/Grasp:', self.contact_var),
        ]
        for idx, (lbl, var) in enumerate(rows):
            ttk.Label(tel, text=lbl, font=('Sans', 9, 'bold')).grid(row=idx, column=0, sticky='w', padx=3, pady=2)
            ttk.Label(tel, textvariable=var, wraplength=360).grid(row=idx, column=1, sticky='w', padx=3, pady=2)

        ttk.Label(tel, text='Circular Progress:', font=('Sans', 9, 'bold')).grid(row=4, column=0, sticky='w', padx=3, pady=2)
        pbox = ttk.Frame(tel)
        pbox.grid(row=4, column=1, sticky='ew', padx=3, pady=2)
        ttk.Progressbar(pbox, variable=self.progress_var, maximum=100.0, length=240).pack(side='left', padx=2)
        ttk.Label(pbox, textvariable=self.progress_lbl).pack(side='left', padx=4)

        ttk.Label(frame, text='Status / Errors:', font=('Sans', 9, 'bold')).pack(anchor='w', pady=(6, 0))
        ttk.Label(frame, textvariable=self.status_var, wraplength=480, foreground='navy').pack(anchor='w', pady=2)

    def _set_progress(self, val: float) -> None:
        v = max(0.0, min(100.0, float(val)))
        self.progress_var.set(v)
        self.progress_lbl.set(f'{v:.1f} %')

    def _run_script(self, script_name: str) -> None:
        path = os.path.join(self.ws_dir, script_name)
        if not os.path.exists(path):
            self.status_var.set(f'Missing {path}')
            return
        subprocess.Popen(['bash', path], cwd=self.ws_dir)
        self.status_var.set(f'Launched {script_name}')

    def _trigger(self, srv: str) -> None:
        self.status_var.set(f'Calling {srv}...')
        threading.Thread(
            target=lambda: self.node.call_trigger(
                srv,
                lambda ok, msg: self.root.after(0, self.status_var.set, f'{"OK" if ok else "ERROR"}: {msg}'),
            ),
            daemon=True,
        ).start()

    def _start_op(self, srv: str, circular: bool) -> None:
        try:
            place = [float(v.get()) for v in self.place_vars]
            rad = float(self.radius_var.get())
            hgt = float(self.height_var.get())
            spd = float(self.speed_var.get())
        except ValueError:
            self.status_var.set('ERROR: Invalid numeric parameter in Place/Circular fields.')
            return
        cw = self.dir_var.get() == 'Clockwise'
        self.node.set_manipulation_params(place, rad, hgt, spd, cw, enable_circular=circular)
        self._trigger(srv)

    def run(self) -> None:
        def spin_step():
            if rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=0.02)
                self.root.after(30, spin_step)

        self.root.after(30, spin_step)
        self.root.mainloop()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlPanelNode()
    try:
        ManipulatorGUI(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
