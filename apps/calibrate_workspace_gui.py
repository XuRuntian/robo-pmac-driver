"""Local calibration window. Opening the window never connects to hardware."""
import argparse
from datetime import datetime
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from tkinter import font as tkfont
from types import SimpleNamespace

try:
    from apps.calibrate_workspace import CalibrationSession
except ModuleNotFoundError:
    from calibrate_workspace import CalibrationSession


ROOT = Path(__file__).resolve().parents[1]


def configure_display():
    # Keep Tk coordinates and Windows pixels consistent on scaled displays.
    import sys
    if sys.platform == 'win32':
        import ctypes
        try:
            ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
        except (AttributeError, OSError):
            ctypes.windll.user32.SetProcessDPIAware()


class SessionWorker:
    """Only this thread touches PMAC; UI communicates through immutable snapshots."""

    def __init__(self, args, session_factory=CalibrationSession):
        self.args = args
        self.session_factory = session_factory
        self.jobs = queue.Queue()
        self.events = queue.Queue()
        self.cancel = threading.Event()
        self.hold_value = (0, 1.)
        self.thread = threading.Thread(target=self.run, name='workspace-calibration', daemon=False)

    def start(self):
        self.thread.start()

    def stop(self):
        self.hold_value = (0, 1.)
        self.cancel.set()
        self.jobs.put(('close', None))

    def set_hold(self, direction, scale=1.):
        # One latest value, never queue repeat-key events or future motion.
        self.hold_value = (direction, scale)

    def run_hold(self, session):
        dt = .02  # Same 50 Hz / 20 ms cadence as keyboard_reset_motor.
        next_tick = time.perf_counter()
        next_snapshot = next_tick
        while not self.cancel.is_set():
            direction, scale = self.hold_value
            if direction == 0:
                break
            session.hold_tick(direction, getattr(self.args, 'motor_deg_per_s', 5.), scale, dt)
            now = time.perf_counter()
            if now >= next_snapshot:
                self.events.put(('progress', session.snapshot()))
                next_snapshot = now + .1
            next_tick += dt
            remaining = next_tick - time.perf_counter()
            if remaining > 0:
                self.cancel.wait(remaining)
            else:
                next_tick = time.perf_counter()  # Never make up delayed movement.
        if self.cancel.is_set():
            raise InterruptedError('Session ended during continuous movement.')
        session.hold_tick(0)  # Explicit stationary frame on release, no PVT abort.

    def run(self):
        session = None
        try:
            session = self.session_factory(self.args)
            session.stop_requested = self.cancel
            session.open()
            self.events.put(('ready', session.snapshot()))
            while not self.cancel.is_set():
                try:
                    operation, value = self.jobs.get(timeout=.02)
                except queue.Empty:
                    # A stationary target is still a live PVT stream. Never
                    # wait for human input longer than the PLC watchdog.
                    if not self.cancel.is_set():
                        session.keepalive()
                    continue
                if operation == 'close' or self.cancel.is_set():
                    break
                try:
                    note = None
                    if operation == 'select':
                        session.select(*value)
                    elif operation == 'jog':
                        session.jog(value)
                        if value == 'zero':
                            # GUI completes an item only after explicit return.
                            session.selected = None
                    elif operation == 'hold':
                        self.run_hold(session)
                    elif operation == 'capture':
                        session.capture(truncated=value)
                    elif operation == 'save':
                        reason = session.save(value)
                        note = f'已保存：{value}' + (f'\n仅供核查，暂不可加载：{reason}' if reason else '\n请人工审阅后启用。')
                    else:
                        raise ValueError('Unknown operation.')
                    self.events.put(('done', (session.snapshot(), note)))
                except (ValueError, OSError) as exc:
                    if session.closed or self.cancel.is_set():
                        raise
                    self.events.put(('rejected', str(exc)))
        except InterruptedError:
            self.events.put(('stopping', '会话已中断；不自动返回中立。'))
        except Exception as exc:
            self.events.put(('fatal', str(exc)))
        finally:
            try:
                if session is not None:
                    session.close()
            except Exception as exc:
                self.events.put(('fatal', f'结束硬件会话失败，请检查控制器状态：{exc}'))
            self.events.put(('closed', None))


class CalibrationWindow:
    def __init__(self, root, *, execute=False, config=None, interface_config=None):
        self.root = root
        self.execute = execute
        self.worker = None
        self.active = False
        self.busy = False
        self.closing = False
        self.snapshot = None
        self.phase = 'choose_segment'
        self.pending_operation = None
        self.holding = False
        self.mouse_direction = 0
        self.pressed = set()
        self.root.title('连续体机器人 · 启动前范围标定')
        self.root.geometry('1020x820')
        self.root.minsize(920, 760)
        style = ttk.Style(root)
        style.configure('Title.TLabel', font=('Microsoft YaHei UI', 16, 'bold'))
        style.configure('Mode.TLabel', font=('Microsoft YaHei UI', 11, 'bold'),
                        foreground='#b45309' if execute else '#166534')
        style.configure('Calibration.Treeview', rowheight=tkfont.nametofont('TkDefaultFont').metrics('linespace')+8)
        self.settings = []
        self.actions = []
        self.direction_buttons = []
        self.segment_buttons = []
        self.segment_choice = tk.StringVar(value='')
        self.direction_choice = tk.StringVar(value='')
        self.flow_text = tk.StringVar(value='请选择段 A 或 C，再选择弯曲方向。')
        self.config = tk.StringVar(value=str(config or ROOT/'config/continuum.yaml'))
        self.interface = tk.StringVar(value=str(interface_config or ROOT/'config/robot_interface.yaml'))
        self.output = tk.StringVar(value=str(ROOT/'outputs'/
            f'workspace_{"real" if execute else "dry"}_{datetime.now():%Y%m%d_%H%M%S}.json'))
        self.margin = tk.StringVar(value='0.9')
        self.tolerance = tk.StringVar(value='100')
        self.speed = tk.StringVar(value='5')
        self.confirm = tk.BooleanVar(value=False)
        self.state_text = tk.StringVar(value='尚未开始。检查参数后点击“开始标定”。')
        self.pose_text = tk.StringVar(value='当前指令：—    插入量：—    模型上限：—')
        self.target_text = tk.StringVar(value='电机目标：—')
        self.feedback_text = tk.StringVar(value='编码器反馈：—')
        self.scale_text = tk.StringVar(value='已确认 0 / 8；系数尚未生成')
        page = ttk.Frame(root, padding=18)
        page.pack(fill='both', expand=True)
        ttk.Label(page, text='启动前运动范围标定', style='Title.TLabel').pack(anchor='w')
        ttk.Label(page, text=('真机模式 · 开始后将执行 SSH / PLC 复位与 PVT 初始化' if execute
                             else '离线演练 · 不连接硬件'), style='Mode.TLabel').pack(anchor='w', pady=(4, 8))
        ttk.Label(page, text='人工确认关节指令边界；不代表完整物理安全工作空间。方向为局部 φ，不预设世界上下左右。', wraplength=940).pack(anchor='w')

        config_box = ttk.LabelFrame(page, text='1  检查参数', padding=10)
        config_box.pack(fill='x', pady=10)
        config_box.columnconfigure(1, weight=1)
        for row, (label, var) in enumerate((('模型配置', self.config), ('接口配置', self.interface))):
            ttk.Label(config_box, text=label).grid(row=row, column=0, sticky='w', padx=(0, 8), pady=3)
            entry = ttk.Entry(config_box, textvariable=var)
            entry.grid(row=row, column=1, sticky='ew', pady=3)
            button = ttk.Button(config_box, text='选择文件', command=lambda v=var: self.choose_config(v))
            button.grid(row=row, column=2, padx=(8, 0))
            self.settings += [entry, button]
        values = ttk.Frame(config_box)
        values.grid(row=2, column=0, columnspan=3, sticky='w', pady=(8, 3))
        for label, var in (('余量比例', self.margin), ('脉冲容差', self.tolerance), ('电机速度 / °/s', self.speed)):
            ttk.Label(values, text=label).pack(side='left', padx=(0, 5))
            entry = ttk.Entry(values, textvariable=var, width=9)
            entry.pack(side='left', padx=(0, 18))
            self.settings.append(entry)
        ttk.Label(config_box, text='50 Hz 连续调整；默认调整速度 5°/s，回程按 2 倍速度规划。余量和容差为示例。', wraplength=940).grid(
            row=3, column=0, columnspan=3, sticky='w', pady=3)
        self.confirm_box = ttk.Checkbutton(config_box, variable=self.confirm,
            text='已退出其他硬件控制程序，并人工确认两段为中立姿态、第五轴位置合适')
        if execute:
            self.confirm_box.grid(row=4, column=0, columnspan=3, sticky='w', pady=4)
            self.settings.append(self.confirm_box)
        controls = ttk.Frame(config_box)
        controls.grid(row=5, column=0, columnspan=3, sticky='w', pady=(6, 0))
        self.start_button = ttk.Button(controls, text='开始标定', command=self.start)
        self.start_button.pack(side='left')
        self.stop_button = ttk.Button(controls, text='结束会话 / 中断当前步', command=self.stop, state='disabled')
        self.stop_button.pack(side='left', padx=10)
        ttk.Label(controls, text='结束不自动返回；中断后需重新开始。').pack(side='left')

        movement = ttk.LabelFrame(page, text='2  选择段和方向，按住连续调整', padding=10)
        movement.pack(fill='x')
        ttk.Label(movement, text='① 选择段').grid(row=0, column=0, sticky='w')
        for col, (segment, label) in enumerate((('A', '近段 A'), ('C', '远段 C')), 1):
            button = ttk.Radiobutton(movement, text=label, value=segment, variable=self.segment_choice,
                                     command=lambda s=segment: self.choose_segment(s))
            button.grid(row=0, column=col, padx=8, pady=4)
            self.segment_buttons.append(button)
        ttk.Label(movement, text='② 选择方向').grid(row=1, column=0, sticky='w')
        for col, direction in enumerate((0, 90, 180, 270), 1):
            button = ttk.Radiobutton(movement, text=f'φ {direction}°', value=str(direction),
                                     variable=self.direction_choice, command=lambda d=direction: self.choose_direction(d))
            button.grid(row=1, column=col, padx=5, pady=4)
            self.direction_buttons.append(button)
        buttons = ttk.Frame(movement)
        buttons.grid(row=2, column=0, columnspan=5, sticky='w', pady=(8, 4))
        records = ttk.Frame(movement)
        records.grid(row=3, column=0, columnspan=5, sticky='w', pady=4)
        self.hold_buttons = []
        for label, op, value in (('− 按住减少', 'hold', -1), ('＋ 按住增加', 'hold', 1),
                                  ('回到初始姿态（运动）', 'jog', 'zero'), ('确认并记录边界（不运动）', 'capture', False),
                                  ('记录未测到边界 / 截断', 'capture', True)):
            button = ttk.Button(records if op == 'capture' else buttons, text=label)
            if op == 'hold':
                button.bind('<ButtonPress-1>', lambda e, v=value: self.mouse_press(e, v))
                button.bind('<ButtonRelease-1>', lambda e: (self.mouse_release(e), 'break')[1])
                self.hold_buttons.append(button)
            else:
                button.configure(command=lambda o=op, v=value: self.submit(o, v))
                if op == 'jog':
                    self.return_button = button
            button.pack(side='left', padx=(0, 8))
            self.actions.append(button)
        ttk.Label(movement, textvariable=self.flow_text, wraplength=940, foreground='#1d4ed8').grid(row=4, column=0, columnspan=5, sticky='w', pady=4)
        ttk.Label(movement, text='按住按钮或 ←/→（Q/W）调整；松开保持。Shift 慢速，Ctrl 快速，空格保持。', wraplength=940).grid(row=5, column=0, columnspan=5, sticky='w')
        ttk.Label(movement, textvariable=self.pose_text, wraplength=940).grid(row=6, column=0, columnspan=5, sticky='w', pady=4)
        ttk.Label(movement, textvariable=self.target_text, wraplength=940).grid(row=7, column=0, columnspan=5, sticky='w')
        ttk.Label(movement, textvariable=self.feedback_text, wraplength=940).grid(row=8, column=0, columnspan=5, sticky='w')

        progress = ttk.LabelFrame(page, text='3  记录进度', padding=10)
        progress.pack(fill='both', expand=True, pady=10)
        table_frame = ttk.Frame(progress)
        table_frame.pack(fill='both', expand=True)
        self.table = ttk.Treeview(table_frame, columns=('segment', 'direction', 'theta', 'status'),
                                  show='headings', height=8, selectmode='none', style='Calibration.Treeview')
        scrollbar = ttk.Scrollbar(table_frame, orient='vertical', command=self.table.yview)
        self.table.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right', fill='y')
        for name, label in (('segment', '段'), ('direction', '局部方向 φ'), ('theta', '边界指令角 / rad'), ('status', '记录状态')):
            self.table.heading(name, text=label)
            self.table.column(name, width=160, anchor='center')
        for s in ('A', 'C'):
            for d in (0, 90, 180, 270):
                self.table.insert('', 'end', iid=f'{s}:{d}', values=(s, f'{d}°', '—', '待记录'))
        self.table.pack(side='left', fill='both', expand=True)
        ttk.Label(progress, textvariable=self.scale_text).pack(anchor='w', pady=(6, 0))
        save_box = ttk.Frame(page)
        # Reserve the bottom controls before the expandable table, including
        # when feedback/status wraps onto extra lines on scaled displays.
        save_box.pack(side='bottom', fill='x', before=progress)
        ttk.Entry(save_box, textvariable=self.output).pack(side='left', fill='x', expand=True)
        ttk.Button(save_box, text='保存位置', command=self.choose_output).pack(side='left', padx=8)
        self.save_button = ttk.Button(save_box, text='保存标定结果', command=self.save)
        self.save_button.pack(side='left')
        ttk.Label(page, textvariable=self.state_text, wraplength=960).pack(
            side='bottom', anchor='w', pady=(8, 0), before=save_box)
        self.refresh_controls()
        root.update_idletasks()
        width = min(max(1020, root.winfo_reqwidth()), root.winfo_screenwidth()-80)
        height = min(max(820, root.winfo_reqheight()), root.winfo_screenheight()-100)
        root.geometry(f'{width}x{height}')
        root.protocol('WM_DELETE_WINDOW', self.close_window)
        root.bind('<ButtonRelease-1>', self.mouse_release, add='+')
        root.bind('<KeyPress>', self.key_press, add='+')
        root.bind('<KeyRelease>', self.key_release, add='+')
        root.bind('<FocusOut>', lambda e: root.after_idle(self.check_focus), add='+')
        root.after(50, self.poll)

    def choose_config(self, var):
        filename = filedialog.askopenfilename(parent=self.root, filetypes=[('YAML', '*.yaml *.yml')])
        if filename:
            var.set(filename)

    def choose_output(self):
        filename = filedialog.asksaveasfilename(parent=self.root, defaultextension='.json',
            initialdir=str(ROOT/'outputs'), initialfile=Path(self.output.get()).name,
            filetypes=[('JSON', '*.json')])
        if filename:
            self.output.set(filename)

    def refresh_controls(self):
        idle = self.active and not self.busy and not self.closing
        for widget in self.settings:
            widget.configure(state='disabled' if self.worker else 'normal')
        self.start_button.configure(state='disabled' if self.worker or self.closing else 'normal')
        self.stop_button.configure(state='normal' if self.worker and not self.closing else 'disabled')
        neutral = self.snapshot is not None and self.snapshot['current'][1] == 0 and self.snapshot['current'][3] == 0
        for button in self.segment_buttons:
            button.configure(state='normal' if idle and neutral and self.phase != 'return' else 'disabled')
        for button in self.direction_buttons:
            button.configure(state='normal' if idle and neutral and self.segment_choice.get() and self.phase != 'return' else 'disabled')
        for button in self.actions:
            releasable = self.holding and button in self.hold_buttons
            enabled = ((idle or releasable) and self.active and self.snapshot['selected'] and self.phase == 'adjust')
            if button == self.return_button:
                enabled = idle and self.snapshot and self.snapshot['selected'] and self.phase in ('adjust', 'return')
            elif button not in self.hold_buttons:
                enabled = enabled and not neutral
            button.configure(state='normal' if enabled else 'disabled')
        self.save_button.configure(state='normal' if idle and neutral else 'disabled')

    def start(self):
        if self.worker:
            return
        try:
            args = SimpleNamespace(config=self.config.get(), interface_config=self.interface.get(),
                execute=self.execute, confirm_neutral=self.confirm.get(), pmac_ip='192.168.0.200',
                margin=float(self.margin.get()), reference_tolerance_pulses=int(self.tolerance.get()),
                step_rad=.02, motor_deg_per_s=float(self.speed.get()))
            from continuum_sdk.control.workspace_calibration import positive
            positive(args.motor_deg_per_s, 'motor speed')
            # Validate files/policy without touching hardware before showing execute confirmation.
            preview = CalibrationSession(args)
            mapping = ', '.join(f'{name}→#{preview.axes.axis_order[i]+1}({preview.axes.axis_signs[i]:+d})'
                for i, name in enumerate(('α1','α2','α3','α4','d')))
            if self.execute and not messagebox.askyesno('启动真机标定',
                    f'{mapping}\n\n将执行 SSH / PLC 复位并初始化 PVT。\n确认其他控制程序已退出，当前形状为中立？', parent=self.root):
                return
            self.worker = SessionWorker(args)
            self.busy = True
            self.state_text.set(f'正在开始…  {mapping}')
            self.refresh_controls()
            self.worker.start()
        except Exception as exc:
            messagebox.showerror('无法开始', str(exc), parent=self.root)

    def submit(self, operation, value):
        if not self.active or self.busy or self.closing:
            return
        if self.phase == 'return' and (operation, value) != ('jog', 'zero'):
            return
        self.busy = True
        self.pending_operation = (operation, value)
        if operation == 'select':
            self.root.focus_set()
        self.state_text.set('正在执行，请等待。可用“结束会话”中断；不会自动返回。')
        self.refresh_controls()
        self.worker.jobs.put((operation, value))

    def choose_segment(self, segment):
        if not self.active or self.busy or self.phase == 'return':
            return
        if self.snapshot['current'][1] != 0 or self.snapshot['current'][3] != 0:
            return
        self.release_all()
        self.segment_choice.set(segment)
        self.direction_choice.set('')
        self.phase = 'choose_direction'
        self.flow_text.set(f'已选{"近段 A" if segment == "A" else "远段 C"}，请选择弯曲方向。')
        self.refresh_controls()

    def choose_direction(self, direction):
        segment = self.segment_choice.get()
        if segment in ('A', 'C'):
            self.submit('select', (segment, direction))

    def complete_operation(self):
        operation = self.pending_operation
        self.pending_operation = None
        if operation is None:
            return
        op, value = operation
        if op == 'select':
            self.phase = 'adjust'
            self.segment_choice.set(value[0])
            self.direction_choice.set(str(value[1]))
            self.flow_text.set(f'正在标定 {value[0]} / φ {value[1]}°：按住调整，到边界后松开，再确认并记录。')
        elif op == 'capture':
            self.phase = 'return'
            self.release_all()
            self.flow_text.set('本方向已记录，当前位置保持。下一步：点击“回到初始姿态（运动）”，完成后重新选段和方向。')
        elif (op, value) == ('jog', 'zero'):
            self.phase = 'choose_segment'
            self.segment_choice.set('')
            self.direction_choice.set('')
            self.release_all()
            self.flow_text.set('已回到初始姿态；记录保留。请重新选择段 A/C，再选择下一方向；全部完成后可保存。')

    def apply_hold(self):
        if not self.worker or not self.active:
            return
        scale = .2 if self.pressed & {'Shift_L', 'Shift_R'} else 2. if self.pressed & {'Control_L', 'Control_R'} else 1.
        direction = self.mouse_direction or (int(bool(self.pressed & {'Right', 'w'})) - int(bool(self.pressed & {'Left', 'q'})))
        if 'space' in self.pressed:
            direction = 0
        if self.holding:
            self.worker.set_hold(direction, scale)
        elif direction and not self.busy and self.phase == 'adjust' and self.snapshot and self.snapshot['selected']:
            self.holding, self.busy = True, True
            self.pending_operation = ('hold', None)
            self.worker.set_hold(direction, scale)
            self.state_text.set('连续调整中；松开保持，Shift 慢速，Ctrl 快速，空格保持。')
            self.refresh_controls()
            self.worker.jobs.put(('hold', None))

    def mouse_press(self, event, direction):
        if self.active and not self.busy and self.phase == 'adjust' and self.snapshot and self.snapshot['selected']:
            self.mouse_direction = direction
            event.widget.focus_set()
            event.widget.grab_set()
            self.apply_hold()
        return 'break'

    def mouse_release(self, event=None):
        self.mouse_direction = 0
        grab = self.root.grab_current()
        if grab in self.hold_buttons:
            grab.grab_release()
        self.apply_hold()

    def key_press(self, event):
        if event.keysym == 'Escape':
            self.stop()
            return 'break'
        if isinstance(self.root.focus_get(), (ttk.Entry, tk.Entry, tk.Text)):
            return
        key = event.keysym.lower() if len(event.keysym) == 1 else event.keysym
        if key in {'Left', 'Right', 'q', 'w', 'Shift_L', 'Shift_R', 'Control_L', 'Control_R', 'space'}:
            self.pressed.add(key)
            self.apply_hold()
            return 'break'

    def key_release(self, event):
        key = event.keysym.lower() if len(event.keysym) == 1 else event.keysym
        self.pressed.discard(key)
        self.apply_hold()

    def release_all(self):
        self.pressed.clear()
        self.mouse_direction = 0
        if self.worker:
            self.worker.set_hold(0)
        grab = self.root.grab_current()
        if grab in self.hold_buttons:
            grab.grab_release()

    def check_focus(self):
        focus = self.root.focus_get()
        if focus is None or isinstance(focus, (ttk.Entry, tk.Entry, tk.Text)):
            self.release_all()

    def save(self):
        path = Path(self.output.get())
        if path.exists():
            messagebox.showerror('不能覆盖文件', '请选择新的文件名，已有标定记录不会覆盖。', parent=self.root)
            return
        self.submit('save', str(path))

    def update_snapshot(self, data):
        self.snapshot = data
        selected = data['selected']
        u = data['current']
        selection = '未选择方向' if selected is None else f'{"近段 A" if selected[0] == "A" else "远段 C"} / φ {selected[1]}°'
        self.pose_text.set(f'{selection}    指令 A={u[1]:.4f} / C={u[3]:.4f} rad    '
                           f'插入 {u[0]*1000:.3f} mm    上限 A/C={data["caps"][0]:.4f}/{data["caps"][1]:.4f} rad')
        self.target_text.set(f'物理轴 1–5 电机目标：{data["target"]}')
        feedback = ('离线演练，无实测反馈' if not self.execute else
                    str(data['feedback']) if data['feedback'] is not None else '尚未读取；记录/保存时检查稳定反馈')
        self.feedback_text.set('编码器反馈：' + feedback)
        boundaries = data['record']['boundaries']
        confirmed = 0
        for s in ('A', 'C'):
            for d in (0, 90, 180, 270):
                item = boundaries.get(f'{s}:{d}')
                status, theta = '待记录', '—'
                if item:
                    status = '已确认' if item['status'] == 'confirmed' else '截断 / 未确认'
                    theta = f'{item["theta_rad"]:.4f}'
                    confirmed += item['status'] == 'confirmed'
                self.table.item(f'{s}:{d}', values=(s, f'{d}°', theta, status))
        scales = data['record']['scales']
        self.scale_text.set(f'已确认 {confirmed} / 8；' +
            (f'k_A={scales[0]:.6f}，k_C={scales[1]:.6f}；组合范围未全面验证' if scales else '保存时计算系数；缺失或截断记录不可启用'))

    def poll(self):
        worker = self.worker
        if worker is not None:
            while True:
                try:
                    kind, payload = worker.events.get_nowait()
                except queue.Empty:
                    break
                if kind == 'ready':
                    self.active, self.busy = True, False
                    self.phase = 'choose_segment'
                    self.segment_choice.set('')
                    self.direction_choice.set('')
                    self.pending_operation = None
                    self.flow_text.set('请选择段 A 或 C，再选择弯曲方向。')
                    self.update_snapshot(payload)
                    self.state_text.set('已开始。按界面顺序选段 → 选方向 → 调整 → 记录 → 运动回初始姿态。')
                elif kind == 'done':
                    was_holding = self.holding
                    self.busy = False
                    self.holding = False
                    self.update_snapshot(payload[0])
                    self.complete_operation()
                    self.state_text.set(payload[1] or '操作完成。')
                    if was_holding:
                        # Honor a new press arriving while the release frame was
                        # finishing; never replay past presses or motion amounts.
                        self.apply_hold()
                elif kind == 'progress':
                    self.update_snapshot(payload)
                elif kind == 'rejected':
                    self.busy = False
                    if self.pending_operation and self.pending_operation[0] == 'select':
                        selected = self.snapshot['selected'] if self.snapshot else None
                        self.direction_choice.set(str(selected[1]) if selected and self.phase == 'adjust' else '')
                    self.pending_operation = None
                    self.holding = False
                    self.release_all()
                    self.state_text.set('操作未接受：' + payload)
                    if not self.closing:
                        messagebox.showwarning('请检查', payload, parent=self.root)
                elif kind in ('fatal', 'stopping'):
                    self.active = False
                    self.holding = False
                    self.release_all()
                    self.state_text.set(payload)
                    if kind == 'fatal':
                        messagebox.showerror('会话已结束', payload, parent=self.root)
                elif kind == 'closed':
                    self.worker = None
                    self.active, self.busy = False, False
                    self.holding = False
                    if self.closing:
                        self.root.destroy()
                        return
                    self.state_text.set(self.state_text.get() + ' 会话已关闭，未自动返回。')
                self.refresh_controls()
        self.root.after(50, self.poll)

    def stop(self):
        self.release_all()
        if self.worker:
            self.active = False
            self.busy = True
            self.worker.stop()
            self.state_text.set('正在结束会话；等待当前通信返回后停止，不自动返回中立。')
            self.refresh_controls()

    def close_window(self):
        if self.worker:
            self.closing = True
            self.stop()
        else:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Offer real hardware mode; still requires Start and neutral confirmation.')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--interface-config', type=Path)
    args = parser.parse_args()
    configure_display()
    root = tk.Tk()
    CalibrationWindow(root, execute=args.execute, config=args.config, interface_config=args.interface_config)
    root.mainloop()


if __name__ == '__main__':
    main()
