"""MotionArm linked gesture viewer. Sends probabilities only; backend owns stabilization."""
import argparse
import json
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import sys
import threading
import time

from model_adapter import ModelAdapter, roi_bounds
from transport import Link


class Worker:
    def __init__(self, config):
        self.config = config
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.paused = False
        self.generation = 0
        self.result = None
        self.frame = None
        self.stamp = 0.
        self.seq = 0
        self.error = ''
        self.state = '正在加载模型'
        self.model_id = None
        self.thread = threading.Thread(target=self.run, daemon=True, name='vision-inference')
        self.thread.start()

    def source(self):
        with self.lock:
            active = not self.paused and not self.error and not self.stop.is_set()
            return self.result, active, self.generation

    def pause(self, value):
        with self.lock:
            self.paused = value
            self.generation += 1
            self.result = None

    def run(self):
        import cv2
        cap = None
        camera_thread = None
        try:
            adapter = ModelAdapter(self.config['model_dir'], self.config['class_to_index'],
                                   self.config.get('device', 'cpu'))
            self.model_id = adapter.model_id
            self.state = '模型就绪'
            cap = cv2.VideoCapture(self.config.get('camera', 0), cv2.CAP_DSHOW)
            if not cap.isOpened():
                raise RuntimeError('摄像头打不开，请关闭占用相机的窗口或修改 camera 编号后重开')
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv2.CAP_PROP_FPS, 30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            def capture():
                failures = 0
                try:
                    while not self.stop.is_set():
                        ok, frame = cap.read()
                        if not ok:
                            failures += 1
                            if failures >= 10:
                                raise RuntimeError('摄像头读取中断，请重新打开联动识别窗口')
                            self.stop.wait(.05)
                            continue
                        failures = 0
                        with self.lock:
                            self.frame, self.stamp = frame, time.monotonic()
                            self.seq += 1
                except Exception as exc:
                    with self.lock:
                        self.error, self.result = str(exc), None
                    logging.exception('camera_error')
                finally:
                    cap.release()

            camera_thread = threading.Thread(target=capture, daemon=True, name='vision-camera')
            camera_thread.start()
            previous = None
            while not self.stop.is_set():
                with self.lock:
                    frame, stamp, seq = self.frame, self.stamp, self.seq
                    paused, generation = self.paused, self.generation
                if paused or frame is None or seq == previous or time.monotonic() - stamp > .25:
                    self.stop.wait(.01)
                    continue
                previous = seq
                start = time.monotonic()
                probabilities = adapter.predict(frame)
                result = {'seq': seq, 'stamp': stamp, 'probabilities': probabilities,
                          'latency_ms': (time.monotonic() - start) * 1000}
                with self.lock:
                    if generation == self.generation and not self.paused and not self.error:
                        self.result = result
                self.stop.wait(.005)
        except Exception as exc:
            logging.exception('inference_error')
            with self.lock:
                self.error, self.result = f'{type(exc).__name__}: {exc}', None
        finally:
            if cap is not None and camera_thread is None:
                cap.release()


class Viewer:
    def __init__(self, root, config):
        import tkinter as tk
        from tkinter import ttk
        self.root, self.config = root, config
        self.worker = Worker(config)
        self.link = None
        self.closed = False
        self.photo = None
        self.last_preview = None
        self.paused = False
        root.title('MotionArm · 联动识别（后端统一稳定判断）')
        root.geometry('1100x760')
        root.minsize(850, 640)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('.', font=('Microsoft YaHei UI', 10))
        panel = ttk.Frame(root, padding=15)
        panel.pack(fill='both', expand=True)
        ttk.Label(panel, text='MotionArm · CV 夹爪联动', font=('Microsoft YaHei UI', 20, 'bold')).pack(anchor='w')
        ttk.Label(panel, text='右手保持在绿框内；张手打开，握拳闭合。先到原网页连接、初始化，再点击“启用 CV”。').pack(anchor='w', pady=6)
        self.pause_button = ttk.Button(panel, text='暂停识别 / 撤销当前会话', command=self.toggle)
        self.pause_button.pack(anchor='w', pady=(0, 8))
        body = ttk.Frame(panel)
        body.pack(fill='both', expand=True)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)
        self.preview = tk.Label(body, bg='#14212b', fg='white', text='加载模型并打开摄像头…')
        self.preview.grid(row=0, column=0, sticky='nsew')
        side = ttk.Frame(body, padding=(15, 0, 0, 0), width=300)
        side.grid(row=0, column=1, sticky='ns')
        self.status = tk.StringVar(value='等待模型')
        ttk.Label(side, textvariable=self.status, wraplength=290).pack(anchor='w', pady=8)
        self.confirmed = tk.StringVar(value='后端未连接')
        ttk.Label(side, textvariable=self.confirmed, font=('Microsoft YaHei UI', 16, 'bold'), wraplength=290).pack(anchor='w', pady=8)
        self.details = tk.StringVar()
        ttk.Label(side, textvariable=self.details, wraplength=290).pack(anchor='w', pady=8)
        ttk.Label(side, text='后端确认进度').pack(anchor='w')
        self.progress = ttk.Progressbar(side, maximum=1, length=270)
        self.progress.pack(anchor='w', pady=8)
        self.performance = tk.StringVar()
        ttk.Label(side, textvariable=self.performance, wraplength=290).pack(anchor='w', pady=8)
        self.notice = tk.StringVar()
        ttk.Label(panel, textvariable=self.notice, wraplength=1040).pack(anchor='w', pady=8)
        ttk.Label(panel, text='两分类模型没有“无手”判断。窗口仅传识别概率，机械臂由后端和固件控制；恢复连接不会自动重新启用 CV。', wraplength=1040).pack(anchor='w')
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.tick)

    def toggle(self):
        self.paused = not self.paused
        self.worker.pause(self.paused)
        self.pause_button.configure(text='继续识别（网页需重新启用 CV）' if self.paused else '暂停识别 / 撤销当前会话')

    def tick(self):
        import cv2
        from PIL import Image, ImageTk
        if self.closed:
            return
        if self.worker.model_id and self.link is None:
            self.link = Link(self.config['backend_url'], self.worker.model_id, self.worker.source)
            self.link.start()
        with self.worker.lock:
            frame, stamp, seq = self.worker.frame, self.worker.stamp, self.worker.seq
            error, result = self.worker.error, self.worker.result
        if frame is not None and time.monotonic() - stamp <= 1:
            key = (seq, self.preview.winfo_width(), self.preview.winfo_height())
            if key != self.last_preview:
                self.last_preview = key
                image = frame.copy()
                h, w = image.shape[:2]
                x, y, side = roi_bounds(w, h)
                cv2.rectangle(image, (x, y), (x + side, y + side), (80, 220, 90), 3)
                image = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
                image.thumbnail((max(100, self.preview.winfo_width()), max(100, self.preview.winfo_height())))
                self.photo = ImageTk.PhotoImage(image)
                self.preview.configure(image=self.photo, text='')
        else:
            self.preview.configure(image='', text='等待摄像头画面')
        connection = self.link.snapshot() if self.link else {'connection': 'waiting', 'detail': self.worker.state, 'vision': None}
        self.status.set(f"连接：{connection['connection']}\n{connection['detail']}")
        state = connection.get('vision')
        if state:
            statuses = {'DISABLED': '已停用', 'WAITING_OPEN': '等待稳定张手',
                        'CONFIRMING': '正在确认', 'CONFIRMED': '已确认',
                        'DISCONNECTED': '识别断开', 'TIMEOUT': '超时，等待重新准备'}
            gestures = {'open': '张手', 'closed': '握拳'}
            status = state.get('status', '—')
            self.confirmed.set(f"后端：{statuses.get(status, status)}\n已确认：{gestures.get(state.get('confirmed'), '—')}")
            lines = [f"来源 {state.get('source', '—')} / CV {'已启用' if state.get('enabled') else '已停用'}",
                     f"准备 {'完成' if state.get('ready') else '等待稳定张手'}",
                     f"当前候选 {state.get('candidate') or '—'}"]
            for label, key in (('原始', 'raw'), ('平滑', 'smoothed')):
                scores = state.get(key) or {}
                if isinstance(scores, dict):
                    lines.append(label + '：' + ' / '.join(f'{name} {scores[name]:.1%}' for name in ('open', 'closed') if isinstance(scores.get(name), (int, float))))
            self.details.set('\n'.join(lines))
            self.progress['value'] = max(0, min(1, state.get('progress', 0) or 0))
            self.notice.set(str(state.get('reason') or '稳定策略由后端执行，确认状态与原网页一致'))
        else:
            self.confirmed.set('等待后端稳定结果')
            self.details.set('不会用本地 argmax 直接控制夹爪')
            self.progress['value'] = 0
            self.notice.set('请启动原系统后端；模型正常出图不代表 CV 控制已经启用')
        if result:
            age = (time.monotonic() - result['stamp']) * 1000
            self.performance.set(f"推理 {result['latency_ms']:.0f} ms\n当前样本年龄 {age:.0f} ms\n发送上限 15 次/秒；超过 250 ms 不发送")
        if error:
            self.notice.set(error)
        elif self.paused:
            self.notice.set('已暂停，识别会话已撤销；恢复后请在网页重新启用 CV')
        self.root.after(50, self.tick)

    def close(self):
        self.closed = True
        self.worker.pause(True)
        self.worker.stop.set()
        if self.link:
            self.link.stop.set()
            self.link.thread.join(timeout=.8)
        self.root.destroy()


def headless(config, directory):
    """Reuse the camera/model/transport; publish only a bounded browser preview."""
    import cv2
    directory.mkdir(parents=True, exist_ok=True)
    worker, link = Worker(config), None
    def publish(name, content):
        temporary = directory/(name+'.tmp')
        temporary.write_bytes(content)
        # Windows readers may briefly hold a file without delete sharing.
        # A missed preview is disposable; it must never stop inference/control.
        for attempt in range(6):
            try:
                temporary.replace(directory/name)
                return
            except PermissionError:
                time.sleep(.005)
    def status(state, message, **metrics):
        publish('status.json', json.dumps(dict(state=state, message=message,
                updated_at=time.time(), **metrics), ensure_ascii=False).encode('utf-8'))
    last_seq = None
    try:
        while not (directory/'stop').exists():
            if worker.model_id and link is None:
                link = Link(config['backend_url'], worker.model_id, worker.source)
                link.start()
            with worker.lock:
                frame, stamp, seq, error, result = worker.frame, worker.stamp, worker.seq, worker.error, worker.result
            if error:
                status('ERROR', error)
                return
            if frame is not None and time.monotonic()-stamp < .5 and seq != last_seq:
                image = frame.copy()
                height, width = image.shape[:2]
                x,y,side = roi_bounds(width,height)
                cv2.rectangle(image,(x,y),(x+side,y+side),(70,220,120),3)
                image = cv2.resize(image,(960,round(height*960/width)))
                ok, data = cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
                if ok:
                    publish('preview.jpg',data.tobytes())
                last_seq = seq
            connection = link.snapshot() if link else None
            status('RUNNING' if connection and connection['connection']=='connected' else 'STARTING',
                   connection['detail'] if connection else worker.state,
                   inference_ms=result['latency_ms'] if result else None,
                   sample_age_ms=(time.monotonic()-result['stamp'])*1000 if result else None)
            worker.stop.wait(1/30)
        status('STOPPED','识别已结束')
    except Exception as exc:
        logging.exception('web_inference_error')
        status('ERROR',f'{type(exc).__name__}: {exc}')
    finally:
        worker.pause(True)
        worker.stop.set()
        if link:
            link.stop.set()
            link.thread.join(timeout=.8)
        worker.thread.join(timeout=1)


def read_config(path):
    config = json.loads(path.read_text(encoding='utf-8-sig'))
    for name in ('model_dir', 'log_dir'):
        config[name] = str((path.parent / config[name]).resolve())
    for value in config.get('dependency_paths', []):
        # Existing inference packages take precedence; this permits offline vendor reuse.
        sys.path.append(str((path.parent / value).resolve()))
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().parents[1] / 'data' / 'vision' / 'client.json')
    parser.add_argument('--camera', type=int)
    parser.add_argument('--check-model', action='store_true', help='Load model and validate preprocessing without camera or robot')
    parser.add_argument('--headless', action='store_true', help='Embed preview in the web console')
    parser.add_argument('--preview-dir', type=Path)
    args = parser.parse_args()
    config = read_config(args.config.resolve())
    if args.camera is not None:
        config['camera'] = args.camera
    logs = Path(config['log_dir'])
    logs.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, handlers=[RotatingFileHandler(
        logs / 'linked_gesture.log', maxBytes=1000000, backupCount=2, encoding='utf-8')])
    if args.check_model:
        adapter = ModelAdapter(config['model_dir'], config['class_to_index'], config.get('device', 'cpu'))
        print(json.dumps({'model_id': adapter.model_id, 'class_to_index': adapter.mapping,
                          'roi': 'center_square_0.85_unmirrored_RGB'}, ensure_ascii=False))
        return
    if args.headless:
        if args.preview_dir is None:
            parser.error('--headless requires --preview-dir')
        headless(config, args.preview_dir)
        return
    import tkinter as tk
    root = tk.Tk()
    Viewer(root, config)
    root.mainloop()


if __name__ == '__main__':
    main()
