#!/usr/bin/env python3
"""Small Ubuntu/WSLg control panel for repeatable Gazebo trials."""
import argparse
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import ttk

from reset_task import reset_task

ROOT = Path(__file__).resolve().parent


def stop_process(proc):
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


class MissionPanel:
    def __init__(self, window, task, config):
        self.window, self.task, self.config = window, task, config
        self.proc = None
        self.busy = False
        self.events = queue.Queue()
        window.title(f'AMR — Task {task}')
        window.resizable(False, False)
        frame = ttk.Frame(window, padding=16)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text=f'Task {task} simulation', font=('TkDefaultFont', 14, 'bold')).pack(pady=(0,10))
        self.status = tk.StringVar(value='Gazebo and lane detector must be running.')
        ttk.Label(frame, textvariable=self.status, wraplength=340).pack(pady=(0,12))
        self.restart = ttk.Button(frame, text='Start / Restart task', command=self.on_restart)
        self.restart.pack(fill='x', ipady=10)
        self.stop = ttk.Button(frame, text='Stop controller', command=self.on_stop)
        self.stop.pack(fill='x', pady=(8,0))
        ttk.Label(frame, text='Edit driving_settings.yaml, save, then restart.\nCompletion time appears in Terminal 4.').pack(pady=(15,0))
        window.protocol('WM_DELETE_WINDOW', self.close)
        window.after(100, self.poll)

    def set_busy(self, value):
        self.busy = value
        state = 'disabled' if value else 'normal'
        self.restart.configure(state=state)
        self.stop.configure(state=state)

    def on_restart(self):
        if self.busy:
            return
        self.set_busy(True)
        self.status.set('Resetting robot and reloading settings…')
        threading.Thread(target=self.restart_worker, daemon=True).start()

    def restart_worker(self):
        try:
            stop_process(self.proc)
            self.proc = None
            reset_task(self.task)
            self.proc = subprocess.Popen([sys.executable, '-u', str(ROOT/'mission_controller.py'),
                        '--ros-args', '--params-file', str(self.config), '-p', f'task:={self.task}'])
            self.events.put(('ok', 'Running — restart any time.'))
        except Exception as exc:
            self.events.put(('error', str(exc)))

    def on_stop(self):
        if self.busy:
            return
        self.set_busy(True)
        def worker():
            try:
                stop_process(self.proc)
                self.proc = None
                self.events.put(('ok', 'Controller stopped.'))
            except Exception as exc:
                self.events.put(('error', str(exc)))
        threading.Thread(target=worker, daemon=True).start()

    def poll(self):
        try:
            while True:
                kind, message = self.events.get_nowait()
                self.set_busy(False)
                self.status.set(message)
        except queue.Empty:
            pass
        if not self.busy and self.proc is not None and self.proc.poll() is not None:
            self.status.set('Controller exited. Check Terminal 4, then restart.')
            self.proc = None
        self.window.after(100, self.poll)

    def close(self):
        if self.busy:
            self.status.set('Please wait until the current operation finishes.')
            return
        stop_process(self.proc)
        self.window.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', type=int, choices=(1,2), required=True)
    parser.add_argument('--config', type=Path, default=ROOT/'driving_settings.yaml')
    args = parser.parse_args()
    window = tk.Tk()
    panel = MissionPanel(window, args.task, args.config.resolve())
    try:
        window.mainloop()
    except KeyboardInterrupt:
        stop_process(panel.proc)


if __name__ == '__main__':
    main()
