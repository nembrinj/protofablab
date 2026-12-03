"""Optional two-patch sock observation: save 2D coordinates, not diagnoses."""
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from threading import RLock


class RehabMonitor:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.lock = RLock()
        self.file = None
        self.writer = None
        self.path = None
        self.frames = 0
        self.movements = 0
        self.visible = 0
        self.last_log = 0.0
        self.last_event = 0.0
        self.reference = None

    def start(self):
        with self.lock:
            if self.file:
                raise ValueError('Observation already recording')
            self.folder.mkdir(parents=True, exist_ok=True)
            self.path = self.folder / f'rehab_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv'
            self.file = self.path.open('w', newline='', encoding='utf-8')
            self.writer = csv.writer(self.file)
            self.writer.writerow(['time', 'left_x', 'left_y', 'right_x', 'right_y',
                                  'separation_px', 'movement_events'])
            self.frames = self.movements = self.visible = 0
            self.last_log = self.last_event = 0.0
            self.reference = None
            return f'Observation started: {self.path.name}'

    def stop(self):
        with self.lock:
            if not self.file:
                return 'Observation not running'
            self.file.close()
            self.file = None
            self.writer = None
            return f'Observation saved: {self.path.name}'

    def update(self, points, width, height):
        now = time.monotonic()
        with self.lock:
            self.visible = len(points)
            if not self.file or now - self.last_log < 0.25:
                return
            self.last_log = now
            self.frames += 1
            if len(points) == 2:
                left, right = sorted(points, key=lambda p: p['x'])
                # Normalized image displacements compensate for resolution.
                position = (left['x'] / width, left['y'] / height,
                            right['x'] / width, right['y'] / height)
                if self.reference is None:
                    self.reference = position
                else:
                    displacement = max(math.hypot(position[i] - self.reference[i],
                                                  position[i+1] - self.reference[i+1])
                                       for i in (0, 2))
                    if displacement > 0.06 and now - self.last_event > 0.8:
                        self.movements += 1
                        self.last_event = now
                        self.reference = position
                separation = round(math.hypot(right['x'] - left['x'],
                                              right['y'] - left['y']), 1)
                values = [left['x'], left['y'], right['x'], right['y'], separation]
            else:
                self.reference = None
                values = ['', '', '', '', '']
            self.writer.writerow([datetime.now().isoformat(timespec='milliseconds'),
                                  *values, self.movements])
            self.file.flush()

    def status(self):
        with self.lock:
            return {'recording': self.file is not None, 'visible_patches': self.visible,
                    'samples': self.frames, 'movement_events': self.movements,
                    'file': self.path.name if self.path else None}
