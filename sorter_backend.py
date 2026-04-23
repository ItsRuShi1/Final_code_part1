import queue
import threading
import time

import cv2

from app_settings import load_settings
from robot_controller import ESP32Robot
from tracker_storage import ObjectTracker
from vision_engine import VisionSystem


class SorterBackend:
    def __init__(self, frame_callback=None, status_callback=None):
        self.frame_callback = frame_callback
        self.status_callback = status_callback or print
        self.settings = load_settings()
        self.stop_event = threading.Event()
        self.target_queue = queue.Queue()
        self.queued_ids = set()
        self.ids_lock = threading.Lock()
        self.tracker = ObjectTracker()
        self.threads = []
        self.eye = None
        self.hand = None
        self._running = False

    def is_running(self):
        return self._running

    def _status(self, message):
        self.status_callback(message)

    def start(self):
        if self._running:
            return
        self.settings = load_settings()
        self.stop_event.clear()
        self.target_queue = queue.Queue()
        self.queued_ids = set()
        self.tracker = ObjectTracker()

        self.eye = VisionSystem(model_path=self.settings["vision"]["model_path"])
        self.hand = ESP32Robot(
            port=self.settings["robot"]["serial_port"],
            baud=int(self.settings["robot"]["baud"]),
        )
        self._apply_robot_settings()
        self.hand.set_belt_speed(int(self.settings["belt"]["motor_steps_s"]))
        self.hand.start_belt()

        self.threads = [
            threading.Thread(target=self._robot_worker, daemon=True),
            threading.Thread(target=self._vision_loop, daemon=True),
        ]
        self._running = True
        for thread in self.threads:
            thread.start()
        self._status("Sorter running")

    def stop(self):
        if not self._running:
            return
        self.stop_event.set()
        self.target_queue.put(None)
        if self.hand:
            self.hand.close()
        for thread in self.threads:
            thread.join(timeout=2)
        self.threads = []
        self._running = False
        self._status("Sorter stopped")

    def _apply_robot_settings(self):
        robot = self.settings["robot"]
        self.hand.OFFSET_TO_ROBOT = float(robot["offset_to_robot_mm"])
        self.hand.MAX_Y_REACH = float(robot["max_y_reach_mm"])
        self.hand.SAFE_Z = float(robot["safe_z_mm"])
        self.hand.PICK_Z = float(robot["pick_z_mm"])
        self.hand.LEAD_TIME = float(robot["lead_time_s"])
        self.hand.MOTOR_SPEED = int(robot["motor_speed"])

    def _robot_worker(self):
        belt_speed = float(self.settings["belt"]["speed_mm_s"])
        while not self.stop_event.is_set():
            track_id = self.target_queue.get()
            try:
                if track_id is None:
                    break
                item = self.tracker.get_data(track_id)
                if not item or "exit_time" not in item:
                    continue
                self._status(f"Task start: {item['label']} ID:{track_id}")
                if self.hand.is_catchable(item["exit_time"], belt_speed):
                    self.hand.execute_sort(
                        vision_x=item["robot_x"],
                        exit_time=item["exit_time"],
                        belt_speed=belt_speed,
                    )
                else:
                    self._status(f"Skipped ID:{track_id}: object past reach")
                self.tracker.mark_done(track_id)
                self.tracker.cleanup()
            except Exception as exc:
                self._status(f"Robot worker error: {exc}")
            finally:
                self.target_queue.task_done()

    def _vision_loop(self):
        camera = self.settings["camera"]
        cap = cv2.VideoCapture(int(camera["index"]))
        if not cap.isOpened():
            self._status(f"Could not open camera index {camera['index']}")
            self.stop_event.set()
            return

        try:
            while not self.stop_event.is_set():
                ret, frame = cap.read()
                if not ret:
                    time.sleep(0.01)
                    continue
                if bool(camera["rotate_180"]):
                    frame = cv2.rotate(frame, cv2.ROTATE_180)

                newly_exited, debug_frame = self.eye.get_targets(frame)
                if self.frame_callback:
                    rgb = cv2.cvtColor(debug_frame, cv2.COLOR_BGR2RGB)
                    self.frame_callback(rgb)

                for obj in newly_exited:
                    with self.ids_lock:
                        if obj["id"] in self.queued_ids:
                            continue
                        self.queued_ids.add(obj["id"])
                    self.tracker.add_object(
                        obj_id=obj["id"],
                        label=obj["label"],
                        robot_x=obj["robot_x"],
                        robot_y=obj["robot_y"],
                        exit_time=obj["exit_time"],
                    )
                    self.target_queue.put(obj["id"])
                    self._status(f"Queued pick for ID:{obj['id']} ({obj['label']})")
        finally:
            cap.release()
