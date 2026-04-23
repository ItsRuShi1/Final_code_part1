import os
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import cv2
import numpy as np
import serial
from PIL import Image, ImageTk

try:
    from app_settings import (
        get_box_size_mm,
        get_default_pixel_corners,
        load_settings,
        save_settings,
    )
except ImportError:
    pass  # We might need to handle or mock this

try:
    from sorter_backend import SorterBackend
except ImportError:
    pass

PREVIEW_WIDTH = 640
PREVIEW_HEIGHT = 480

# ── Dark Theme Palette ─────────────────────────────────────────────
BG_DARK = "#08111b"
BG_PANEL = "#0f1b2d"
BG_CARD = "#132338"
BG_CARD_ALT = "#182b44"
BG_INPUT = "#091521"
BORDER_SUBTLE = "#27415f"
BORDER_STRONG = "#3a5e85"
BG_ACCENT = BG_PANEL
BORDER_FOCUS = BORDER_STRONG

CLR_PRIMARY = "#4de2c5"
CLR_PRIMARY_DEEP = "#1f8d83"
CLR_DANGER = "#ff6b6b"
CLR_WARNING = "#f7b955"
CLR_INFO = "#77bdfb"
CLR_SECONDARY = "#9bb5d1"

TXT_PRIMARY = "#eff6ff"
TXT_SECONDARY = "#b7c7da"
TXT_MUTED = "#7f94ad"
TXT_DARK = "#061018"

FONT_FAMILY = "Segoe UI"
FONT_HEADING = (FONT_FAMILY, 10, "bold")
FONT_BODY = (FONT_FAMILY, 10)
FONT_SMALL = (FONT_FAMILY, 9)
FONT_TITLE = (FONT_FAMILY, 20, "bold")
FONT_SUBTITLE = (FONT_FAMILY, 10)
FONT_METRIC = (FONT_FAMILY, 14, "bold")

# ── Calibration Corner Definitions ─────────────────────────────────
CORNER_NAMES = ["Top-Left", "Top-Right", "Bottom-Right", "Bottom-Left"]
CORNER_SHORT = ["TL", "TR", "BR", "BL"]
CORNER_COLORS_BGR = [
    (0, 255, 0),     # TL = green
    (255, 165, 0),   # TR = orange
    (255, 0, 255),   # BR = magenta
    (0, 255, 255),   # BL = cyan
]
CORNER_COLORS_HEX = ["#00ff00", "#ffa500", "#ff00ff", "#00ffff"]
CORNER_DRAG_RADIUS = 18  # pixels in raw frame coords for drag hit-test


class UnifiedControlPanel:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Sorter Control Panel")
        self.root.geometry("1440x900")
        self.root.configure(bg=BG_DARK)
        self.root.minsize(1100, 700)

        self.settings = load_settings()
        self.vars = {}

        self.preview_mode = "live"
        self.calibration_points = [point[:] for point in self.settings["vision"]["pixel_corners"]]
        self.selected_point_index = 0
        self.speed_start_time = None
        self.latest_raw_shape = None
        self.latest_preview_frame = None
        self.preview_lock = threading.Lock()
        self.preview_photo = None
        self.last_raw_frame = None

        # Calibration wizard state
        self.calib_wizard_active = False   # True when doing step-by-step first-time placement
        self.calib_wizard_step = 0         # Which corner we're placing next (0-3)
        self.dragging_point = None         # Index of corner being dragged, or None

        self.camera_stop_event = threading.Event()
        self.camera_thread = None

        self.backend = SorterBackend(
            frame_callback=self._receive_backend_frame,
            status_callback=self._queue_status,
        )
        self.manual_ser = None

        self.status_var = tk.StringVar(value="System ready")
        self.selected_point_var = tk.StringVar(value="Point 1 - Top-Left")
        self.nudge_step_var = tk.StringVar(value="1")

        self._setup_theme()
        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        # Fullscreen bindings
        self.root.bind("<F11>", self.toggle_fullscreen)
        self.root.bind("<Escape>", self.exit_fullscreen)
        self._fullscreen = False
        
        self.current_preview_w = PREVIEW_WIDTH
        self.current_preview_h = PREVIEW_HEIGHT

        self.start_live_preview()
        self._schedule_preview_refresh()

    def toggle_fullscreen(self, event=None):
        self._fullscreen = not self._fullscreen
        self.root.attributes("-fullscreen", self._fullscreen)
        return "break"

    def exit_fullscreen(self, event=None):
        self._fullscreen = False
        self.root.attributes("-fullscreen", False)
        return "break"

    # ── Theme Configuration ────────────────────────────────────────
    def _setup_theme(self):
        style = ttk.Style()
        style.theme_use("clam")

        style.configure(".", background=BG_DARK, foreground=TXT_PRIMARY, font=FONT_BODY)
        style.configure("TFrame", background=BG_DARK)
        style.configure("Shell.TFrame", background=BG_PANEL)
        style.configure("Card.TFrame", background=BG_CARD)
        style.configure("Inset.TFrame", background=BG_CARD_ALT)
        style.configure("TLabel", background=BG_DARK, foreground=TXT_PRIMARY, font=FONT_BODY)
        style.configure("Card.TLabel", background=BG_CARD, foreground=TXT_PRIMARY, font=FONT_BODY)
        style.configure("Inset.TLabel", background=BG_CARD_ALT, foreground=TXT_PRIMARY, font=FONT_BODY)
        style.configure("Heading.TLabel", background=BG_CARD, foreground=TXT_MUTED, font=FONT_HEADING)
        style.configure("Title.TLabel", background=BG_CARD, foreground=TXT_PRIMARY, font=FONT_TITLE)
        style.configure("Subtitle.TLabel", background=BG_CARD, foreground=TXT_SECONDARY, font=FONT_SUBTITLE)
        style.configure("Muted.TLabel", background=BG_CARD, foreground=TXT_MUTED, font=FONT_SMALL)
        style.configure("Section.TLabel", background=BG_CARD, foreground=CLR_INFO, font=(FONT_FAMILY, 11, "bold"))
        style.configure("Metric.TLabel", background=BG_CARD_ALT, foreground=TXT_PRIMARY, font=FONT_METRIC)
        style.configure("MetricCaption.TLabel", background=BG_CARD_ALT, foreground=TXT_MUTED, font=FONT_SMALL)
        style.configure("WizardStep.TLabel", background=BG_CARD, foreground=CLR_WARNING, font=(FONT_FAMILY, 11, "bold"))
        style.configure("CoordLabel.TLabel", background=BG_CARD, foreground=TXT_SECONDARY, font=(FONT_FAMILY, 9))
        style.configure("FormLabel.TLabel", background=BG_CARD_ALT, foreground=TXT_SECONDARY, font=FONT_SMALL)
        style.configure("Hint.TLabel", background=BG_CARD_ALT, foreground=TXT_MUTED, font=FONT_SMALL)

        style.configure(
            "TButton",
            background=BG_CARD_ALT,
            foreground=TXT_PRIMARY,
            font=FONT_BODY,
            borderwidth=0,
            padding=(14, 9),
            focuscolor=BG_CARD_ALT,
        )
        style.map(
            "TButton",
            background=[("active", BORDER_STRONG), ("pressed", BORDER_STRONG)],
            foreground=[("active", TXT_PRIMARY)],
        )

        style.configure(
            "Primary.TButton",
            background=CLR_PRIMARY_DEEP,
            foreground=TXT_PRIMARY,
            font=FONT_BODY,
            padding=(14, 9),
            borderwidth=0,
            focuscolor=CLR_PRIMARY_DEEP,
        )
        style.map(
            "Primary.TButton",
            background=[("active", CLR_PRIMARY), ("pressed", CLR_PRIMARY)],
            foreground=[("active", TXT_DARK)],
        )

        style.configure(
            "Danger.TButton",
            background="#9f4354",
            foreground=TXT_PRIMARY,
            font=FONT_BODY,
            padding=(14, 9),
            borderwidth=0,
            focuscolor="#9f4354",
        )
        style.map(
            "Danger.TButton",
            background=[("active", CLR_DANGER), ("pressed", CLR_DANGER)],
            foreground=[("active", TXT_PRIMARY)],
        )

        style.configure(
            "Warning.TButton",
            background="#8f6a2e",
            foreground=TXT_PRIMARY,
            font=FONT_BODY,
            padding=(14, 9),
            borderwidth=0,
            focuscolor="#8f6a2e",
        )
        style.map(
            "Warning.TButton",
            background=[("active", CLR_WARNING), ("pressed", CLR_WARNING)],
            foreground=[("active", TXT_DARK)],
        )

        style.configure(
            "Info.TButton",
            background="#24557f",
            foreground=TXT_PRIMARY,
            font=FONT_BODY,
            padding=(14, 9),
            borderwidth=0,
            focuscolor="#24557f",
        )
        style.map(
            "Info.TButton",
            background=[("active", CLR_INFO), ("pressed", CLR_INFO)],
            foreground=[("active", TXT_DARK)],
        )

        style.configure(
            "TEntry",
            fieldbackground=BG_INPUT,
            foreground=TXT_PRIMARY,
            insertcolor=TXT_PRIMARY,
            borderwidth=1,
            padding=(8, 6),
            relief="flat",
        )
        style.map("TEntry", fieldbackground=[("focus", "#102133")])

        style.configure(
            "TCombobox",
            fieldbackground=BG_INPUT,
            foreground=TXT_PRIMARY,
            background=BG_CARD_ALT,
            arrowcolor=TXT_SECONDARY,
            borderwidth=1,
            padding=(4, 3),
        )
        style.map(
            "TCombobox",
            fieldbackground=[("focus", "#102133")],
            background=[("active", BORDER_STRONG)],
        )

        style.configure("TSeparator", background=BORDER_SUBTLE)
        style.configure(
            "Calib.Horizontal.TProgressbar",
            background=CLR_WARNING,
            troughcolor=BG_CARD_ALT,
            borderwidth=0,
            thickness=6,
        )

    # ── UI Construction ────────────────────────────────────────────
    def _build_ui(self):
        container = ttk.Frame(self.root, padding=16, style="Shell.TFrame")
        container.pack(fill="both", expand=True)
        container.grid_columnconfigure(0, weight=7)
        container.grid_columnconfigure(1, weight=4)
        container.grid_rowconfigure(0, weight=1)

        left = ttk.Frame(container, style="Shell.TFrame")
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        left.grid_rowconfigure(1, weight=1)
        left.grid_columnconfigure(0, weight=1)

        header_card = self._make_card(left)
        header_card.grid(row=0, column=0, sticky="ew", pady=(0, 12))
        header_inner = ttk.Frame(header_card, style="Card.TFrame")
        header_inner.pack(fill="x", padx=18, pady=18)
        header_inner.grid_columnconfigure(0, weight=1)
        header_inner.grid_columnconfigure(1, weight=0)

        title_block = ttk.Frame(header_inner, style="Card.TFrame")
        title_block.grid(row=0, column=0, sticky="w")
        ttk.Label(title_block, text="Robot Sorter", style="Title.TLabel").pack(anchor="w")
        ttk.Label(
            title_block,
            text="Industrial control dashboard for vision, belt timing, and robot pickup calibration",
            style="Subtitle.TLabel",
        ).pack(anchor="w", pady=(4, 10))

        quick_stats = ttk.Frame(title_block, style="Card.TFrame")
        quick_stats.pack(anchor="w")
        self._make_metric_chip(quick_stats, "Preview", "Live").pack(side="left", padx=(0, 10))
        self._make_metric_chip(quick_stats, "Calibration", "4 points").pack(side="left", padx=(0, 10))
        self._make_metric_chip(quick_stats, "Shortcuts", "F11 / Esc").pack(side="left")

        badge_block = ttk.Frame(header_inner, style="Card.TFrame")
        badge_block.grid(row=0, column=1, sticky="e")
        tk.Label(
            badge_block,
            text="CONTROL ROOM",
            bg=CLR_PRIMARY_DEEP,
            fg=TXT_PRIMARY,
            font=(FONT_FAMILY, 9, "bold"),
            padx=12,
            pady=6,
        ).pack(anchor="e")
        ttk.Label(badge_block, text="Keep conveyor, camera, and robot aligned", style="Muted.TLabel").pack(
            anchor="e",
            pady=(8, 0),
        )

        left_body = ttk.Frame(left, style="Shell.TFrame")
        left_body.grid(row=1, column=0, sticky="nsew")
        left_body.grid_columnconfigure(0, weight=1)
        left_body.grid_columnconfigure(1, weight=1)
        left_body.grid_rowconfigure(0, weight=1)

        preview_card = self._make_card(left_body)
        preview_card.grid(row=0, column=0, columnspan=2, sticky="nsew", pady=(0, 12))

        preview_header = ttk.Frame(preview_card, style="Card.TFrame")
        preview_header.pack(fill="x", padx=14, pady=(12, 8))
        preview_header.grid_columnconfigure(0, weight=1)
        ttk.Label(preview_header, text="Camera Feed", style="Section.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(
            preview_header,
            text="Live conveyor framing with calibration overlay and speed lines",
            style="Muted.TLabel",
        ).grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.mode_indicator = tk.Label(
            preview_header,
            text="LIVE",
            bg=BG_CARD_ALT,
            fg=CLR_PRIMARY,
            font=(FONT_FAMILY, 9, "bold"),
            padx=12,
            pady=6,
        )
        self.mode_indicator.grid(row=0, column=1, rowspan=2, sticky="e")

        preview_wrapper = tk.Frame(
            preview_card,
            bg="#02070d",
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            padx=2,
            pady=2,
            width=800,
            height=500,
        )
        preview_wrapper.pack_propagate(False)
        preview_wrapper.pack(fill="both", expand=True, padx=14, pady=(0, 12))
        self.preview_label = tk.Label(preview_wrapper, bg="black", cursor="crosshair")
        self.preview_label.pack(fill="both", expand=True)
        self.preview_label.bind("<Button-1>", self._on_preview_click)
        self.preview_label.bind("<B1-Motion>", self._on_preview_drag)
        self.preview_label.bind("<ButtonRelease-1>", self._on_preview_release)

        controls_card = self._make_card(left_body)
        controls_card.grid(row=1, column=0, sticky="nsew", padx=(0, 6))
        controls_body = ttk.Frame(controls_card, style="Card.TFrame")
        controls_body.pack(fill="both", expand=True, padx=14, pady=14)
        controls_body.grid_columnconfigure(0, weight=1)
        controls_body.grid_columnconfigure(1, weight=1)

        self._make_action_group(
            controls_body,
            0,
            0,
            "Run",
            "Switch between live monitoring and automatic sorting.",
            [
                ("Live Preview", "TButton", self.start_live_preview),
                ("Start Sorter", "Primary.TButton", self.start_sorter),
                ("Stop Sorter", "Danger.TButton", self.stop_sorter),
            ],
        )
        self._make_action_group(
            controls_body,
            0,
            1,
            "Calibration",
            "Place and fine-tune the conveyor corners used for perspective mapping.",
            [
                ("Enter Calibration", "Info.TButton", self.enter_calibration_mode),
                ("Reset Points", "TButton", self.reset_calibration),
                ("Save / Apply", "Primary.TButton", self.save_and_apply),
            ],
        )
        self._make_action_group(
            controls_body,
            1,
            0,
            "Gripper",
            "Manual 4th-servo jaw control for pickup testing.",
            [
                ("Close Gripper", "Primary.TButton", self.close_gripper),
                ("Open Gripper", "TButton", self.open_gripper),
            ],
        )
        self._make_action_group(
            controls_body,
            1,
            1,
            "Suction",
            "Manual vacuum output control for pump and valve wiring.",
            [
                ("Suction On", "Info.TButton", self.suction_on),
                ("Suction Off", "Warning.TButton", self.suction_off),
            ],
        )

        status_card = self._make_card(left_body)
        status_card.grid(row=1, column=1, sticky="nsew", padx=(6, 0))
        status_body = ttk.Frame(status_card, style="Card.TFrame")
        status_body.pack(fill="both", expand=True, padx=14, pady=14)
        ttk.Label(status_body, text="System Status", style="Section.TLabel").pack(anchor="w")
        ttk.Label(
            status_body,
            text="Use this panel as the live operator log while tuning the machine.",
            style="Muted.TLabel",
        ).pack(anchor="w", pady=(4, 10))

        status_inner = tk.Frame(
            status_body,
            bg=BG_CARD_ALT,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            padx=14,
            pady=14,
        )
        status_inner.pack(fill="both", expand=True)
        self.status_label = tk.Label(
            status_inner,
            textvariable=self.status_var,
            bg=BG_CARD_ALT,
            fg=TXT_PRIMARY,
            font=FONT_BODY,
            anchor="w",
            justify="left",
            wraplength=320,
        )
        self.status_label.pack(fill="x")

        timing_strip = ttk.Frame(status_body, style="Card.TFrame")
        timing_strip.pack(fill="x", pady=(12, 0))
        ttk.Button(timing_strip, text="Speed Start", style="Warning.TButton", command=self.capture_speed_start).pack(
            side="left",
            padx=(0, 6),
        )
        ttk.Button(timing_strip, text="Speed Finish", style="Warning.TButton", command=self.capture_speed_finish).pack(
            side="left"
        )

        zoom_card = self._make_card(left_body)
        zoom_card.grid(row=2, column=0, columnspan=2, sticky="ew")

        zoom_header = ttk.Frame(zoom_card, style="Card.TFrame")
        zoom_header.pack(fill="x", padx=14, pady=(12, 6))
        ttk.Label(zoom_header, text="Calibration Workspace", style="Section.TLabel").pack(side="left")
        ttk.Label(zoom_header, text="Corner positions and wizard guidance", style="Muted.TLabel").pack(
            side="left",
            padx=(12, 0),
        )

        self.wizard_frame = ttk.Frame(zoom_card, style="Card.TFrame")
        self.wizard_frame.pack(fill="x", padx=14, pady=(0, 6))
        self.wizard_step_label = ttk.Label(self.wizard_frame, text="", style="WizardStep.TLabel")
        self.wizard_step_label.pack(side="left")
        self.wizard_progress = ttk.Progressbar(
            self.wizard_frame,
            style="Calib.Horizontal.TProgressbar",
            orient="horizontal",
            length=150,
            mode="determinate",
            maximum=4,
            value=0,
        )
        self.wizard_progress.pack(side="right", padx=(8, 0))

        self.wizard_hint_label = ttk.Label(zoom_card, text="", style="CoordLabel.TLabel", wraplength=760)
        self.wizard_hint_label.pack(fill="x", padx=14, pady=(0, 10))

        self.coord_frame = ttk.Frame(zoom_card, style="Card.TFrame")
        self.coord_frame.pack(fill="x", padx=14, pady=(0, 10))
        self.corner_labels = []
        for i in range(4):
            corner_card = tk.Frame(
                self.coord_frame,
                bg=BG_CARD_ALT,
                highlightbackground=BORDER_SUBTLE,
                highlightthickness=1,
                padx=10,
                pady=8,
            )
            corner_card.pack(side="left", fill="x", expand=True, padx=(0, 8 if i < 3 else 0))
            tk.Label(
                corner_card,
                text=CORNER_SHORT[i],
                bg=BG_CARD_ALT,
                fg=CORNER_COLORS_HEX[i],
                font=(FONT_FAMILY, 9, "bold"),
            ).pack(anchor="w")
            lbl = tk.Label(
                corner_card,
                text="---",
                bg=BG_CARD_ALT,
                fg=TXT_SECONDARY,
                font=FONT_BODY,
                anchor="w",
            )
            lbl.pack(anchor="w", pady=(4, 0))
            self.corner_labels.append(lbl)

        point_buttons = ttk.Frame(zoom_card, style="Card.TFrame")
        point_buttons.pack(fill="x", padx=14, pady=(0, 12))
        ttk.Button(point_buttons, text="Save Points", style="Primary.TButton", command=self.save_calibration_points).pack(
            side="left",
            padx=(0, 6),
        )
        ttk.Button(point_buttons, text="Load Saved", style="TButton", command=self.load_saved_calibration).pack(
            side="left",
            padx=(0, 6),
        )
        ttk.Button(
            point_buttons,
            text="Re-click All 4",
            style="Info.TButton",
            command=self.start_calibration_wizard,
        ).pack(side="left", padx=(0, 6))
        ttk.Button(point_buttons, text="Cancel", style="Danger.TButton", command=self.cancel_calibration).pack(
            side="left"
        )

        self._update_wizard_ui()

        right_outer = ttk.Frame(container, style="Shell.TFrame")
        right_outer.grid(row=0, column=1, sticky="nsew")
        right_outer.grid_rowconfigure(0, weight=1)
        right_outer.grid_columnconfigure(0, weight=1)

        self._settings_canvas = tk.Canvas(right_outer, bg=BG_DARK, highlightthickness=0, bd=0)
        scrollbar = ttk.Scrollbar(right_outer, orient="vertical", command=self._settings_canvas.yview)
        self._settings_canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.grid(row=0, column=1, sticky="ns")
        self._settings_canvas.grid(row=0, column=0, sticky="nsew")

        self._settings_inner = ttk.Frame(self._settings_canvas, style="Shell.TFrame")
        self._settings_canvas_window = self._settings_canvas.create_window((0, 0), window=self._settings_inner, anchor="nw")

        self._settings_inner.bind("<Configure>", self._on_settings_configure)
        self._settings_canvas.bind("<Configure>", self._on_canvas_configure)
        self._settings_canvas.bind_all("<MouseWheel>", self._on_mousewheel)

        right = self._settings_inner
        right.grid_columnconfigure(0, weight=1)

        settings_header_card = self._make_card_grid(right)
        settings_header_card.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        ttk.Label(settings_header_card, text="Machine Settings", style="Title.TLabel").pack(
            padx=16,
            pady=(14, 6),
            anchor="w",
        )
        ttk.Label(
            settings_header_card,
            text="Structured setup for the camera, conveyor, vision box, and robot timing.",
            style="Muted.TLabel",
        ).pack(padx=16, pady=(0, 14), anchor="w")

        width = self.settings["vision"]["physical_corners_mm"][1][0] - self.settings["vision"]["physical_corners_mm"][0][0]
        height = self.settings["vision"]["physical_corners_mm"][2][1] - self.settings["vision"]["physical_corners_mm"][1][1]

        section_defs = [
            (
                "Camera and Conveyor",
                "Capture source and belt motion values used during live tracking.",
                [
                    ("Camera Index", "camera.index", self.settings["camera"]["index"]),
                    ("Rotate 180 deg", "camera.rotate_180", self.settings["camera"]["rotate_180"]),
                    ("Belt Speed (mm/s)", "belt.speed_mm_s", self.settings["belt"]["speed_mm_s"]),
                    ("Belt Motor (steps/s)", "belt.motor_steps_s", self.settings["belt"]["motor_steps_s"]),
                    ("Speed Start Ratio", "belt.speed_start_ratio", self.settings["belt"]["speed_start_ratio"]),
                    ("Speed Finish Ratio", "belt.speed_finish_ratio", self.settings["belt"]["speed_finish_ratio"]),
                ],
            ),
            (
                "Vision Mapping",
                "Physical belt dimensions and target exit behavior for the camera box.",
                [
                    ("Width (mm)", "vision.width_mm", width),
                    ("Height (mm)", "vision.height_mm", height),
                    ("Exit Threshold Ratio", "vision.exit_threshold_ratio", self.settings["vision"]["exit_threshold_ratio"]),
                    ("Missing Frames", "vision.missing_tolerance_frames", self.settings["vision"]["missing_tolerance_frames"]),
                ],
            ),
            (
                "Robot Motion",
                "Serial connection and pickup geometry used by the robot controller.",
                [
                    ("Serial Port", "robot.serial_port", self.settings["robot"]["serial_port"]),
                    ("Baud Rate", "robot.baud", self.settings["robot"]["baud"]),
                    ("Offset to Robot (mm)", "robot.offset_to_robot_mm", self.settings["robot"]["offset_to_robot_mm"]),
                    ("Max Y Reach (mm)", "robot.max_y_reach_mm", self.settings["robot"]["max_y_reach_mm"]),
                    ("Safe Z (mm)", "robot.safe_z_mm", self.settings["robot"]["safe_z_mm"]),
                    ("Pick Z (mm)", "robot.pick_z_mm", self.settings["robot"]["pick_z_mm"]),
                    ("Lead Time (s)", "robot.lead_time_s", self.settings["robot"]["lead_time_s"]),
                    ("Motor Speed", "robot.motor_speed", self.settings["robot"]["motor_speed"]),
                ],
            ),
        ]

        row = 1
        for title, description, entries in section_defs:
            row = self._add_settings_section(right, row, title, description, entries)

    def _make_card(self, parent):
        card = tk.Frame(
            parent,
            bg=BG_CARD,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            bd=0,
        )
        return card

    def _make_card_grid(self, parent):
        card = tk.Frame(
            parent,
            bg=BG_CARD,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            bd=0,
        )
        return card

    def _make_metric_chip(self, parent, caption, value):
        chip = tk.Frame(
            parent,
            bg=BG_CARD_ALT,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            bd=0,
            padx=12,
            pady=10,
        )
        tk.Label(chip, text=value, bg=BG_CARD_ALT, fg=TXT_PRIMARY, font=FONT_METRIC).pack(anchor="w")
        tk.Label(chip, text=caption, bg=BG_CARD_ALT, fg=TXT_MUTED, font=FONT_SMALL).pack(anchor="w", pady=(2, 0))
        return chip

    def _make_action_group(self, parent, row, column, title, description, actions):
        group = tk.Frame(
            parent,
            bg=BG_CARD_ALT,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            bd=0,
            padx=12,
            pady=12,
        )
        group.grid(row=row, column=column, sticky="nsew", padx=(0, 8 if column == 0 else 0), pady=(0, 10))
        tk.Label(group, text=title, bg=BG_CARD_ALT, fg=CLR_INFO, font=(FONT_FAMILY, 11, "bold")).pack(anchor="w")
        tk.Label(
            group,
            text=description,
            bg=BG_CARD_ALT,
            fg=TXT_MUTED,
            font=FONT_SMALL,
            wraplength=280,
            justify="left",
        ).pack(anchor="w", pady=(4, 10))
        for text, style_name, command in actions:
            ttk.Button(group, text=text, style=style_name, command=command).pack(fill="x", pady=(0, 6))

    def _add_settings_section(self, parent, row, title, description, entries):
        card = self._make_card_grid(parent)
        card.grid(row=row, column=0, sticky="ew", pady=(0, 10))
        header = ttk.Frame(card, style="Card.TFrame")
        header.pack(fill="x", padx=14, pady=(12, 6))
        ttk.Label(header, text=title, style="Section.TLabel").pack(anchor="w")
        ttk.Label(header, text=description, style="Muted.TLabel", wraplength=420).pack(anchor="w", pady=(4, 0))

        body = tk.Frame(
            card,
            bg=BG_CARD_ALT,
            highlightbackground=BORDER_SUBTLE,
            highlightthickness=1,
            bd=0,
            padx=12,
            pady=12,
        )
        body.pack(fill="x", padx=14, pady=(0, 14))
        body.grid_columnconfigure(0, weight=1)
        body.grid_columnconfigure(1, weight=1)

        entry_row = 0
        for label, key, value in entries:
            entry_row = self._add_entry(body, entry_row, label, key, value)

        return row + 1

    def _add_entry(self, parent, row, label, key, value):
        lbl = tk.Label(parent, text=label, bg=BG_CARD_ALT, fg=TXT_SECONDARY, font=FONT_SMALL, anchor="w")
        lbl.grid(row=row, column=0, sticky="w", padx=(0, 12), pady=(0, 4))
        var = tk.StringVar(value=str(value))
        entry = ttk.Entry(parent, textvariable=var, width=22)
        entry.grid(row=row, column=1, sticky="ew", pady=(0, 10))
        self.vars[key] = var
        return row + 1

    def _on_settings_configure(self, event):
        self._settings_canvas.configure(scrollregion=self._settings_canvas.bbox("all"))

    def _on_canvas_configure(self, event):
        self._settings_canvas.itemconfig(self._settings_canvas_window, width=event.width)

    def _on_mousewheel(self, event):
        try:
            canvas_x = self._settings_canvas.winfo_rootx()
            canvas_y = self._settings_canvas.winfo_rooty()
            canvas_w = self._settings_canvas.winfo_width()
            canvas_h = self._settings_canvas.winfo_height()
            if canvas_x <= event.x_root <= canvas_x + canvas_w and canvas_y <= event.y_root <= canvas_y + canvas_h:
                self._settings_canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
        except Exception:
            pass

    # ── Wizard UI Updates ──────────────────────────────────────────
    def _update_wizard_ui(self):
        if self.preview_mode == "calibration":
            if self.calib_wizard_active:
                step = self.calib_wizard_step + 1
                name = CORNER_NAMES[self.calib_wizard_step] if self.calib_wizard_step < 4 else "Done"
                self.wizard_step_label.configure(text=f"Step {step}/4 — Click the {name} corner")
                self.wizard_progress.configure(value=self.calib_wizard_step)
                hints = [
                    "Click the TOP-LEFT corner of the conveyor belt area",
                    "Click the TOP-RIGHT corner of the conveyor belt area",
                    "Click the BOTTOM-RIGHT corner of the conveyor belt area",
                    "Click the BOTTOM-LEFT corner to complete the rectangle",
                ]
                hint = hints[self.calib_wizard_step] if self.calib_wizard_step < 4 else "All corners placed! Fine-tune with arrows, then Save."
                self.wizard_hint_label.configure(text=hint)
            else:
                self.wizard_step_label.configure(text="Adjust Mode")
                self.wizard_progress.configure(value=4)
                self.wizard_hint_label.configure(
                    text="Click near a corner to select it, or drag corners to reposition."
                )
        else:
            self.wizard_step_label.configure(text="")
            self.wizard_progress.configure(value=0)
            self.wizard_hint_label.configure(text="Press Enter Calibration to begin corner setup")

        for i in range(4):
            if i < len(self.calibration_points):
                pt = self.calibration_points[i]
                self.corner_labels[i].configure(text=f"[{pt[0]}, {pt[1]}]")
            else:
                self.corner_labels[i].configure(text="---")

    # ── Mode Indicator Updates ─────────────────────────────────────
    def _update_mode_indicator(self, mode_text, color):
        self.mode_indicator.configure(text=mode_text.replace("● ", ""), fg=color)

    def _parse_bool(self, raw):
        return str(raw).strip().lower() in {"1", "true", "yes", "y", "on"}

    def _queue_status(self, message):
        self.root.after(0, lambda: self.status_var.set(message))

    def _receive_backend_frame(self, frame):
        with self.preview_lock:
            self.latest_raw_shape = frame.shape[:2]
            self.last_raw_frame = frame.copy()
            self.latest_preview_frame = self._decorate_frame(frame.copy())

    def _schedule_preview_refresh(self):
        with self.preview_lock:
            frame = None if self.latest_preview_frame is None else self.latest_preview_frame.copy()

        if frame is not None:
            image = Image.fromarray(frame)
            self.preview_photo = ImageTk.PhotoImage(image=image)
            self.preview_label.configure(image=self.preview_photo)
            
            w = self.preview_label.winfo_width()
            h = self.preview_label.winfo_height()
            if w > 10 and h > 10 and self.latest_raw_shape is not None:
                fh, fw = self.latest_raw_shape
                aspect_ratio = fw / max(1, fh)
                
                target_w = w
                target_h = int(w / aspect_ratio)
                if target_h > h:
                    target_h = h
                    target_w = int(h * aspect_ratio)
                    
                self.current_preview_w = max(1, target_w)
                self.current_preview_h = max(1, target_h)
            else:
                self.current_preview_w = PREVIEW_WIDTH
                self.current_preview_h = PREVIEW_HEIGHT

        self._update_wizard_ui()
        self.root.after(15, self._schedule_preview_refresh)

    def _line_pixels(self, transform_matrix, y_mm, x_min, x_max):
        mm_points = np.array([[[x_min, y_mm]], [[x_max, y_mm]]], dtype=np.float32)
        inverse = np.linalg.inv(transform_matrix)
        px_points = cv2.perspectiveTransform(mm_points, inverse)
        return tuple(np.int32(px_points[0][0])), tuple(np.int32(px_points[1][0]))

    def _decorate_frame(self, frame):
        settings = self.settings
        is_calib = self.preview_mode == "calibration"

        if is_calib and len(self.calibration_points) == 4:
            px_corners = np.array(self.calibration_points, dtype=np.int32)
        else:
            px_corners = np.array(settings["vision"]["pixel_corners"], dtype=np.int32)

        if len(self.calibration_points) == 4 and is_calib:
            for i in range(4):
                pt1 = tuple(self.calibration_points[i])
                pt2 = tuple(self.calibration_points[(i + 1) % 4])
                cv2.line(frame, pt1, pt2, (0, 255, 255), 2)
        else:
            cv2.polylines(frame, [px_corners], True, (0, 255, 255), 2)

        if is_calib:
            for index, point in enumerate(self.calibration_points):
                color = CORNER_COLORS_BGR[index]
                is_selected = (index == self.selected_point_index)
                radius = 10 if is_selected else 6
                thickness = -1

                if is_selected:
                    cv2.circle(frame, tuple(point), radius + 4, (255, 255, 255), 2)

                cv2.circle(frame, tuple(point), radius, color, thickness)

                label_text = f"{CORNER_SHORT[index]}"
                text_size = cv2.getTextSize(label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0]
                label_x = point[0] + 14
                label_y = point[1] - 10

                cv2.rectangle(frame,
                              (label_x - 2, label_y - text_size[1] - 4),
                              (label_x + text_size[0] + 4, label_y + 4),
                              (0, 0, 0), -1)
                cv2.rectangle(frame,
                              (label_x - 2, label_y - text_size[1] - 4),
                              (label_x + text_size[0] + 4, label_y + 4),
                              color, 1)
                cv2.putText(frame, label_text, (label_x, label_y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)

                coord_text = f"({point[0]},{point[1]})"
                cv2.putText(frame, coord_text, (label_x, label_y + 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)

        try:
            mm_corners = np.array(settings["vision"]["physical_corners_mm"], dtype=np.float32)
            transform_matrix = cv2.getPerspectiveTransform(px_corners.astype(np.float32), mm_corners)
            box_size = get_box_size_mm(settings)
            start_y_mm = box_size["height"] * float(settings["belt"]["speed_start_ratio"])
            finish_y_mm = box_size["height"] * float(settings["belt"]["speed_finish_ratio"])
            x_values = [point[0] for point in settings["vision"]["physical_corners_mm"]]
            x_min = float(min(x_values))
            x_max = float(max(x_values))
            start_a, start_b = self._line_pixels(transform_matrix, start_y_mm, x_min, x_max)
            finish_a, finish_b = self._line_pixels(transform_matrix, finish_y_mm, x_min, x_max)
            cv2.line(frame, start_a, start_b, (0, 255, 0), 2)
            cv2.line(frame, finish_a, finish_b, (0, 0, 255), 2)
        except Exception:
            pass

        if self.speed_start_time is not None:
            cv2.putText(frame, f"Timing {time.time() - self.speed_start_time:.2f}s",
                        (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

        if is_calib:
            banner_h = 32
            overlay = frame[:banner_h, :].copy()
            cv2.rectangle(frame, (0, 0), (frame.shape[1], banner_h), (0, 0, 0), -1)
            cv2.addWeighted(overlay, 0.3, frame[:banner_h, :], 0.7, 0, frame[:banner_h, :])

            if self.calib_wizard_active and self.calib_wizard_step < 4:
                banner_text = f"CALIBRATION — Step {self.calib_wizard_step + 1}/4: Click the {CORNER_NAMES[self.calib_wizard_step]} corner"
            else:
                banner_text = "CALIBRATION — Drag corners or click to select"
            cv2.putText(frame, banner_text, (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)

        return frame

    # ── Camera & Preview ───────────────────────────────────────────
    def start_live_preview(self):
        self.stop_sorter()
        self.preview_mode = "live"
        self.calib_wizard_active = False
        self._start_camera_thread()
        self.status_var.set("⬤  Live preview running")
        self._update_mode_indicator("● LIVE", CLR_PRIMARY)

    def _start_camera_thread(self):
        if self.camera_thread is not None and self.camera_thread.is_alive():
            return
        self.camera_stop_event.clear()
        self.camera_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self.camera_thread.start()

    def _stop_camera_thread(self):
        self.camera_stop_event.set()
        if self.camera_thread is not None:
            self.camera_thread.join(timeout=2)
        self.camera_thread = None

    def _camera_loop(self):
        settings = self.settings
        cap = cv2.VideoCapture(int(settings["camera"]["index"]))
        if not cap.isOpened():
            self._queue_status(f"Could not open camera index {settings['camera']['index']}")
            return
        try:
            while not self.camera_stop_event.is_set():
                ret, frame = cap.read()
                if not ret:
                    continue
                if bool(settings["camera"]["rotate_180"]):
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                
                decorated = self._decorate_frame(frame.copy())
                target_w = getattr(self, "current_preview_w", PREVIEW_WIDTH)
                target_h = getattr(self, "current_preview_h", PREVIEW_HEIGHT)
                
                fh, fw = decorated.shape[:2]
                if target_w != fw or target_h != fh:
                    resized = cv2.resize(decorated, (target_w, target_h), interpolation=cv2.INTER_NEAREST)
                else:
                    resized = decorated
                
                rgb_frame = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
                    
                with self.preview_lock:
                    self.latest_raw_shape = frame.shape[:2]
                    self.last_raw_frame = frame.copy()
                    self.latest_preview_frame = rgb_frame
        finally:
            cap.release()

    # ── Calibration Mode ───────────────────────────────────────────
    def enter_calibration_mode(self):
        self.stop_sorter()
        self.preview_mode = "calibration"
        self.calib_wizard_active = False
        self.load_saved_calibration()
        self._start_camera_thread()
        self.status_var.set("⬤  Calibration mode — drag corners or click to select")
        self._update_mode_indicator("● CALIBRATING", CLR_WARNING)

    def start_calibration_wizard(self):
        self.stop_sorter()
        self.preview_mode = "calibration"
        self.calib_wizard_active = True
        self.calib_wizard_step = 0
        self.calibration_points = []
        self._start_camera_thread()
        self.status_var.set(f"⬤  Step 1/4 — Click the {CORNER_NAMES[0]} corner of the belt")
        self._update_mode_indicator("● CALIBRATING", CLR_WARNING)

    def cancel_calibration(self):
        self.calib_wizard_active = False
        self.load_saved_calibration()
        self.preview_mode = "live"
        self.status_var.set("⬤  Calibration cancelled — reverted to saved points")
        self._update_mode_indicator("● LIVE", CLR_PRIMARY)

    def reset_calibration(self):
        default_points = get_default_pixel_corners()
        self.settings["vision"]["pixel_corners"] = [point[:] for point in default_points]
        save_settings(self.settings)
        self.calibration_points = [point[:] for point in default_points]
        self.selected_point_index = 0
        self.selected_point_var.set(f"Point 1 — {CORNER_NAMES[0]}")
        self.preview_mode = "live"
        self.calib_wizard_active = False
        self.status_var.set("⬤  Reset to the original default vision box")
        self._update_mode_indicator("● LIVE", CLR_PRIMARY)

    def load_saved_calibration(self):
        self.settings = load_settings()
        self.calibration_points = [point[:] for point in self.settings["vision"]["pixel_corners"]]
        self.selected_point_index = 0
        self.selected_point_var.set(f"Point 1 — {CORNER_NAMES[0]}")
        self.status_var.set("⬤  Loaded saved calibration points")

    def save_calibration_points(self):
        if len(self.calibration_points) != 4:
            messagebox.showerror("Calibration", "Exactly 4 calibration points are required.")
            return

        unique_points = {tuple(point) for point in self.calibration_points}
        if len(unique_points) < 4:
            messagebox.showerror("Calibration", "All 4 points must be different.")
            return

        self.settings["vision"]["pixel_corners"] = [point[:] for point in self.calibration_points]
        save_settings(self.settings)
        self.preview_mode = "live"
        self.calib_wizard_active = False
        self.status_var.set("⬤  ✓ Calibration saved successfully!")
        self._update_mode_indicator("● LIVE", CLR_PRIMARY)

    # ── Preview Click / Drag Handling ──────────────────────────────
    def _preview_to_raw(self, event_x, event_y):
        if self.latest_raw_shape is None:
            return None, None
            
        w = self.preview_label.winfo_width()
        h = self.preview_label.winfo_height()
        
        target_w = getattr(self, 'current_preview_w', PREVIEW_WIDTH)
        target_h = getattr(self, 'current_preview_h', PREVIEW_HEIGHT)
        
        offset_x = max(0, (w - target_w) // 2)
        offset_y = max(0, (h - target_h) // 2)
        
        adj_x = event_x - offset_x
        adj_y = event_y - offset_y
        
        adj_x = max(0, min(target_w - 1, adj_x))
        adj_y = max(0, min(target_h - 1, adj_y))
            
        height, width = self.latest_raw_shape
        x = int(adj_x * width / max(1, target_w))
        y = int(adj_y * height / max(1, target_h))
        return x, y

    def _find_nearest_point(self, raw_x, raw_y):
        if not self.calibration_points:
            return -1
        best_idx = -1
        best_dist = float("inf")
        for i, pt in enumerate(self.calibration_points):
            dist = ((pt[0] - raw_x) ** 2 + (pt[1] - raw_y) ** 2) ** 0.5
            if dist < best_dist:
                best_dist = dist
                best_idx = i
        if best_dist <= CORNER_DRAG_RADIUS:
            return best_idx
        return -1

    def _on_preview_click(self, event):
        if self.preview_mode != "calibration" or self.latest_raw_shape is None:
            return

        raw_x, raw_y = self._preview_to_raw(event.x, event.y)
        if raw_x is None:
            return

        if self.calib_wizard_active and self.calib_wizard_step < 4:
            self.calibration_points.append([raw_x, raw_y])
            placed = self.calib_wizard_step
            self.selected_point_index = placed
            self.selected_point_var.set(f"Point {placed + 1} — {CORNER_NAMES[placed]}")
            self.calib_wizard_step += 1

            if self.calib_wizard_step >= 4:
                self.calib_wizard_active = False
                self.status_var.set("⬤  All 4 corners placed! Fine-tune with arrows/drag, then Save Points")
            else:
                next_name = CORNER_NAMES[self.calib_wizard_step]
                self.status_var.set(
                    f"⬤  ✓ {CORNER_NAMES[placed]} placed — now click the {next_name} corner"
                )
            return

        nearest = self._find_nearest_point(raw_x, raw_y)
        if nearest >= 0:
            self.selected_point_index = nearest
            self.selected_point_var.set(f"Point {nearest + 1} — {CORNER_NAMES[nearest]}")
            self.dragging_point = nearest
            name = CORNER_NAMES[nearest]
            pt = self.calibration_points[nearest]
            self.status_var.set(f"⬤  Selected {name} [{pt[0]}, {pt[1]}] — drag to move")
        else:
            if len(self.calibration_points) == 4:
                self.calibration_points[self.selected_point_index] = [raw_x, raw_y]
                name = CORNER_NAMES[self.selected_point_index]
                self.status_var.set(f"⬤  Moved {name} to [{raw_x}, {raw_y}]")

    def _on_preview_drag(self, event):
        if self.preview_mode != "calibration" or self.dragging_point is None:
            return

        raw_x, raw_y = self._preview_to_raw(event.x, event.y)
        if raw_x is None:
            return

        height, width = self.latest_raw_shape
        raw_x = max(0, min(width - 1, raw_x))
        raw_y = max(0, min(height - 1, raw_y))

        idx = self.dragging_point
        self.calibration_points[idx] = [raw_x, raw_y]

    def _on_preview_release(self, event):
        if self.dragging_point is not None:
            idx = self.dragging_point
            if idx < len(self.calibration_points):
                pt = self.calibration_points[idx]
                name = CORNER_NAMES[idx]
                self.status_var.set(f"⬤  {name} placed at [{pt[0]}, {pt[1]}]")
        self.dragging_point = None

    # ── Speed Calibration ──────────────────────────────────────────
    def capture_speed_start(self):
        self.speed_start_time = time.time()
        self.status_var.set("⬤  Speed timing started — press Speed Finish when the object crosses the red line")

    def capture_speed_finish(self):
        if self.speed_start_time is None:
            self.status_var.set("⬤  Press Speed Start first")
            return

        elapsed = time.time() - self.speed_start_time
        box_size = get_box_size_mm(self.settings)
        start_ratio = float(self.settings["belt"]["speed_start_ratio"])
        finish_ratio = float(self.settings["belt"]["speed_finish_ratio"])
        measurement_dist = box_size["height"] * (finish_ratio - start_ratio)

        if measurement_dist <= 0:
            messagebox.showerror("Invalid ratios", "Finish ratio must be greater than start ratio.")
            return

        speed = measurement_dist / elapsed
        self.settings["belt"]["speed_mm_s"] = round(speed, 3)
        self.vars["belt.speed_mm_s"].set(str(round(speed, 3)))
        save_settings(self.settings)

        self.speed_start_time = None
        self.status_var.set(f"⬤  Saved belt speed: {speed:.3f} mm/s")

    # ── Settings Form ──────────────────────────────────────────────
    # Manual robot controls
    def _get_robot_port_settings(self):
        try:
            port = self.vars["robot.serial_port"].get().strip()
            baud = int(self.vars["robot.baud"].get())
        except Exception:
            port = self.settings["robot"]["serial_port"]
            baud = int(self.settings["robot"]["baud"])
        return port, baud

    def _send_robot_command(self, command, status_message):
        try:
            if self.backend.is_running() and self.backend.hand is not None:
                self.backend.hand.send(command)
            else:
                port, baud = self._get_robot_port_settings()
                if self.manual_ser is None or not self.manual_ser.is_open:
                    self.manual_ser = serial.Serial(port, baud, timeout=0.1)
                    time.sleep(2)
                self.manual_ser.write(f"{command}\n".encode("utf-8"))
                time.sleep(0.03)
            self.status_var.set(status_message)
        except Exception as exc:
            messagebox.showerror("Robot command failed", str(exc))
            self.status_var.set(f"Command failed: {exc}")

    def close_gripper(self):
        self._send_robot_command("grip", "Gripper closed")

    def open_gripper(self):
        self._send_robot_command("open_gripper", "Gripper open")

    def suction_on(self):
        self._send_robot_command("suction_on", "Suction on")

    def suction_off(self):
        self._send_robot_command("suction_off", "Suction off")

    def _read_form_settings(self):
        width = float(self.vars["vision.width_mm"].get())
        height = float(self.vars["vision.height_mm"].get())

        updated = load_settings()
        updated["camera"]["index"] = int(self.vars["camera.index"].get())
        updated["camera"]["rotate_180"] = self._parse_bool(self.vars["camera.rotate_180"].get())

        updated["belt"]["speed_mm_s"] = float(self.vars["belt.speed_mm_s"].get())
        updated["belt"]["motor_steps_s"] = int(self.vars["belt.motor_steps_s"].get())
        updated["belt"]["speed_start_ratio"] = float(self.vars["belt.speed_start_ratio"].get())
        updated["belt"]["speed_finish_ratio"] = float(self.vars["belt.speed_finish_ratio"].get())

        updated["vision"]["physical_corners_mm"] = [
            [0.0, 0.0],
            [width, 0.0],
            [width, height],
            [0.0, height],
        ]
        updated["vision"]["exit_threshold_ratio"] = float(self.vars["vision.exit_threshold_ratio"].get())
        updated["vision"]["missing_tolerance_frames"] = int(self.vars["vision.missing_tolerance_frames"].get())

        updated["robot"]["serial_port"] = self.vars["robot.serial_port"].get().strip()
        updated["robot"]["baud"] = int(self.vars["robot.baud"].get())
        updated["robot"]["offset_to_robot_mm"] = float(self.vars["robot.offset_to_robot_mm"].get())
        updated["robot"]["max_y_reach_mm"] = float(self.vars["robot.max_y_reach_mm"].get())
        updated["robot"]["safe_z_mm"] = float(self.vars["robot.safe_z_mm"].get())
        updated["robot"]["pick_z_mm"] = float(self.vars["robot.pick_z_mm"].get())
        updated["robot"]["lead_time_s"] = float(self.vars["robot.lead_time_s"].get())
        updated["robot"]["motor_speed"] = int(self.vars["robot.motor_speed"].get())

        return updated

    def save_and_apply(self):
        try:
            self.settings = self._read_form_settings()
            save_settings(self.settings)

            was_running = self.backend.is_running()
            self._stop_camera_thread()
            if was_running:
                self.backend.stop()
                self.backend = SorterBackend(
                    frame_callback=self._receive_backend_frame,
                    status_callback=self._queue_status,
                )
                self.backend.start()
                self.preview_mode = "sorter"
                self.status_var.set("⬤  Settings saved — backend restarted")
                self._update_mode_indicator("● SORTING", CLR_DANGER)
            else:
                self.start_live_preview()
                self.status_var.set("⬤  Settings saved and applied")
        except Exception as exc:
            messagebox.showerror("Invalid input", str(exc))

    def start_sorter(self):
        try:
            self.settings = self._read_form_settings()
            save_settings(self.settings)
            self._stop_camera_thread()

            if self.backend.is_running():
                self.backend.stop()
                self.backend = SorterBackend(
                    frame_callback=self._receive_backend_frame,
                    status_callback=self._queue_status,
                )

            self.preview_mode = "sorter"
            self.backend.start()
            self._update_mode_indicator("● SORTING", CLR_DANGER)
        except Exception as exc:
            messagebox.showerror("Start failed", str(exc))

    def stop_sorter(self):
        if self.backend.is_running():
            self.backend.stop()
        self._start_camera_thread()
        if self.preview_mode == "sorter":
            self.preview_mode = "live"
            self._update_mode_indicator("● LIVE", CLR_PRIMARY)

    def _on_close(self):
        self._stop_camera_thread()
        if self.backend.is_running():
            self.backend.stop()
        if self.manual_ser is not None and self.manual_ser.is_open:
            self.manual_ser.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    UnifiedControlPanel(root)
    root.mainloop()


if __name__ == "__main__":
    main()
