#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GarruchoControl - aplicación unificada de monitorización y configuración Arduino."""
from __future__ import annotations

import csv
import ctypes
import json
import os
import queue
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import zipfile
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
import tkinter as tk
import tkinter.font as tkfont

APP_NAME = "GarruchoControl"
DEFAULT_BUTTON_PINS = [2, 3, 5, 6, 7, 9, 10, 14, 16, 8]
DEFAULT_CONFIG = {
    "board": "Arduino Pro Micro (HID)",
    "pot_pin": "A1",
    "axis_out": "THROTTLE",
    "device_id": 3,
    "analog_enabled": 1,
    "cal_dir": 0,
    "cal_span": 45,
    "output_hyst": 2,
    "gesture_enabled": 1,
    "gesture_button_a": 0,
    "gesture_button_b": 9,
    "gesture_hold_ms": 1800,
    "extra_deadzone_adc": 0,
    "top_margin_pct": 3.0,
    "min_span": 45,
    "deadzone_min": 8,
    "deadzone_max": 50,
    "dir_extra": 20,
    "confirm_ms": 120,
    "save_rest_ms": 400,
    "debounce_ms": 10,
    "loop_ms": 4,
    "alpha_slow": 0.08,
    "alpha_medium": 0.25,
    "alpha_fast": 0.65,
    "virtual_button_id": 31,
    "virtual_button_on": 150,
    "virtual_button_off": 135,
    "dtr": True,
    "buttons": [{"pin": p, "id": i, "label": f"Pin {p}", "active_low": True} for i, p in enumerate(DEFAULT_BUTTON_PINS)],
}
BOARD_CHOICES = [
    "Arduino Pro Micro / Leonardo (HID)",
    "Arduino Pro Micro (HID)",
    "Arduino Pro Micro (3.3V / 8MHz) (HID)",
    "Arduino Leonardo (HID)",
    "Arduino Micro (HID)",
    "Arduino Uno / Nano (Serie)",
    "Arduino Uno (Serie)",
    "Arduino Nano (Serie)",
    "Arduino Nano (Old Bootloader) (Serie)",
    "Arduino Mega 2560 (Serie)",
    "ESP32 (Serie; requiere firmware compatible)",
    "RP2040 / Pico (Serie; requiere firmware compatible)",
    "Solo botonera (Serie)",
    "Dispositivo personalizado (Serie)",
]

# Fabricantes USB de placas Arduino; los tres primeros son placas con USB propio.
NATIVE_VIDS = (0x2341, 0x2A03, 0x1B4F)
KNOWN_VIDS = NATIVE_VIDS + (0x1A86, 0x10C4, 0x0403, 0x067B)
BOARD_BY_PID = {
    0x0036: "Arduino Leonardo (HID)", 0x8036: "Arduino Leonardo (HID)",
    0x0037: "Arduino Micro (HID)", 0x8037: "Arduino Micro (HID)",
    0x0237: "Arduino Micro (HID)", 0x8237: "Arduino Micro (HID)",
    0x0001: "Arduino Uno (Serie)", 0x0043: "Arduino Uno (Serie)", 0x0243: "Arduino Uno (Serie)",
    0x0010: "Arduino Mega 2560 (Serie)", 0x0042: "Arduino Mega 2560 (Serie)", 0x0242: "Arduino Mega 2560 (Serie)",
}
MAX_LOG_ROWS = 5000
AXIS_CHOICES = ["THROTTLE", "BRAKE", "ACCELERATOR", "RUDDER", "STEERING", "X", "Y", "Z", "RX", "RY", "RZ"]
AXIS_NAMES = ["X", "Y", "Z", "R", "U", "V"]

# Colores. El rojo se reserva para lo que borra el programa de la placa y el ámbar para lo que está pulsado.
BANCO = "#DCE3E1"   # fondo de la ventana
HOJA = "#F7F9F8"    # superficie de trabajo
TINTA = "#14272B"
TENUE = "#4A5F63"
LINEA = "#B7C4C2"
PLACA, PLACA_OSCURO = "#00656D", "#004C53"
LUZ = "#F2B32A"
FRENO, FRENO_OSCURO = "#B3261E", "#8A1B15"
WORK_PREFIX = "_GarruchoControl_tmp_"
ALIAS_32U4 = {"A6": "D4", "A7": "D6", "A8": "D8", "A9": "D9", "A10": "D10", "A11": "D12"}

# Programa de prueba. Vigila botones (entre un pin y GND) y potenciómetros a la vez.
SCANNER_INO = r"""#include <Arduino.h>

// Explorador temporal generado por GarruchoControl.
// Botones: cada pin con su resistencia interna; pulsado = unido a GND.
// Potenciómetros: además de leer el valor, comprueba si al pin le llega algún cable.
const uint8_t scanPins[] = { @@SCAN_PINS@@ };
const char* const scanLabels[] = { @@SCAN_LABELS@@ };
const uint8_t scanCount = sizeof(scanPins);
const uint8_t potPins[] = { @@POT_PINS@@ };  // el primero se comprueba en cada vuelta
const char* const potLabels[] = { @@POT_LABELS@@ };
const uint8_t potCount = sizeof(potPins);

bool potPullup[potCount];
int potPrev[potCount], potMin[potCount], potMax[potCount], potHeld[potCount], potDrained[potCount];
uint8_t potJumps[potCount], potFirm[potCount];
uint8_t nextTest = 0;
unsigned long lastPrint = 0;

// Conecta el conversor a su masa interna para vaciar su condensador. No toca ningún pin.
void drainAdc() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  ADMUX = _BV(REFS0) | 0x0F;
#else
  ADCSRB &= ~_BV(MUX5);
  ADMUX = _BV(REFS0) | 0x1F;
#endif
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
}

void restorePin(uint8_t i) {
  if (potPullup[i]) pinMode(potPins[i], INPUT_PULLUP);
}

void samplePot(uint8_t i, bool compare) {
  pinMode(potPins[i], INPUT);
  analogRead(potPins[i]);
  int v = analogRead(potPins[i]);
  restorePin(i);
  // Entre dos lecturas pasan unos 3 ms: ninguna mano mueve la palanca tan rápido.
  if (compare && abs(v - potPrev[i]) > 150 && potJumps[i] < 255) potJumps[i]++;
  potPrev[i] = v;
  if (v < potMin[i]) potMin[i] = v;
  if (v > potMax[i]) potMax[i] = v;
}

// Con la resistencia interna, un pin al aire sube al máximo y luego cae al vaciarlo.
// Uno con un potenciómetro apenas se mueve: manda el cable.
void testPot(uint8_t i) {
  uint8_t p = potPins[i];
  pinMode(p, INPUT_PULLUP);
  delayMicroseconds(200);
  analogRead(p);
  potHeld[i] = analogRead(p);
  pinMode(p, INPUT);
  for (uint8_t k = 0; k < 8; k++) { drainAdc(); potDrained[i] = analogRead(p); }
  // Tensión intermedia firme dos veces: es un potenciómetro, así que deja de tratarse como botón.
  bool source = potHeld[i] < 990 && potDrained[i] > 15;
  potFirm[i] = source ? potFirm[i] + (potFirm[i] < 2) : 0;
  if (potFirm[i] == 2) potPullup[i] = false;
  restorePin(i);
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < scanCount; i++) pinMode(scanPins[i], INPUT_PULLUP);
  for (uint8_t i = 0; i < potCount; i++) {
    potPullup[i] = false;
    for (uint8_t k = 0; k < scanCount; k++) if (digitalPinToPort(scanPins[k]) == digitalPinToPort(potPins[i]) && digitalPinToBitMask(scanPins[k]) == digitalPinToBitMask(potPins[i])) potPullup[i] = true;
    potMin[i] = 1023; potMax[i] = 0; potJumps[i] = 0;
    samplePot(i, false);
    testPot(i);
  }
  delay(300);
  Serial.println(F("[SCAN_READY] Suelta todos los botones y pulsa uno cada vez."));
}

void loop() {
  for (uint8_t i = 0; i < potCount; i++) samplePot(i, true);
  unsigned long now = millis();
  if (now - lastPrint < 100) return;
  lastPrint = now;
  testPot(0);
  for (uint8_t k = 0; k < 3; k++) { nextTest = (nextTest + 1) % potCount; testPot(nextTest); }
  delayMicroseconds(100);
  Serial.print(F("[SCAN] "));
  for (uint8_t i = 0; i < scanCount; i++) {
    if (i) Serial.print(',');
    Serial.print(scanLabels[i]); Serial.print('='); Serial.print(digitalRead(scanPins[i]) == LOW ? 0 : 1);
  }
  Serial.println();
  Serial.print(F("[POT] "));
  for (uint8_t i = 0; i < potCount; i++) {
    if (i) Serial.print(',');
    Serial.print(potLabels[i]); Serial.print('='); Serial.print(potPrev[i]);
    Serial.print(':'); Serial.print(potMin[i]); Serial.print(':'); Serial.print(potMax[i]);
    Serial.print(':'); Serial.print(potHeld[i]); Serial.print(':'); Serial.print(potDrained[i]);
    Serial.print(':'); Serial.print(potJumps[i]);
  }
  Serial.println();
  for (uint8_t i = 0; i < potCount; i++) { potMin[i] = 1023; potMax[i] = 0; potJumps[i] = 0; samplePot(i, false); }
}
"""


def package_dir() -> Path:
    """Directorio junto al script o al EXE generado."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def resource_dir() -> Path:
    """Directorio de recursos empaquetados por PyInstaller o del proyecto."""
    return Path(getattr(sys, "_MEIPASS", package_dir())).resolve()


def config_file() -> Path:
    """Unico archivo que se conserva: los ajustes, junto al EXE."""
    return package_dir() / "GarruchoControl_config.json"


def work_base() -> Path:
    """Junto al EXE; si su ruta es muy larga, en TEMP (Windows y avr-gcc no pasan de 260 caracteres)."""
    base = package_dir()
    return base if len(str(base)) <= 60 else Path(tempfile.gettempdir())


def work_dir() -> Path:
    """Carpeta temporal de esta ejecucion, junto al EXE. Se borra al cerrar."""
    path = work_base() / f"{WORK_PREFIX}{os.getpid()}"
    path.mkdir(parents=True, exist_ok=True)
    return path


def process_alive(pid: int) -> bool:
    if sys.platform != "win32":
        return False
    kernel32 = ctypes.WinDLL("kernel32")
    kernel32.OpenProcess.restype = ctypes.c_void_p
    kernel32.CloseHandle.argtypes = [ctypes.c_void_p]
    handle = kernel32.OpenProcess(0x1000, False, pid)  # PROCESS_QUERY_LIMITED_INFORMATION
    if not handle:
        return False
    kernel32.CloseHandle(handle)
    return True


def remove_work_dirs(own: bool):
    """Borra la carpeta temporal propia, o las que dejara una ejecucion que se corto."""
    for path in work_base().glob(WORK_PREFIX + "*"):
        suffix = path.name[len(WORK_PREFIX):]
        if not suffix.isdigit() or not path.is_dir():
            continue
        if (int(suffix) == os.getpid()) != own or (not own and process_alive(int(suffix))):
            continue
        for _ in range(10):
            shutil.rmtree(path, ignore_errors=True)
            if not path.exists():
                break
            time.sleep(0.3)


class WinMMJoystick:
    """Lectura HID de joysticks mediante winmm.dll, sin dependencias externas."""
    class JOYINFOEX(ctypes.Structure):
        _fields_ = [
            ("dwSize", ctypes.c_uint32), ("dwFlags", ctypes.c_uint32),
            ("dwXpos", ctypes.c_uint32), ("dwYpos", ctypes.c_uint32),
            ("dwZpos", ctypes.c_uint32), ("dwRpos", ctypes.c_uint32),
            ("dwUpos", ctypes.c_uint32), ("dwVpos", ctypes.c_uint32),
            ("dwButtons", ctypes.c_uint32), ("dwButtonNumber", ctypes.c_uint32),
            ("dwPOV", ctypes.c_uint32), ("dwReserved1", ctypes.c_uint32), ("dwReserved2", ctypes.c_uint32),
        ]

    class JOYCAPS(ctypes.Structure):
        _fields_ = [
            ("wMid", ctypes.c_uint16), ("wPid", ctypes.c_uint16),
            ("szPname", ctypes.c_wchar * 32),
            ("wXmin", ctypes.c_uint32), ("wXmax", ctypes.c_uint32),
            ("wYmin", ctypes.c_uint32), ("wYmax", ctypes.c_uint32),
            ("wZmin", ctypes.c_uint32), ("wZmax", ctypes.c_uint32),
            ("wNumButtons", ctypes.c_uint32), ("wPeriodMin", ctypes.c_uint32),
            ("wPeriodMax", ctypes.c_uint32),
            ("wRmin", ctypes.c_uint32), ("wRmax", ctypes.c_uint32),
            ("wUmin", ctypes.c_uint32), ("wUmax", ctypes.c_uint32),
            ("wVmin", ctypes.c_uint32), ("wVmax", ctypes.c_uint32),
            ("wCaps", ctypes.c_uint32), ("wMaxAxes", ctypes.c_uint32),
            ("wNumAxes", ctypes.c_uint32), ("wMaxButtons", ctypes.c_uint32),
            ("szRegKey", ctypes.c_wchar * 32), ("szOEMVxD", ctypes.c_wchar * 260),
        ]

    def __init__(self):
        self.available = sys.platform == "win32"
        self.mm = None
        self.devices: list[dict] = []
        if self.available:
            try:
                self.mm = ctypes.WinDLL("winmm")
                self.mm.joyGetNumDevs.restype = ctypes.c_uint
                self.mm.joyGetDevCapsW.argtypes = [ctypes.c_uint, ctypes.POINTER(self.JOYCAPS), ctypes.c_uint]
                self.mm.joyGetDevCapsW.restype = ctypes.c_uint
                self.mm.joyGetPosEx.argtypes = [ctypes.c_uint, ctypes.POINTER(self.JOYINFOEX)]
                self.mm.joyGetPosEx.restype = ctypes.c_uint
                self.refresh()
            except Exception:
                self.available = False
                self.mm = None

    @staticmethod
    def device_name(vid: int, pid: int, fallback: str) -> str:
        import winreg
        key = rf"System\CurrentControlSet\Control\MediaProperties\PrivateProperties\Joystick\OEM\VID_{vid:04X}&PID_{pid:04X}"
        for root in (winreg.HKEY_CURRENT_USER, winreg.HKEY_LOCAL_MACHINE):
            try:
                with winreg.OpenKey(root, key) as handle:
                    name = str(winreg.QueryValueEx(handle, "OEMName")[0]).strip()
                    if name:
                        return name
            except OSError:
                pass
        return fallback

    def refresh(self):
        self.devices = []
        if not self.available or not self.mm:
            return self.devices
        count = min(int(self.mm.joyGetNumDevs()), 16)
        for idx in range(count):
            caps = self.JOYCAPS()
            rc = self.mm.joyGetDevCapsW(idx, ctypes.byref(caps), ctypes.sizeof(caps))
            if rc == 0:
                name = self.device_name(caps.wMid, caps.wPid, caps.szPname or f"Joystick {idx+1}")
                self.devices.append({"index": idx, "name": name, "buttons": int(caps.wNumButtons), "vid": int(caps.wMid)})
        return self.devices

    def read(self, index: int):
        if not self.available or not self.mm:
            return None
        info = self.JOYINFOEX()
        info.dwSize = ctypes.sizeof(info)
        info.dwFlags = 0x000000FF  # JOY_RETURNALL
        rc = self.mm.joyGetPosEx(index, ctypes.byref(info))
        if rc != 0:
            return None
        vals = [info.dwXpos, info.dwYpos, info.dwZpos, info.dwRpos, info.dwUpos, info.dwVpos]
        # En WinMM los ejes suelen estar normalizados a 0..65535.
        axes = [max(0.0, min(100.0, (v / 65535.0) * 100.0)) for v in vals]
        buttons = [(info.dwButtons >> i) & 1 for i in range(32)]
        pov = int(info.dwPOV)
        return {"axes": axes, "buttons": buttons, "pov": None if pov == 0xFFFF else pov}


class GarruchoApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title(APP_NAME)
        self.scale = max(1.0, self.root.winfo_fpixels("1i") / 96.0)
        screen_w, screen_h = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        width = min(self.px(1160), screen_w - self.px(40))
        height = min(self.px(800), screen_h - self.px(90))
        self.root.geometry(f"{width}x{height}+{(screen_w - width) // 2}+{max(0, (screen_h - height) // 3)}")
        self.root.minsize(min(self.px(980), width), min(self.px(640), height))
        remove_work_dirs(own=False)
        self.config_path = config_file()
        self.config = self.load_config()
        self.joystick = WinMMJoystick()
        self.serial = None
        self.serial_thread = None
        self.serial_stop = threading.Event()
        self.serial_queue: queue.Queue[str] = queue.Queue()
        self.serial_module = None
        self.current_port = None
        self.hid_index = 0
        self.prev_buttons = [0] * 32
        self.button_counts = [0] * 32
        self.button_down_ms: dict[int, float] = {}
        self.prev_axes = [None] * 6
        self.session_start = time.monotonic()
        self.log_rows: list[tuple] = []
        self.task_queue: queue.Queue[tuple] = queue.Queue()
        self.task_busy = False
        self.task_callback = None
        self.cli_process = None
        self.last_tel = 0.0
        self.port_descriptions = {}
        self.port_vidpid = {}
        self.pin_scan_active = False
        self.pin_scan_previous = {}
        self.pin_scan_detected = {}
        self.pin_scan_ready = False
        self.pin_scan_dir = None
        self.pot_scan, self.pot_pairs = {}, {}
        self.last_scan_line = 0.0
        self.gauge_state = (None, 0.0, None)
        self.gauge_drawn = None
        self.axis_range = [None] * 6
        self.axis_source = None
        self.serial_text_visible = tk.BooleanVar(value=True)
        self.auto_scroll = tk.BooleanVar(value=True)
        self._build_ui()
        self.refresh_ports()
        self.refresh_hid_devices()
        self.load_config_to_form()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(40, self.tick)

    def load_config(self):
        if self.config_path.exists():
            try:
                loaded = json.loads(self.config_path.read_text(encoding="utf-8"))
                merged = dict(DEFAULT_CONFIG)
                merged.update(loaded)
                if not isinstance(merged.get("buttons"), list):
                    merged["buttons"] = list(DEFAULT_CONFIG["buttons"])
                return merged
            except Exception:
                pass
        return json.loads(json.dumps(DEFAULT_CONFIG))

    def save_config(self, quiet=False):
        try:
            self.config_path.write_text(json.dumps(self.config, indent=2, ensure_ascii=False), encoding="utf-8")
            if not quiet:
                self.set_status("Configuración guardada en %s" % self.config_path)
        except Exception as exc:
            if not quiet:
                messagebox.showerror(APP_NAME, f"No se pudo guardar la configuración:\n{exc}")

    def px(self, value):
        """Medida en píxeles según la escala de pantalla de Windows."""
        return int(round(value * self.scale))

    def _build_ui(self):
        px = self.px
        self.display_font = "Bahnschrift" if "Bahnschrift" in tkfont.families(self.root) else "Segoe UI Semibold"
        display = self.display_font
        style = ttk.Style()
        style.theme_use("clam")
        self.root.configure(bg=BANCO)
        self.root.option_add("*TCombobox*Listbox.font", "{Segoe UI} 10")
        style.configure(".", font=("Segoe UI", 10), background=HOJA, foreground=TINTA, bordercolor=LINEA,
                        lightcolor=HOJA, darkcolor=HOJA, troughcolor=BANCO, focuscolor=PLACA)
        style.configure("Bench.TFrame", background=BANCO)
        style.configure("Name.TLabel", background=BANCO, font=(display, 20))
        style.configure("Status.TLabel", background=BANCO, foreground=TENUE)
        style.configure("Heading.TLabel", font=(display, 14))
        style.configure("Step.TLabel", font=(display, 26), foreground=PLACA)
        style.configure("Big.TLabel", font=(display, 14))
        style.configure("Value.TLabel", font=(display, 13))
        style.configure("Hint.TLabel", foreground=TENUE)
        style.configure("State.TLabel", foreground=PLACA, font=("Segoe UI Semibold", 10))
        style.configure("Danger.TLabel", foreground=FRENO)
        style.configure("TLabelframe", bordercolor=LINEA, lightcolor=LINEA, darkcolor=LINEA)
        style.configure("TLabelframe.Label", font=(display, 12), foreground=TINTA)
        style.configure("Treeview", rowheight=px(28), background="#FFFFFF", fieldbackground="#FFFFFF")
        style.configure("Treeview.Heading", font=("Segoe UI Semibold", 9), background=BANCO, padding=(px(3), px(5)))
        style.map("Treeview", background=[("selected", PLACA)], foreground=[("selected", "#FFFFFF")])
        style.map("Treeview.Heading", background=[("active", LINEA)])
        style.configure("TNotebook", background=BANCO, bordercolor=LINEA, tabmargins=(0, 0, 0, 0))
        tab_padding = (px(16), px(8))
        style.configure("TNotebook.Tab", font=("Segoe UI Semibold", 10), padding=tab_padding, background=BANCO, foreground=TENUE, lightcolor=BANCO)
        style.map("TNotebook.Tab", padding=[("selected", tab_padding)], expand=[("selected", (0, 0, 0, 0))],
                  background=[("selected", HOJA), ("active", LINEA)], foreground=[("selected", TINTA), ("active", TINTA)],
                  lightcolor=[("selected", PLACA)])
        buttons = {"TButton": ("#FFFFFF", TINTA, BANCO), "Accent.TButton": (PLACA, "#FFFFFF", PLACA_OSCURO), "Danger.TButton": (FRENO, "#FFFFFF", FRENO_OSCURO)}
        for name, (fill, text, pressed) in buttons.items():
            border = LINEA if name == "TButton" else fill
            style.configure(name, font=("Segoe UI Semibold", 10), padding=(px(12), px(6)), background=fill, foreground=text,
                            bordercolor=border, lightcolor=fill, darkcolor=fill, focuscolor=text)
            style.map(name, background=[("disabled", BANCO), ("active", pressed)], foreground=[("disabled", "#7D8D90"), ("active", text)],
                      lightcolor=[("disabled", BANCO), ("active", pressed)], darkcolor=[("disabled", BANCO), ("active", pressed)],
                      bordercolor=[("disabled", LINEA), ("focus", TINTA)])
        style.configure("TCombobox", padding=px(4), arrowsize=px(14), fieldbackground="#FFFFFF", background=BANCO)
        style.map("TCombobox", fieldbackground=[("readonly", "#FFFFFF")], selectbackground=[("readonly", "#FFFFFF")],
                  selectforeground=[("readonly", TINTA)], foreground=[("readonly", TINTA)], bordercolor=[("focus", PLACA)])
        style.configure("TEntry", padding=px(3), fieldbackground="#FFFFFF")
        style.map("TEntry", bordercolor=[("focus", PLACA)])
        style.configure("Horizontal.TProgressbar", background=PLACA, troughcolor=BANCO, bordercolor=BANCO, lightcolor=PLACA, darkcolor=PLACA, thickness=px(10))
        style.configure("Horizontal.TScale", background=PLACA, troughcolor=BANCO, bordercolor=LINEA, lightcolor=PLACA, darkcolor=PLACA)
        style.map("TCheckbutton", background=[("active", HOJA)], indicatorcolor=[("selected", PLACA)])

        header = ttk.Frame(self.root, padding=(px(18), px(12), px(18), px(10)), style="Bench.TFrame")
        header.pack(fill="x")
        ttk.Label(header, text=APP_NAME, style="Name.TLabel").pack(side="left")
        self.status_var = tk.StringVar(value="Conecta tu Arduino para empezar")
        ttk.Label(header, textvariable=self.status_var, style="Status.TLabel").pack(side="right", pady=(px(6), 0))

        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill="both", expand=True, padx=px(18), pady=(0, px(18)))
        frames = [ttk.Frame(self.nb, padding=px(18)) for _ in range(6)]
        self.tab_assistant, self.tab_live, self.tab_buttons, self.tab_logs, self.tab_config, self.tab_serial = frames
        for frame, title in zip(frames, ["Asistente", "En vivo", "Botones", "Registro", "Ajustes", "Conexión"]):
            self.nb.add(frame, text=title)
        self._build_live_tab()
        self._build_buttons_tab()
        self._build_logs_tab()
        self._build_config_tab()
        self._build_serial_tab()
        self._build_assistant_tab()
        self.nb.select(self.tab_assistant)

    def _build_live_tab(self):
        px = self.px
        top = ttk.Frame(self.tab_live)
        top.pack(fill="x")
        ttk.Label(top, text="Mando").pack(side="left", padx=(0, px(8)))
        self.hid_var = tk.StringVar()
        self.hid_combo = ttk.Combobox(top, textvariable=self.hid_var, state="readonly", width=36)
        self.hid_combo.pack(side="left", padx=(0, px(6)))
        ttk.Button(top, text="Actualizar", command=self.refresh_hid_devices).pack(side="left")
        self.live_connect_btn = ttk.Button(top, text="Conectar", style="Accent.TButton", command=self.toggle_serial)
        self.live_connect_btn.pack(side="right")
        ttk.Button(top, text="Buscar", command=self.refresh_ports).pack(side="right", padx=px(6))
        self.port_var = tk.StringVar()
        self.port_combo_live = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=9)
        self.port_combo_live.pack(side="right")
        ttk.Label(top, text="Puerto").pack(side="right", padx=(0, px(8)))
        self.hid_status_var = tk.StringVar(value="")
        ttk.Label(self.tab_live, textvariable=self.hid_status_var, style="Hint.TLabel").pack(anchor="w", pady=(px(6), 0))

        head = ttk.Frame(self.tab_live)
        head.pack(fill="x", pady=(px(16), 0))
        ttk.Label(head, text="Palanca", style="Heading.TLabel").pack(side="left")
        self.gauge_note_var = tk.StringVar(value="Mueve la palanca para localizar su eje.")
        ttk.Label(head, textvariable=self.gauge_note_var, style="Hint.TLabel").pack(side="left", padx=px(14), pady=(px(3), 0))
        ttk.Button(head, text="Volver a aprender", command=self.relearn_travel).pack(side="right")
        self.gauge = tk.Canvas(self.tab_live, height=px(98), bg=HOJA, highlightthickness=0)
        self.gauge.pack(fill="x", pady=(px(4), px(4)))
        self.gauge.bind("<Configure>", lambda _e: self._draw_gauge())

        dz = ttk.Frame(self.tab_live)
        dz.pack(fill="x")
        ttk.Label(dz, text="Zona muerta").pack(side="left", padx=(0, px(10)))
        for text, command, look in [("Leer", lambda: self.send_command("DZ?"), "TButton"), ("Quitar", self.reset_deadzone, "TButton"),
                                    ("Fijar donde está", lambda: self.send_command("DZ=NOW"), "TButton"), ("Aplicar", self.apply_deadzone, "Accent.TButton")]:
            ttk.Button(dz, text=text, style=look, command=command).pack(side="right", padx=(px(6), 0))
        self.dz_pct_var = tk.StringVar(value="0 %")
        ttk.Label(dz, textvariable=self.dz_pct_var, width=7, anchor="e", style="Value.TLabel").pack(side="right", padx=(px(6), px(10)))
        self.dz_scale = ttk.Scale(dz, from_=0, to=80, orient="horizontal", command=self.on_dz_scale)
        self.dz_scale.pack(side="left", fill="x", expand=True)
        ttk.Label(self.tab_live, text="Es el tramo inicial que el juego ignora. Se guarda en la placa y necesita el puerto conectado.", style="Hint.TLabel").pack(anchor="w", pady=(px(6), 0))

        metrics = ttk.Frame(self.tab_live)
        metrics.pack(fill="x", pady=(px(16), 0))
        self.metric_vars = {}
        for column, (key, label) in enumerate([("adc", "Lectura del sensor"), ("deadzone", "Zona muerta automática"), ("extra", "Zona muerta añadida"),
                                               ("span", "Recorrido aprendido"), ("output", "Salida (0 a 255)"), ("direction", "Sentido")]):
            var = tk.StringVar(value="—")
            self.metric_vars[key] = var
            metrics.columnconfigure(column, weight=1, uniform="metric")
            ttk.Label(metrics, text=label, style="Hint.TLabel").grid(row=0, column=column, sticky="w")
            ttk.Label(metrics, textvariable=var, style="Value.TLabel").grid(row=1, column=column, sticky="w")

        head = ttk.Frame(self.tab_live)
        head.pack(fill="x", pady=(px(18), px(4)))
        ttk.Label(head, text="Todos los ejes, según Windows", style="Heading.TLabel").pack(side="left")
        self.pov_var = tk.StringVar(value="Cruceta: —")
        ttk.Label(head, textvariable=self.pov_var, style="Hint.TLabel").pack(side="right")
        axes = ttk.Frame(self.tab_live)
        axes.pack(fill="x")
        self.axis_vars = []
        for i, name in enumerate(AXIS_NAMES):
            row, column = i % 3, (i // 3) * 3
            ttk.Label(axes, text=name, width=2, style="Value.TLabel").grid(row=row, column=column, sticky="w", pady=px(3))
            bar = ttk.Progressbar(axes, maximum=100, mode="determinate")
            bar.grid(row=row, column=column + 1, sticky="ew", padx=px(6))
            axes.columnconfigure(column + 1, weight=1)
            val = tk.StringVar(value="—")
            ttk.Label(axes, textvariable=val, width=8, anchor="e").grid(row=row, column=column + 2, padx=(0, px(24) if column == 0 else 0))
            self.axis_vars.append((bar, val))

    def _set_gauge(self, position, dead, percent, note):
        self.gauge_state = (position, dead, percent)
        if self.gauge_note_var.get() != note:
            self.gauge_note_var.set(note)
        self._draw_gauge()

    def _draw_gauge(self):
        """Recorrido de la palanca: rayado lo que se ignora, ámbar lo que recibe el juego."""
        canvas, px = self.gauge, self.px
        width = canvas.winfo_width()
        state = (self.gauge_state, width)
        if state == self.gauge_drawn or width < px(300):
            return
        self.gauge_drawn = state
        position, dead, percent = self.gauge_state
        left, right, top, bottom = px(1), width - px(120), px(22), px(68)
        def at(fraction):
            return left + (right - left) * max(0.0, min(1.0, fraction))
        canvas.delete("all")
        canvas.create_rectangle(left, top, right, bottom, fill=BANCO, outline="")
        if position and position > dead:
            canvas.create_rectangle(at(dead), top, at(position), bottom, fill=LUZ, outline="")
        if dead:
            edge, height = at(dead), bottom - top
            start = left - height
            while start < edge:
                x0, y0 = max(start, left), bottom - max(0, left - start)
                x1 = min(start + height, edge)
                if x1 > x0:
                    canvas.create_line(x0, y0, x1, bottom - (x1 - start), fill=TENUE)
                start += px(9)
            canvas.create_line(edge, top - px(5), edge, bottom, fill=TINTA, width=px(2))
            canvas.create_text(edge + px(5), top - px(3), text="Aquí empieza a actuar", anchor="sw", fill=TENUE, font=("Segoe UI", 9))
        if position is not None:
            canvas.create_line(at(position), top, at(position), bottom, fill=TINTA, width=px(3))
        for tick in range(0, 101, 25):
            x = at(tick / 100)
            canvas.create_line(x, bottom, x, bottom + px(5), fill=TENUE)
            canvas.create_text(x, bottom + px(7), text=str(tick), anchor="nw" if tick == 0 else "ne" if tick == 100 else "n", fill=TENUE, font=("Segoe UI", 9))
        canvas.create_text(width - px(2), (top + bottom) // 2, text="—" if percent is None else f"{percent:.0f} %", anchor="e", fill=TINTA, font=(self.display_font, 28))
        if percent is not None:
            canvas.create_text(width - px(2), bottom + px(7), text="recibe el juego", anchor="ne", fill=TENUE, font=("Segoe UI", 9))

    def _gauge_from_serial(self, fields):
        try:
            out, span = int(fields["out"]), max(1, int(fields["span"]))
            dead = min(0.95, (int(fields.get("auto", 0)) + int(fields.get("extra_adc", 0))) / span)
        except (KeyError, ValueError):
            return
        if fields.get("dir", "0") == "0":
            self._set_gauge(0.0, 0.0, 0.0, "Acciónala a fondo una vez para que la placa aprenda su recorrido.")
            return
        position = 0.0 if out <= 0 else dead + (1 - dead) * out / 255
        self._set_gauge(position, dead, out / 2.55, "Lo que recibe el juego, leído de la placa.")

    def _gauge_from_axes(self, axes):
        if self.axis_source != self.hid_index:
            self.axis_source, self.axis_range = self.hid_index, [None] * 6
        for i, value in enumerate(axes):
            low, high = self.axis_range[i] or (value, value)
            self.axis_range[i] = (min(low, value), max(high, value))
        if time.monotonic() - self.last_tel < 1.0:
            return
        spans = [high - low for low, high in self.axis_range]
        moved = spans.index(max(spans))
        if spans[moved] < 3.0:
            self._set_gauge(None, 0.0, None, "Mueve la palanca para localizar su eje.")
        else:
            self._set_gauge(axes[moved] / 100.0, 0.0, axes[moved], f"Eje {AXIS_NAMES[moved]}, según Windows. Conecta el puerto para ver la zona muerta.")

    def _build_buttons_tab(self):
        px = self.px
        header = ttk.Frame(self.tab_buttons)
        header.pack(fill="x")
        ttk.Label(header, text="Pulsa un botón del mando y se encenderá aquí", style="Heading.TLabel").pack(side="left")
        self.button_summary_var = tk.StringVar(value="Ninguno pulsado")
        ttk.Label(header, textvariable=self.button_summary_var, style="Hint.TLabel").pack(side="right")
        grid = ttk.Frame(self.tab_buttons)
        grid.pack(fill="both", expand=True, pady=(px(12), 0))
        self.button_cells = []
        for i in range(32):
            cell = tk.Frame(grid, highlightthickness=1, highlightbackground=LINEA, padx=px(8), pady=px(6))
            cell.grid(row=i // 8, column=i % 8, sticky="nsew", padx=px(3), pady=px(3))
            number = tk.Label(cell, text=str(i + 1), font=(self.display_font, 16), anchor="w")
            count = tk.Label(cell, text="", font=("Segoe UI", 9), anchor="e")
            name = tk.Label(cell, text="", font=("Segoe UI", 9), anchor="w", justify="left", wraplength=px(105))
            state = tk.Label(cell, text="", font=("Segoe UI Semibold", 10), anchor="w")
            number.grid(row=0, column=0, sticky="w")
            count.grid(row=0, column=1, sticky="e")
            name.grid(row=1, column=0, columnspan=2, sticky="w")
            state.grid(row=2, column=0, columnspan=2, sticky="sw")
            cell.columnconfigure(1, weight=1)
            cell.rowconfigure(2, weight=1)
            self.button_cells.append({"cell": cell, "number": number, "count": count, "name": name, "state": state})
            self._paint_button(i)
        for c in range(8):
            grid.columnconfigure(c, weight=1, uniform="button")
        for r in range(4):
            grid.rowconfigure(r, weight=1, uniform="button")
        ttk.Label(self.tab_buttons, text="El número es el que ven Windows y los juegos. En gris, los que no tienen pin asignado.", style="Hint.TLabel").pack(anchor="w", pady=(px(10), 0))

    def _paint_button(self, i):
        cell, name = self.button_cells[i], self.button_label(i)
        pressed, used = bool(self.prev_buttons[i]), name != "—"
        fill = LUZ if pressed else "#FFFFFF" if used else BANCO
        text = TINTA if pressed or used else TENUE
        for widget in cell.values():
            widget.configure(bg=fill)
        for key in ("number", "count", "name", "state"):
            cell[key].configure(fg=text)
        cell["name"].configure(text=name if used else "")
        cell["state"].configure(text="Pulsado" if pressed else "")
        count = self.button_counts[i]
        cell["count"].configure(text=f"{count} " + ("vez" if count == 1 else "veces") if count else "")

    def _build_logs_tab(self):
        bar = ttk.Frame(self.tab_logs)
        bar.pack(fill="x", pady=(0, 8))
        ttk.Button(bar, text="Guardar registro", command=self.export_logs).pack(side="left", padx=2)
        ttk.Button(bar, text="Copiar todo", command=self.copy_logs).pack(side="left", padx=2)
        ttk.Button(bar, text="Limpiar", command=self.clear_logs).pack(side="left", padx=2)
        ttk.Checkbutton(bar, text="Incluir telemetría", variable=self.serial_text_visible).pack(side="right", padx=8)
        ttk.Checkbutton(bar, text="Seguir lo último", variable=self.auto_scroll).pack(side="right", padx=8)
        cols = ("time", "ms", "type", "control", "detail")
        self.log_tree = ttk.Treeview(self.tab_logs, columns=cols, show="headings", height=8)
        for col, title, width in [("time", "Hora", 150), ("ms", "Tiempo sesión (ms)", 130), ("type", "Evento", 130), ("control", "Botón / Eje", 150), ("detail", "Detalle", 450)]:
            self.log_tree.heading(col, text=title, anchor="w")
            self.log_tree.column(col, width=self.px(width), anchor="w")
        y = ttk.Scrollbar(self.tab_logs, orient="vertical", command=self.log_tree.yview)
        self.log_tree.configure(yscrollcommand=y.set)
        self.log_tree.pack(side="left", fill="both", expand=True)
        y.pack(side="right", fill="y")

    def _build_config_tab(self):
        upper = ttk.Frame(self.tab_config)
        upper.pack(fill="x")
        ttk.Label(upper, text="Placa / perfil:").pack(side="left")
        self.board_var = tk.StringVar(value=self.config.get("board", BOARD_CHOICES[0]))
        self.board_combo = ttk.Combobox(upper, textvariable=self.board_var, values=BOARD_CHOICES, state="readonly", width=43)
        self.board_combo.pack(side="left", padx=8)
        self.board_combo.bind("<<ComboboxSelected>>", lambda _e: self.on_board_change())
        ttk.Button(upper, text="Guardar perfil", command=self.save_profile).pack(side="left", padx=3)
        ttk.Button(upper, text="Cargar perfil", command=self.load_profile).pack(side="left", padx=3)
        ttk.Button(upper, text="Exportar firmware .ino", style="Accent.TButton", command=self.export_firmware).pack(side="right", padx=3)

        body = ttk.Frame(self.tab_config)
        body.pack(fill="both", expand=True, pady=10)
        left_shell = ttk.LabelFrame(body, text="Variables del firmware", padding=4)
        left_shell.pack(side="left", fill="y", padx=(0, 8))
        left_canvas = tk.Canvas(left_shell, width=self.px(400), height=self.px(300), highlightthickness=0, bg=HOJA)
        left_scroll = ttk.Scrollbar(left_shell, orient="vertical", command=left_canvas.yview)
        left_canvas.configure(yscrollcommand=left_scroll.set)
        left_canvas.pack(side="left", fill="both", expand=True)
        left_scroll.pack(side="right", fill="y")
        left = ttk.Frame(left_canvas, padding=6)
        left_window = left_canvas.create_window((0, 0), window=left, anchor="nw")
        left.bind("<Configure>", lambda _e: left_canvas.configure(scrollregion=left_canvas.bbox("all")))
        left_canvas.bind("<Configure>", lambda e: left_canvas.itemconfigure(left_window, width=e.width))
        right = ttk.LabelFrame(body, text="Pines y botones (hasta 16)", padding=10)
        right.pack(side="left", fill="both", expand=True)

        self.form_vars = {}
        specs = [
            ("pot_pin", "Pin analógico del potenciómetro"), ("axis_out", "Eje de salida"),
            ("device_id", "ID de dispositivo HID"), ("analog_enabled", "Entrada analógica activa (1/0)"),
            ("cal_dir", "Sentido inicial (-1 / 0 auto / 1)"), ("cal_span", "Recorrido inicial (ADC)"),
            ("extra_deadzone_adc", "Zona muerta extra (ADC)"), ("top_margin_pct", "Margen superior (%)"),
            ("min_span", "Recorrido mínimo"), ("deadzone_min", "Zona muerta auto mínima"),
            ("deadzone_max", "Zona muerta auto máxima"), ("dir_extra", "Margen detección sentido"),
            ("confirm_ms", "Confirmación (ms)"), ("save_rest_ms", "Guardar al reposo (ms)"),
            ("debounce_ms", "Antirebote (ms)"), ("loop_ms", "Intervalo de ciclo (ms)"),
            ("alpha_slow", "Filtro lento (alpha)"), ("alpha_medium", "Filtro medio (alpha)"),
            ("alpha_fast", "Filtro rápido (alpha)"), ("output_hyst", "Histéresis de salida"),
            ("virtual_button_id", "ID botón virtual"), ("virtual_button_on", "Umbral pulsación virtual"),
            ("virtual_button_off", "Umbral liberación virtual"), ("gesture_enabled", "Gesto DZ físico activo (1/0)"),
            ("gesture_button_a", "Índice botón A del gesto"), ("gesture_button_b", "Índice botón B del gesto"),
            ("gesture_hold_ms", "Tiempo gesto físico (ms)"),
        ]
        for row, (key, label) in enumerate(specs):
            ttk.Label(left, text=label).grid(row=row, column=0, sticky="w", pady=3, padx=(0, 10))
            var = tk.StringVar(value=str(self.config.get(key, "")))
            ent = ttk.Combobox(left, textvariable=var, values=AXIS_CHOICES, state="readonly", width=14) if key == "axis_out" else ttk.Entry(left, textvariable=var, width=16)
            ent.grid(row=row, column=1, sticky="e", pady=3)
            self.form_vars[key] = var
        ttk.Button(left, text="Aplicar cambios", command=self.apply_config_form).grid(row=len(specs), column=0, columnspan=2, sticky="ew", pady=(12, 3))
        ttk.Label(left, text="Los parámetros se guardan en el perfil y se incorporan al .ino exportado. La zona muerta DZ sí se puede aplicar en vivo mediante COM.", wraplength=self.px(300), style="Hint.TLabel").grid(row=len(specs)+1, column=0, columnspan=2, sticky="w", pady=5)

        cols = ("index", "pin", "id", "label", "logic")
        self.pin_tree = ttk.Treeview(right, columns=cols, show="headings", height=8)
        widths = {"index": 50, "pin": 90, "id": 80, "label": 220, "logic": 120}
        for col, title in zip(cols, ["#", "Pin", "ID HID", "Etiqueta", "Lógica"]):
            self.pin_tree.heading(col, text=title, anchor="w")
            self.pin_tree.column(col, width=self.px(widths[col]), anchor="w")
        self.pin_tree.pack(fill="both", expand=True)
        pin_actions = ttk.Frame(right)
        pin_actions.pack(fill="x", pady=8)
        ttk.Button(pin_actions, text="Añadir botón", command=self.add_button_row).pack(side="left", padx=2)
        ttk.Button(pin_actions, text="Editar seleccionado", command=self.edit_button_row).pack(side="left", padx=2)
        ttk.Button(pin_actions, text="Eliminar seleccionado", command=self.delete_button_row).pack(side="left", padx=2)
        ttk.Button(pin_actions, text="Plantilla Pro Micro", command=self.apply_promicro_template).pack(side="right", padx=2)

    def _build_serial_tab(self):
        top = ttk.Frame(self.tab_serial)
        top.pack(fill="x", pady=(0, 8))
        ttk.Label(top, text="Puerto:").pack(side="left")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, state="readonly", width=20)
        self.port_combo.pack(side="left", padx=5)
        ttk.Button(top, text="Actualizar", command=self.refresh_ports).pack(side="left", padx=2)
        self.serial_connect_btn = ttk.Button(top, text="Conectar", command=self.toggle_serial)
        self.serial_connect_btn.pack(side="left", padx=2)
        self.dtr_var = tk.BooleanVar(value=bool(self.config.get("dtr", True)))
        ttk.Checkbutton(top, text="DTR (Leonardo / Pro Micro)", variable=self.dtr_var, command=self.persist_dtr).pack(side="left", padx=12)
        ttk.Label(top, text="115200 baudios").pack(side="right", padx=8)

        controls = ttk.Frame(self.tab_serial)
        controls.pack(fill="x", pady=(0, 6))
        ttk.Button(controls, text="Leer DZ?", command=lambda: self.send_command("DZ?")).pack(side="left", padx=2)
        ttk.Button(controls, text="Ayuda HELP", command=lambda: self.send_command("HELP")).pack(side="left", padx=2)
        ttk.Button(controls, text="Reiniciar placa", command=self.reset_board).pack(side="left", padx=2)
        ttk.Label(controls, text="Comandos admitidos por el firmware de zona muerta: DZ?, DZ=0, DZ=NOW, DZ=10%, DZ=20ADC.", style="Hint.TLabel").pack(side="left", padx=10)

        self.serial_output = tk.Text(self.tab_serial, height=10, wrap="word", font=("Consolas", 10), bg="#FFFFFF", fg=TINTA, relief="flat", highlightthickness=1, highlightbackground=LINEA, highlightcolor=PLACA, padx=self.px(8), pady=self.px(6))
        self.serial_output.pack(fill="both", expand=True)
        send = ttk.Frame(self.tab_serial)
        send.pack(fill="x", pady=8)
        self.serial_cmd_var = tk.StringVar()
        entry = ttk.Entry(send, textvariable=self.serial_cmd_var)
        entry.pack(side="left", fill="x", expand=True, padx=(0, 5))
        entry.bind("<Return>", lambda _e: self.send_custom_command())
        ttk.Button(send, text="Enviar", command=self.send_custom_command).pack(side="left")

    def _step(self, parent, number, title):
        row = ttk.Frame(parent)
        row.columnconfigure(1, weight=1)
        row.rowconfigure(0, weight=1)
        ttk.Label(row, text=str(number), style="Step.TLabel", width=2).grid(row=0, column=0, sticky="n")
        body = ttk.Frame(row)
        body.grid(row=0, column=1, sticky="nsew", pady=(self.px(8), 0))
        ttk.Label(body, text=title, style="Heading.TLabel").pack(anchor="w", pady=(0, self.px(6)))
        return row, body

    def _build_assistant_tab(self):
        """Pantalla de inicio guiada: elegir placa, descubrir pines y cargar el programa."""
        px, tab = self.px, self.tab_assistant
        first, body = self._step(tab, 1, "Conecta el Arduino y elige cuál es")
        first.pack(side="top", fill="x")
        row = ttk.Frame(body)
        row.pack(fill="x")
        ttk.Label(row, text="Placa").pack(side="left", padx=(0, px(8)))
        self.assistant_board_combo = ttk.Combobox(row, textvariable=self.board_var, values=BOARD_CHOICES, state="readonly", width=37)
        self.assistant_board_combo.pack(side="left", padx=(0, px(16)))
        self.assistant_board_combo.bind("<<ComboboxSelected>>", lambda _e: self.on_board_change())
        ttk.Label(row, text="Puerto").pack(side="left", padx=(0, px(8)))
        self.assistant_port_combo = ttk.Combobox(row, textvariable=self.port_var, state="readonly", width=9)
        self.assistant_port_combo.pack(side="left")
        ttk.Button(row, text="Buscar", command=self.refresh_ports).pack(side="left", padx=px(6))
        ttk.Button(row, text="Detectar placa", style="Accent.TButton", command=self.detect_board).pack(side="left")
        ttk.Label(body, text="Cierra antes Arduino IDE o cualquier otro programa que esté usando el puerto.", style="Hint.TLabel").pack(anchor="w", pady=(px(8), 0))
        ttk.Separator(tab).pack(side="top", fill="x", pady=(px(12), px(2)))

        # El paso 3 se coloca antes que el 2 para que en pantallas pequeñas encoja la lista y no desaparezca el botón.
        third, body = self._step(tab, 3, "Carga el programa definitivo")
        third.pack(side="bottom", fill="x")
        ttk.Separator(tab).pack(side="bottom", fill="x", pady=(px(12), px(2)))
        row = ttk.Frame(body)
        row.pack(fill="x")
        self.install_button = ttk.Button(row, text="Cargar en el Arduino", style="Danger.TButton", command=self.install_current_firmware)
        self.install_button.pack(side="left")
        self.prepare_button = ttk.Button(row, text="Comprobar sin cargar", command=self.prepare_arduino_support)
        self.prepare_button.pack(side="left", padx=px(6))
        ttk.Label(row, text="Cargar también lo borra.", style="Danger.TLabel").pack(side="left", padx=px(8))
        self.assistant_task_var = tk.StringVar(value="Primero elige la placa y el puerto.")
        ttk.Label(body, textvariable=self.assistant_task_var, style="State.TLabel", wraplength=px(1000)).pack(anchor="w", pady=(px(8), 0))

        second, body = self._step(tab, 2, "Averigua en qué pin está cada botón y la palanca")
        second.pack(side="top", fill="both", expand=True)
        ttk.Label(body, text="La placa recibe un programa de prueba. Después pulsa cada botón y mueve la palanca: aquí verás sus pines y si algún cable falla.",
                  style="Hint.TLabel", wraplength=px(1000), justify="left").pack(anchor="w", pady=(0, px(8)))
        row = ttk.Frame(body)
        row.pack(fill="x")
        self.scan_button = ttk.Button(row, text="Detectar botones y palanca", style="Danger.TButton", command=self.start_pin_detection)
        self.scan_button.pack(side="left")
        self.finish_scan_button = ttk.Button(row, text="Terminar detección", command=self.finish_pin_detection, state="disabled")
        self.finish_scan_button.pack(side="left", padx=px(6))
        ttk.Button(row, text="Vaciar listas", command=self.clear_pin_detection).pack(side="left")
        ttk.Label(row, text="Detectar borra el programa que tenga ahora la placa.", style="Danger.TLabel").pack(side="left", padx=px(14))
        self.scan_hint_var = tk.StringVar(value="Si ya sabes los pines, puedes escribirlos en Ajustes y saltarte este paso.")
        ttk.Label(body, textvariable=self.scan_hint_var, style="State.TLabel", wraplength=px(1000)).pack(anchor="w", pady=px(8))
        lists = ttk.Frame(body)
        lists.pack(fill="both", expand=True)
        lists.columnconfigure(0, weight=2, uniform="scan")
        lists.columnconfigure(1, weight=3, uniform="scan")
        lists.rowconfigure(0, weight=1)
        def table(column, specs, gap):
            tree = ttk.Treeview(lists, columns=[s[0] for s in specs], show="headings", height=3)
            for col, title, width, stretch in specs:
                tree.heading(col, text=title, anchor="w")
                tree.column(col, width=px(width), minwidth=px(50), anchor="w", stretch=stretch)
            tree.grid(row=0, column=column, sticky="nsew", padx=gap)
            return tree
        self.scan_tree = table(0, [("number", "Botón", 70, False), ("pin", "Pin", 80, False), ("label", "Nombre", 120, True)], (0, px(8)))
        self.pot_tree = table(1, [("pin", "Potenciómetro", 110, False), ("value", "Lectura", 70, False), ("seen", "Visto", 100, False), ("state", "Estado", 220, True)], 0)
        self.pot_tree.tag_configure("bad", foreground=FRENO)

    def _board_target(self):
        board = self.board_var.get().strip()
        if board == BOARD_CHOICES[0] or ("Pro Micro" in board and "Leonardo" not in board):
            slow_variant = "3.3V" in board or "8MHz" in board
            cpu = "8MHzatmega32U4" if slow_variant else "16MHzatmega32U4"
            label = "Arduino Pro Micro 3.3V / 8MHz" if slow_variant else "Arduino Pro Micro 5V / 16MHz"
            return {
                "fqbn": f"SparkFun:avr:promicro:cpu={cpu}",
                "core": "SparkFun:avr", "sparkfun": True, "hid": True,
                "label": label, "pins": [f"D{x}" for x in [2, 3, 4, 5, 6, 7, 8, 9, 10, 14, 15, 16, 17]] + ["A0", "A1", "A2", "A3"],
                "analog": ["A0", "A1", "A2", "A3", "A6", "A7", "A8", "A9", "A10"], "alias": ALIAS_32U4
            }
        if "Leonardo" in board or board == "Arduino Micro (HID)":
            micro = "Leonardo" not in board
            return {
                "fqbn": "arduino:avr:micro" if micro else "arduino:avr:leonardo", "core": "arduino:avr", "sparkfun": False, "hid": True,
                "label": "Arduino Micro" if micro else "Arduino Leonardo", "pins": [f"D{x}" for x in [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 16, 17]] + [f"A{x}" for x in range(6)],
                "analog": [f"A{x}" for x in range(12)], "alias": ALIAS_32U4
            }
        if "Mega" in board:
            return {
                "fqbn": "arduino:avr:mega", "core": "arduino:avr", "sparkfun": False, "hid": False,
                "label": "Arduino Mega 2560", "pins": [f"D{x}" for x in range(2, 54)] + [f"A{x}" for x in range(16)],
                "analog": [f"A{x}" for x in range(16)], "alias": {}
            }
        if "Nano" in board:
            fqbn = "arduino:avr:nano:cpu=atmega328old" if "Old Bootloader" in board else "arduino:avr:nano"
            return {
                "fqbn": fqbn, "core": "arduino:avr", "sparkfun": False, "hid": False,
                "label": "Arduino Nano", "pins": [f"D{x}" for x in range(2, 14)] + [f"A{x}" for x in range(6)],
                "analog": [f"A{x}" for x in range(6)], "alias": {}
            }
        if "Uno" in board or "Solo botonera" in board:
            return {
                "fqbn": "arduino:avr:uno", "core": "arduino:avr", "sparkfun": False, "hid": False,
                "label": "Arduino Uno", "pins": [f"D{x}" for x in range(2, 14)] + [f"A{x}" for x in range(6)],
                "analog": [f"A{x}" for x in range(6)], "alias": {}
            }
        return None

    def _safe_scan_pins(self):
        target = self._board_target()
        if not target:
            return []
        pot = str(self.config.get("pot_pin", "A1")).strip().upper()
        analog_enabled = bool(int(self.config.get("analog_enabled", 1)))
        result = []
        seen = set()
        for name in target["pins"]:
            norm = name.upper()
            if norm in ("D0", "D1"):
                continue  # reserva la UART hardware en placas AVR
            if analog_enabled and norm == pot:
                continue  # no reconfigurar el pin del potenciómetro como entrada digital
            if norm not in seen:
                result.append(name)
                seen.add(norm)
        return result

    def _run_cli(self, cli, args, timeout=900):
        kit = Path(cli).parent
        temp = work_dir() / "t"
        temp.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ)
        for name in ("TEMP", "TMP", "APPDATA", "LOCALAPPDATA"):
            env[name] = str(temp)
        command = [str(cli), "--config-file", str(kit / "arduino-cli.yaml"), "--no-color"] + list(args)
        flags = 0
        if sys.platform == "win32":
            flags = subprocess.CREATE_NO_WINDOW  # sin ventanas negras parpadeando
            ctypes.WinDLL("kernel32").SetDllDirectoryW(None)
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                   text=True, encoding="utf-8", errors="replace", env=env, creationflags=flags)
        self.cli_process = process
        try:
            stdout, stderr = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.kill()
            process.communicate()
            raise RuntimeError(f"Arduino CLI no ha terminado en {timeout} segundos y se ha cancelado.")
        finally:
            self.cli_process = None
        output = "\n".join(x for x in (stdout.strip(), stderr.strip()) if x)
        if process.returncode != 0:
            raise RuntimeError(f"Arduino CLI devolvió el código {process.returncode}.\n\n{output[-3000:] or 'Sin detalles del compilador.'}")
        return output

    def _prepare_cli_for_target(self, target, need_joystick=False):
        """Descomprime las herramientas incluidas en el EXE (la primera vez en cada sesión)."""
        kit = work_dir() / "k"
        ready = kit / "listo"
        if not ready.exists():
            bundle = resource_dir() / "herramientas.zip"
            if not bundle.exists():
                raise RuntimeError("Faltan las herramientas de Arduino (herramientas.zip). Usa GarruchoControl.exe, que ya las lleva dentro.")
            with zipfile.ZipFile(bundle) as zf:
                zf.extractall(kit)
            lines = ["locale: en", "directories:", f"  data: '{kit / 'data'}'", f"  downloads: '{kit / 'staging'}'",
                     f"  user: '{kit / 'user'}'", "updater:", "  enable_notification: false", ""]
            (kit / "arduino-cli.yaml").write_text("\n".join(lines), encoding="utf-8")
            ready.write_text("ok", encoding="utf-8")
        return kit / "arduino-cli.exe"

    def _list_ports(self):
        import serial.tools.list_ports
        def rank(item):
            return 0 if item.vid in NATIVE_VIDS else 1 if item.vid in KNOWN_VIDS else 2
        return sorted(serial.tools.list_ports.comports(), key=rank)

    def _port_after_upload(self, port, before, output):
        """Tras cargar, una placa con USB propio puede reaparecer con otro número de COM."""
        match = re.search(r"New upload port:\s*(\S+)", output)
        wanted = match.group(1) if match else port
        time.sleep(1.0)
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            present = {item.device: item.vid for item in self._list_ports()}
            if wanted in present:
                return wanted
            new = [name for name, vid in present.items() if name not in before and vid in KNOWN_VIDS]
            if new:
                return new[0]
            time.sleep(0.3)
        return port

    def _confirm_port(self, port):
        """Evita escribir por error en otro aparato con puerto COM (por ejemplo, un volante)."""
        if self.port_vidpid.get(port, (None, None))[0] in KNOWN_VIDS:
            return True
        name = self.port_descriptions.get(port) or "sin nombre"
        return messagebox.askyesno(
            APP_NAME,
            f"{port} ({name}) no parece un Arduino. Podría ser otro aparato, por ejemplo la base de un volante.\n\n"
            "¿Seguro que quieres cargar un programa ahí?", icon="warning", default="no")

    def _start_background_task(self, title, function, on_success=None):
        if self.task_busy:
            messagebox.showinfo(APP_NAME, "Ya hay una operación en curso. Espera a que termine.")
            return
        self.task_busy = True
        self.task_callback = on_success
        self.assistant_task_var.set(title)
        self.set_status(title)
        for widget in (self.prepare_button, self.scan_button, self.finish_scan_button, self.install_button):
            try:
                widget.configure(state="disabled")
            except Exception:
                pass

        def worker():
            try:
                result = function()
                self.task_queue.put(("ok", result))
            except Exception as exc:
                self.task_queue.put(("error", str(exc)))
        threading.Thread(target=worker, daemon=True).start()

    def _finish_background_task(self, kind, payload):
        self.task_busy = False
        for widget in (self.prepare_button, self.scan_button, self.install_button):
            try:
                widget.configure(state="normal")
            except Exception:
                pass
        self.finish_scan_button.configure(state="normal" if self.pin_scan_active else "disabled")
        if kind == "error":
            self.task_callback = None
            self.assistant_task_var.set("La operación no se ha completado. Revisa el mensaje de error.")
            self.set_status("Error en operación Arduino")
            messagebox.showerror(APP_NAME, payload)
            return
        self.assistant_task_var.set("Operación completada correctamente.")
        self.set_status("Operación Arduino completada")
        callback = self.task_callback
        self.task_callback = None
        if callback:
            callback(payload)

    def prepare_arduino_support(self):
        target = self._board_target()
        if not target:
            messagebox.showwarning(APP_NAME, "Selecciona una placa AVR compatible para preparar las herramientas.")
            return
        try:
            firmware, label, _serial_only = self._render_firmware()
        except Exception as exc:
            messagebox.showerror(APP_NAME, str(exc))
            return
        build_dir = work_dir() / "b" / "Comprobacion"
        build_dir.mkdir(parents=True, exist_ok=True)
        (build_dir / "Comprobacion.ino").write_text(firmware, encoding="utf-8")
        def operation():
            cli = self._prepare_cli_for_target(target)
            return self._run_cli(cli, ["compile", "--fqbn", target["fqbn"], str(build_dir)], timeout=600)
        self._start_background_task(
            "Comprobando las herramientas y compilando tu configuración, sin cargar nada en la placa…", operation,
            lambda _result: self.assistant_task_var.set(f"Todo correcto: el firmware para {target['label']} compila bien. No se ha cargado nada en la placa.")
        )

    def detect_board(self):
        self.refresh_ports()
        port = self.port_var.get().strip()
        if not port:
            messagebox.showinfo(APP_NAME, "Conecta el Arduino y pulsa «Buscar».")
            return
        description = self.port_descriptions.get(port, "")
        text = f"{description} {port}".lower()
        chosen = None
        vid, pid = self.port_vidpid.get(port, (None, None))
        if vid not in KNOWN_VIDS:
            if vid is None:
                self.assistant_task_var.set(f"{port} no es un puerto USB, así que ahí no hay ningún Arduino. Conecta la placa y pulsa «Buscar».")
            else:
                self.assistant_task_var.set(f"En {port} hay «{description or 'un aparato sin nombre'}», que no parece un Arduino. Si lo es, elige el modelo en la lista.")
            return
        if vid == 0x1B4F and pid in (0x9203, 0x9204):
            chosen = "Arduino Pro Micro (3.3V / 8MHz) (HID)"
        elif vid == 0x1B4F and pid in (0x9205, 0x9206):
            chosen = "Arduino Pro Micro (HID)"
        elif vid in (0x2341, 0x2A03):
            chosen = BOARD_BY_PID.get(pid)
        if chosen is None and "leonardo" in text:
            chosen = "Arduino Leonardo (HID)"
        elif chosen is None and ("promicro" in text or "pro micro" in text or "sparkfun" in text):
            chosen = "Arduino Pro Micro (HID)"
        elif chosen is None and ("mega 2560" in text or "mega" in text):
            chosen = "Arduino Mega 2560 (Serie)"
        elif chosen is None and "nano" in text:
            chosen = "Arduino Nano (Serie)"
        elif chosen is None and "uno" in text:
            chosen = "Arduino Uno (Serie)"
        if chosen:
            self.board_var.set(chosen)
            self.config["board"] = chosen
            self.save_config(quiet=True)
            self.set_status("Parece un " + chosen.split(" (")[0])
            self.assistant_task_var.set(f"Posible placa detectada: {chosen}. Comprueba el modelo impreso en la placa.")
        else:
            self.assistant_task_var.set("No se pudo identificar el modelo automáticamente. Selecciónalo en la lista; el puerto COM sí está detectado.")
            messagebox.showinfo(APP_NAME, "El puerto USB se ha detectado, pero Windows no siempre identifica el modelo de Arduino (especialmente en clones CH340/CP210x). Selecciona manualmente el modelo exacto de la lista.")

    def _make_pin_scanner(self, pins):
        target = self._board_target()
        if not pins or not target:
            raise RuntimeError("No hay pines seguros disponibles para explorar en el perfil seleccionado.")
        def code(name):
            name = str(name).strip().upper()
            return name if name.startswith("A") else str(int(name.lstrip("D")))
        lever = str(self.config.get("pot_pin", "")).strip().upper()
        analog = sorted(target["analog"], key=lambda name: name != lever)
        ino = SCANNER_INO
        for mark, names in (("SCAN", pins), ("POT", analog)):
            ino = ino.replace(f"@@{mark}_PINS@@", ", ".join(code(n) for n in names))
            ino = ino.replace(f"@@{mark}_LABELS@@", ", ".join(json.dumps(str(n).strip().upper()) for n in names))
        build_dir = work_dir() / "b" / "PinScanner"
        build_dir.mkdir(parents=True, exist_ok=True)
        (build_dir / "PinScanner.ino").write_text(ino, encoding="utf-8")
        return build_dir

    def start_pin_detection(self):
        if self.serial is not None:
            self.disconnect_serial()
        target = self._board_target()
        if not target:
            messagebox.showwarning(APP_NAME, "La detección automática de pines está disponible en esta versión para Pro Micro, Leonardo, Uno, Nano y Mega AVR. Selecciona uno de esos modelos para continuar.")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning(APP_NAME, "Selecciona primero el puerto COM del Arduino.")
            return
        if not self._confirm_port(port):
            return
        pins = self._safe_scan_pins()
        if not messagebox.askyesno(
            APP_NAME,
            "La exploración cargará temporalmente un programa de prueba en el Arduino.\n"
            "El programa que tenga ahora la placa se borrará y no se puede recuperar desde aquí.\n\n"
            "Después pulsa los botones de uno en uno y mueve la palanca de punta a punta, despacio.\n\n"
            "Al terminar, pulsa «Terminar detección» y después «Cargar en el Arduino». ¿Continuar?"
        ):
            return
        sketch_dir = self._make_pin_scanner(pins)
        fqbn = target["fqbn"]
        self.pin_scan_dir = sketch_dir
        self.pin_scan_detected = {}
        self.pin_scan_previous = {}
        self._clear_scan_lists()
        def operation():
            cli = self._prepare_cli_for_target(target, need_joystick=False)
            self._run_cli(cli, ["compile", "--fqbn", fqbn, str(sketch_dir)], timeout=600)
            before = {item.device for item in self._list_ports()}
            output = self._run_cli(cli, ["upload", "-p", port, "-b", fqbn, str(sketch_dir)], timeout=240)
            return {"port": self._port_after_upload(port, before, output), "pins": pins, "board": target["label"]}
        self._start_background_task("Compilando y cargando el explorador temporal de pines…", operation, self._pin_scanner_uploaded)

    def _pin_scanner_uploaded(self, result):
        self.pin_scan_active = True
        self.pin_scan_ready = False
        self.pin_scan_previous = {}
        self.pin_scan_detected = {}
        self.scan_button.configure(state="disabled")
        self.finish_scan_button.configure(state="normal")
        self.scan_hint_var.set("Esperando a la placa…")
        self.assistant_task_var.set(f"Explorando {len(result['pins'])} pines de {result['board']} en {result['port']}.")
        self.refresh_ports()
        if result["port"] in self.port_combo["values"]:
            self.port_var.set(result["port"])
        self.root.after(1800, self.connect_serial)
        self.root.after(2200, self.refresh_hid_devices)

    def _clear_scan_lists(self):
        self.pot_scan, self.pot_pairs = {}, {}
        for tree in (self.scan_tree, self.pot_tree):
            tree.delete(*tree.get_children())

    def _handle_pot_line(self, line):
        """[POT] A1=valor:mínimo:máximo:cargado:vaciado:saltos por cada pin analógico."""
        for item in line.split("]", 1)[1].split(","):
            match = re.fullmatch(r"(A\d+)=" + ":".join([r"(\d+)"] * 6), item.strip())
            if not match:
                continue
            pin, (value, low, high, held, drained, jumps) = match.group(1), map(int, match.groups()[1:])
            pot = self.pot_scan.setdefault(pin, {"air": None, "min": None, "max": None, "noise": 1023, "jumps": 0, "cuts": 0, "seen": 0, "real": False, "text": ""})
            air = held > 990 and held - drained > 100
            if air and pot["seen"] > 3 and pot["air"] is False:
                pot["cuts"] += 1
            if not air and pot["air"] is False:
                pot["seen"] += 1
                pot["min"] = low if pot["min"] is None else min(pot["min"], low)
                pot["max"] = high if pot["max"] is None else max(pot["max"], high)
                pot["noise"] = min(pot["noise"], high - low)
                pot["jumps"] += jumps
                if held < 990 and drained > 15:
                    pot["real"] = True  # tensión intermedia firme: solo la da un potenciómetro
            pot["air"], pot["value"] = air, value
        real = [pin for pin, pot in self.pot_scan.items() if pot["real"] and not pot["air"]]
        for i, first in enumerate(real):
            for second in real[i + 1:]:
                pair = self.pot_pairs.setdefault(tuple(sorted((first, second), key=lambda pin: int(pin[1:]))), [0, 0])
                pair[0] += 1
                pair[1] += abs(self.pot_scan[first]["value"] - self.pot_scan[second]["value"]) > 10
        self._refresh_pots()

    def _pot_twin(self, pin):
        """Otro pin que da siempre la misma señal: están unidos, normalmente por un puente de estaño."""
        for (first, second), (seen, different) in self.pot_pairs.items():
            if pin in (first, second) and seen >= 10 and different <= seen * 0.05:
                return first if pin == second else second
        return None

    def _pot_verdict(self, pot):
        """Devuelve (explicación, si hay que revisar el cableado)."""
        if pot["air"]:
            if pot["seen"] > 3:
                return "Se corta: a ratos no le llega ningún cable", True
            return "Al aire: a este pin no le llega ningún cable", True
        if pot["min"] is None:
            return "Comprobando…", False
        if pot["cuts"] or pot["jumps"] >= 3:
            return "Da saltos: mal contacto o soldadura floja", True
        span = pot["max"] - pot["min"]
        if pot["max"] <= 8:
            return "Siempre en 0: puede faltar el cable de 5 V", True
        if pot["min"] >= 1015:
            return "Siempre al máximo: puede faltar el cable de GND", True
        if span <= max(6, 3 * pot["noise"] + 3):
            return "Conectado. Muévela para probarla", False
        if span < 60:
            return f"Cambia muy poco: {span} de 1023", False
        return "Funciona", False

    def _refresh_pots(self):
        target = self._board_target() or {}
        lever = str(self.config.get("pot_pin", "")).strip().upper()
        for pin, pot in self.pot_scan.items():
            if pin != lever and not pot["real"]:
                continue
            text, bad = self._pot_verdict(pot)
            twin = self._pot_twin(pin)
            if twin and not bad:
                text = f"Unido a {twin}. " + text
            name = pin + (f" ({target['alias'][pin]})" if pin in target.get("alias", {}) else "")
            seen = "—" if pot["min"] is None else f"{pot['min']} a {pot['max']}"
            values = (name, "—" if pot["air"] else pot["value"], seen, text)
            tags = ("bad",) if bad else ()
            if self.pot_tree.exists(pin):
                self.pot_tree.item(pin, values=values, tags=tags)
            else:
                self.pot_tree.insert("", 0 if pin == lever else "end", iid=pin, values=values, tags=tags)
            if text != pot["text"]:
                pot["text"] = text
                self.add_log("POTENCIÓMETRO", name, f"{text} (visto de {seen})")

    def _is_pot(self, pin):
        alias = (self._board_target() or {}).get("alias", {})
        analog = next((a for a, d in alias.items() if d == pin), pin)
        return self.pot_scan.get(analog, {}).get("real", False)

    def _choose_lever(self):
        """Usa como palanca el potenciómetro que más se ha movido, si el configurado no responde."""
        moved = {pin: pot["max"] - pot["min"] for pin, pot in self.pot_scan.items() if pot["real"] and pot["max"] - pot["min"] >= 60}
        lever = str(self.config.get("pot_pin", "")).strip().upper()
        if moved:
            pin = lever if lever in moved else max(sorted(moved), key=lambda name: moved[name] // 20)
            for key, value in (("pot_pin", pin), ("analog_enabled", 1)):
                self.config[key] = value
                self.form_vars[key].set(str(value))
            return f"Palanca en {pin}."
        if lever in self.pot_scan:
            return f"La palanca ({lever}) no ha respondido. {self._pot_verdict(self.pot_scan[lever])[0]}."
        return ""

    def _handle_pin_scan_line(self, line):
        match = re.search(r"\[SCAN\]\s*(.*)", line)
        if not match:
            return
        if not self.pin_scan_ready:
            self.pin_scan_ready = True
            self.scan_hint_var.set("Listo. Pulsa cada botón medio segundo, de uno en uno, y mueve la palanca despacio de punta a punta.")
        values = {}
        for pair in match.group(1).split(","):
            if "=" not in pair:
                continue
            pin, level = pair.split("=", 1)
            values[pin.strip().upper()] = level.strip()
        for pin, level in values.items():
            previous = self.pin_scan_previous.get(pin)
            if previous == "1" and level == "0" and pin not in self.pin_scan_detected and not self._is_pot(pin):
                if len(self.pin_scan_detected) >= 16:
                    self.scan_hint_var.set("Límite de 16 botones detectados. Pulsa Terminar detección.")
                    continue
                number = len(self.pin_scan_detected) + 1
                pin_value = int(pin[1:]) if re.fullmatch(r"D\d+", pin) else pin
                self.pin_scan_detected[pin] = {"pin": pin_value, "id": number - 1, "label": f"Botón {number} ({pin})", "active_low": True}
                self.scan_tree.insert("", "end", values=(number, pin, f"Botón {number}"))
                self.scan_hint_var.set(f"Detectado {pin}. Pulsa el siguiente botón o termina la detección ({len(self.pin_scan_detected)}/16).")
                self.add_log("PIN DETECTADO", pin, f"Botón {number} asignado al ID {number - 1}")
        self.pin_scan_previous = values

    def finish_pin_detection(self):
        if not self.pin_scan_active and not self.pin_scan_detected:
            messagebox.showinfo(APP_NAME, "No hay una exploración activa ni pines detectados.")
            return
        self.pin_scan_active = False
        detected = list(self.pin_scan_detected.values())
        lever = self._choose_lever()
        self.save_config(quiet=True)
        if detected:
            self.config["buttons"] = detected
            self.save_config(quiet=True)
            self.refresh_pin_table()
            self.refresh_button_labels()
            self.scan_hint_var.set(f"{len(detected)} botones detectados. {lever} Ahora pulsa «Cargar en el Arduino».")
            self.assistant_task_var.set("Mapa de botones guardado en el perfil. El firmware definitivo aún no se ha cargado.")
            self.set_status(f"Detectados {len(detected)} botones físicos")
        else:
            self.scan_hint_var.set(f"No se ha detectado ningún botón: cada uno tiene que unir su pin con GND. {lever}")
        self.scan_button.configure(state="normal")
        self.finish_scan_button.configure(state="disabled")
        self.disconnect_serial()

    def clear_pin_detection(self):
        self.pin_scan_detected = {}
        self.pin_scan_previous = {}
        self._clear_scan_lists()
        self.scan_hint_var.set("Listas vacías. Vuelve a pulsar los botones y a mover la palanca." if self.pin_scan_active else "Listas vacías.")

    def _render_firmware(self):
        self.apply_config_form_silent()
        board = self.config.get("board", "")
        serial_only = any(name in board for name in ("Uno", "Nano", "Mega", "Solo botonera"))
        supported_hid = "Pro Micro" in board or "Leonardo" in board or "Arduino Micro" in board
        if not serial_only and not supported_hid:
            raise RuntimeError("Esta versión genera firmware automáticamente para Pro Micro, Leonardo, Uno, Nano y Mega AVR. ESP32/RP2040 requieren un firmware adaptado a su core.")
        buttons = self.config.get("buttons", [])[:16]
        if not buttons and not int(self.config.get("analog_enabled", 1)):
            raise RuntimeError("No hay nada que programar: añade algún botón o activa la entrada analógica en Ajustes.")
        if int(self.config.get("analog_enabled", 1)) and not str(self.config.get("pot_pin", "")).strip():
            raise RuntimeError("Indica el pin analógico del potenciómetro o desactiva la entrada analógica.")
        pins = ", ".join(str(b["pin"]) for b in buttons)
        ids = ", ".join(str(int(b["id"])) for b in buttons)
        names = ", ".join(json.dumps(str(b.get("label", f"Pin {b['pin']}"))) for b in buttons)
        template_path = resource_dir() / "firmware" / "Joystick_32U4_ZonaMuerta.ino"
        template = template_path.read_text(encoding="utf-8")
        if serial_only:
            template = template.replace("#include <Joystick.h>", "// Firmware serie: no usa HID ni libreria Joystick.")
            template = re.sub(
                r"Joystick_ Joystick\(.*?\);\s*\n\s*void sendMappedAxis\(int value\) \{.*?\n\}\n",
                "struct JoystickStub { void begin() {} void setButton(uint8_t, uint8_t) {} void setXAxisRange(int, int) {} void setYAxisRange(int, int) {} void setZAxisRange(int, int) {} void setRxAxisRange(int, int) {} void setRyAxisRange(int, int) {} void setRzAxisRange(int, int) {} void setRudderRange(int, int) {} void setThrottleRange(int, int) {} void setAcceleratorRange(int, int) {} void setBrakeRange(int, int) {} void setSteeringRange(int, int) {} };\nJoystickStub Joystick;\nvoid sendMappedAxis(int) {}\n",
                template,
                flags=re.S,
            )
        replacements = {
            "@@POT_PIN@@": str(self.config["pot_pin"] or "A1"), "@@AXIS_OUT@@": json.dumps(str(self.config["axis_out"]).upper()),
            "@@DEVICE_ID@@": str(self.config["device_id"]), "@@ANALOG_EN@@": "true" if int(self.config["analog_enabled"]) else "false",
            "@@DIR_OVERRIDE@@": str(self.config["cal_dir"]), "@@SPAN_DEFAULT@@": str(self.config["cal_span"]), "@@OUTPUT_HYST@@": str(self.config["output_hyst"]),
            "@@GESTURE_ENABLED@@": "true" if int(self.config["gesture_enabled"]) else "false", "@@GESTURE_A@@": str(self.config["gesture_button_a"]),
            "@@GESTURE_B@@": str(self.config["gesture_button_b"]), "@@GESTURE_HOLD_MS@@": str(self.config["gesture_hold_ms"]),
            "@@EXTRA_ADC@@": str(self.config["extra_deadzone_adc"]), "@@NUM_BUTTONS@@": str(len(buttons)), "@@BUTTON_PINS@@": pins,
            "@@BUTTON_IDS@@": ids, "@@BUTTON_ACTIVE_LOW@@": ", ".join("true" if b.get("active_low", True) else "false" for b in buttons),
            "@@BUTTON_LABELS@@": names, "@@MIN_SPAN@@": str(self.config["min_span"]), "@@DZ_MIN@@": str(self.config["deadzone_min"]),
            "@@DZ_MAX@@": str(self.config["deadzone_max"]), "@@DIR_EXTRA@@": str(self.config["dir_extra"]), "@@CONFIRM_MS@@": str(self.config["confirm_ms"]),
            "@@SAVE_REST_MS@@": str(self.config["save_rest_ms"]), "@@DEBOUNCE_MS@@": str(self.config["debounce_ms"]), "@@LOOP_MS@@": str(self.config["loop_ms"]),
            "@@ALPHA_SLOW@@": str(self.config["alpha_slow"]), "@@ALPHA_MED@@": str(self.config["alpha_medium"]), "@@ALPHA_FAST@@": str(self.config["alpha_fast"]),
            "@@VBTN_ID@@": str(self.config["virtual_button_id"]), "@@VBTN_ON@@": str(self.config["virtual_button_on"]), "@@VBTN_OFF@@": str(self.config["virtual_button_off"]),
            "@@TOP_MARGIN@@": str(self.config["top_margin_pct"]),
        }
        for key, value in replacements.items():
            template = template.replace(key, value)
        target = "Uno/Nano/Mega en modo Serie" if serial_only else "Leonardo/Micro/Pro Micro en modo HID"
        return template, target, serial_only

    def install_current_firmware(self):
        if self.pin_scan_active:
            self.finish_pin_detection()  # sin esto se instalaba el mapa de pines anterior
        if self.serial is not None:
            self.disconnect_serial()
        target = self._board_target()
        if not target:
            messagebox.showwarning(APP_NAME, "Selecciona una placa AVR compatible antes de instalar el firmware.")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning(APP_NAME, "Selecciona el puerto COM de tu Arduino.")
            return
        try:
            firmware, label, serial_only = self._render_firmware()
        except Exception as exc:
            messagebox.showerror(APP_NAME, str(exc))
            return
        if not self._confirm_port(port):
            return
        if not messagebox.askyesno(
            APP_NAME,
            f"Se va a cargar el firmware para {target['label']} en {port}.\n\n"
            "El programa que tenga ahora la placa se borrará y no se puede recuperar desde aquí. ¿Continuar?"
        ):
            return
        build_dir = work_dir() / "b" / "GarruchoControl"
        build_dir.mkdir(parents=True, exist_ok=True)
        (build_dir / "GarruchoControl.ino").write_text(firmware, encoding="utf-8")
        fqbn = target["fqbn"]
        def operation():
            cli = self._prepare_cli_for_target(target, need_joystick=bool(target.get("hid")))
            self._run_cli(cli, ["compile", "--fqbn", fqbn, str(build_dir)], timeout=600)
            before = {item.device for item in self._list_ports()}
            output = self._run_cli(cli, ["upload", "-p", port, "-b", fqbn, str(build_dir)], timeout=300)
            return {"port": self._port_after_upload(port, before, output), "label": label, "serial_only": serial_only}
        self._start_background_task("Generando y cargando el firmware definitivo… No desconectes el Arduino.", operation, self._final_firmware_uploaded)

    def _final_firmware_uploaded(self, result):
        self.scan_button.configure(state="normal")
        self.finish_scan_button.configure(state="disabled")
        self.pin_scan_active = False
        self.assistant_task_var.set(f"Firmware instalado: {result['label']}.")
        self.set_status(f"Firmware cargado en {result['port']}")
        self.refresh_ports()
        if result["port"] in self.port_combo["values"]:
            self.port_var.set(result["port"])
        if result.get("serial_only"):
            self.hid_var.set("Serie / sin HID")
            self.hid_index = -1
        self.root.after(1800, self.connect_serial)
        self.root.after(2200, self.refresh_hid_devices if not result.get("serial_only") else lambda: None)
        messagebox.showinfo(APP_NAME, "Firmware cargado correctamente.\n\nDeja el freno/potenciómetro suelto durante el primer segundo para que la placa calibre el reposo. La aplicación intentará reconectar el puerto COM automáticamente.")

    def set_status(self, text):
        self.status_var.set(text)

    def button_label(self, idx):
        buttons = self.config.get("buttons", [])
        if idx == int(self.config.get("virtual_button_id", 31)):
            return "Palanca (virtual)"
        for b in buttons:
            try:
                if int(b.get("id", -1)) == idx:
                    return str(b.get("label") or f"Pin {b.get('pin')}")
            except Exception:
                pass
        return "—"

    def load_config_to_form(self):
        for key, var in self.form_vars.items():
            var.set(str(self.config.get(key, "")))
        self.board_var.set(self.config.get("board", BOARD_CHOICES[0]))
        self.dtr_var.set(bool(self.config.get("dtr", True)))
        self.refresh_pin_table()
        self.refresh_button_labels()

    def refresh_button_labels(self):
        for i in range(len(self.button_cells)):
            self._paint_button(i)

    def refresh_pin_table(self):
        for item in self.pin_tree.get_children():
            self.pin_tree.delete(item)
        for i, b in enumerate(self.config.get("buttons", [])[:16]):
            logic = "Activo LOW" if b.get("active_low", True) else "Activo HIGH"
            self.pin_tree.insert("", "end", iid=str(i), values=(i + 1, b.get("pin", ""), b.get("id", ""), b.get("label", ""), logic))

    def refresh_ports(self):
        ports = []
        self.port_descriptions = {}
        self.port_vidpid = {}
        try:
            for item in self._list_ports():
                ports.append(item.device)
                self.port_descriptions[item.device] = " ".join(str(x) for x in (item.description, item.manufacturer, item.product) if x)
                self.port_vidpid[item.device] = (item.vid, item.pid)
        except Exception:
            pass
        self.port_combo_live["values"] = ports
        self.port_combo["values"] = ports
        if hasattr(self, "assistant_port_combo"):
            self.assistant_port_combo["values"] = ports
        boards = [name for name in ports if self.port_vidpid[name][0] in KNOWN_VIDS]
        if self.port_var.get() not in ports:
            self.port_var.set(boards[0] if boards else "")
        if boards:
            self.set_status("Arduino en " + " y ".join(boards))
        else:
            self.set_status("No veo ningún Arduino conectado")

    def refresh_hid_devices(self):
        devices = self.joystick.refresh()
        values = ["Serie / sin HID"] + [f"{d['index']} — {d['name']} ({d['buttons']} botones)" for d in devices]
        self.hid_combo["values"] = values
        if self.hid_var.get() not in values:
            best = next((i for i, d in enumerate(devices) if d["vid"] in NATIVE_VIDS), 0)
            self.hid_var.set(values[best + 1] if devices else values[0])
        if self.hid_var.get() == "Serie / sin HID":
            self.hid_index = -1
            self.hid_status_var.set("Sin leer ningún mando")
        else:
            try:
                self.hid_index = int(self.hid_var.get().split("—")[0].strip())
            except Exception:
                self.hid_index = devices[0]["index"] if devices else -1
            self.hid_status_var.set("Leyendo el mando" if devices else "Windows no ve ningún mando")
        if sys.platform != "win32":
            self.hid_status_var.set("HID WinMM solo en Windows")

    def toggle_serial(self):
        if self.serial is not None:
            self.disconnect_serial()
        else:
            self.connect_serial()

    def connect_serial(self):
        port = self.port_var.get().strip()
        if not port:
            self.refresh_ports()
            messagebox.showwarning(APP_NAME, "Selecciona un puerto COM.")
            return
        try:
            import serial
            self.serial_module = serial
            self.serial = serial.Serial(port, 115200, timeout=0.2, write_timeout=1)
            self.current_port = port
            self.serial.setDTR(bool(self.dtr_var.get()))
            time.sleep(0.15)
            self.serial.reset_input_buffer()
            self.serial_stop.clear()
            self.serial_thread = threading.Thread(target=self.serial_reader, daemon=True)
            self.serial_thread.start()
            self.live_connect_btn.configure(text="Desconectar")
            self.serial_connect_btn.configure(text="Desconectar")
            self.set_status(f"Conectado a {port}")
            self.serial_append(f"[APP] Conectado a {port} a 115200 baudios")
            self.send_command("DZ?")
        except Exception as exc:
            self.serial = None
            messagebox.showerror(APP_NAME, f"No se pudo abrir {port}:\n{exc}\n\nCierra Arduino IDE / Monitor Serie si lo tienes abierto.")

    def disconnect_serial(self):
        self.serial_stop.set()
        try:
            if self.serial:
                self.serial.close()
        except Exception:
            pass
        self.serial = None
        self.current_port = None
        self.live_connect_btn.configure(text="Conectar")
        self.serial_connect_btn.configure(text="Conectar")
        self.set_status("Puerto serie desconectado")

    def serial_reader(self):
        while not self.serial_stop.is_set():
            try:
                ser = self.serial
                if ser is None:
                    break
                raw = ser.readline()
                if raw:
                    self.serial_queue.put(raw.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                if not self.serial_stop.is_set():
                    self.serial_queue.put(f"[ERROR] {exc}")
                    self.serial_queue.put(None)
                break

    def send_command(self, command):
        if self.serial is None:
            self.serial_append("[APP] Conecta primero el puerto COM.")
            return
        try:
            self.serial.write((command.strip() + "\n").encode("ascii", errors="ignore"))
            self.serial_append(f"> {command.strip()}")
        except Exception as exc:
            self.serial_append(f"[ERROR] No se pudo enviar: {exc}")

    def send_custom_command(self):
        command = self.serial_cmd_var.get().strip()
        if command:
            self.send_command(command)
            self.serial_cmd_var.set("")

    def serial_append(self, line):
        if line.startswith("[TEL]") and not self.serial_text_visible.get():
            return
        self.serial_output.insert("end", line + "\n")
        if int(self.serial_output.index("end-1c").split(".")[0]) > MAX_LOG_ROWS:
            self.serial_output.delete("1.0", "1001.0")
        if self.auto_scroll.get():
            self.serial_output.see("end")

    def parse_serial_line(self, line):
        self.serial_append(line)
        if line.startswith("[SCAN_READY]") and self.pin_scan_active:
            self.pin_scan_ready = True
            self.scan_hint_var.set("Listo. Pulsa cada botón medio segundo, de uno en uno, y mueve la palanca despacio de punta a punta.")
            return
        if line.startswith(("[SCAN]", "[POT]")):
            self.last_scan_line = time.monotonic()
            if not self.pin_scan_active:
                self._set_gauge(None, 0.0, None, "La placa tiene el programa de prueba. Falta el paso 3 del Asistente: «Cargar en el Arduino».")
            elif line.startswith("[POT]"):
                self._handle_pot_line(line)
            else:
                self._handle_pin_scan_line(line)
            return
        if line.startswith("[TEL]"):
            fields = dict(re.findall(r"([A-Za-z_]+)=([^ |,]+)", line))
            if "adc" in fields:
                self.metric_vars["adc"].set(fields["adc"])
            if "out" in fields:
                self.metric_vars["output"].set(fields["out"])
            if "span" in fields:
                self.metric_vars["span"].set(fields["span"])
            self._update_calibration(fields)
            self._gauge_from_serial(fields)
            if "bmask" in fields:
                try:
                    self.last_tel = time.monotonic()
                    mask = int(fields["bmask"], 0)
                    self.apply_button_states([(mask >> i) & 1 for i in range(32)], source="Serie")
                except ValueError:
                    pass
            if self.serial_text_visible.get():
                self.add_log("TELEMETRÍA", "Arduino", line)
        if "[DZ]" in line:
            fields = dict(re.findall(r"([A-Za-z_]+)=([^ |,]+)", line))
            self._update_calibration(fields)
            if "span" in fields:
                self.metric_vars["span"].set(fields["span"])
            if "pct" in fields:
                try:
                    pct = float(fields["pct"])
                    self.dz_pct_var.set(f"{pct:.1f} %")
                    self.dz_scale.set(pct)
                except ValueError:
                    pass
            self.add_log("CALIBRACIÓN", "Zona muerta", line)
        elif any(tag in line for tag in ("[BOOT]", "[EEPROM]", "[AVISO]", "[ERROR]")):
            self.add_log("SERIE", "Arduino", line)

    def _update_calibration(self, fields):
        for key, metric in (("auto", "deadzone"), ("extra_adc", "extra"), ("dir", "direction")):
            if key in fields:
                self.metric_vars[metric].set("+1" if key == "dir" and fields[key] == "1" else fields[key])

    def on_dz_scale(self, value):
        self.dz_pct_var.set(f"{float(value):.1f} %")

    def apply_deadzone(self):
        pct = float(self.dz_scale.get())
        self.send_command(f"DZ={pct:.1f}%")
        self.config["extra_deadzone_pct"] = pct
        self.save_config(quiet=True)

    def relearn_travel(self):
        if self.serial is None:
            messagebox.showinfo(APP_NAME, "Conecta primero el puerto de la placa.")
            return
        if messagebox.askokcancel(APP_NAME, "La placa olvidará el recorrido y la zona muerta que ha aprendido. Úsalo después de arreglar un cable.\n\nSuelta la palanca y acepta. Un segundo después, acciónala a fondo una vez."):
            self.send_command("CAL=0")

    def reset_deadzone(self):
        self.dz_scale.set(0)
        self.dz_pct_var.set("0 %")
        self.send_command("DZ=0")
        self.config["extra_deadzone_adc"] = 0
        self.config["extra_deadzone_pct"] = 0
        self.save_config(quiet=True)

    def persist_dtr(self):
        self.config["dtr"] = bool(self.dtr_var.get())
        self.save_config(quiet=True)

    def reset_board(self):
        if self.serial is None:
            messagebox.showinfo(APP_NAME, "Conecta el puerto COM antes de reiniciar la placa.")
            return
        if not messagebox.askyesno(APP_NAME, "¿Reiniciar la placa? El firmware volverá a medir el reposo. Deja el pedal suelto."):
            return
        try:
            self.serial.setDTR(False)
            time.sleep(0.2)
            self.serial.setDTR(True)
            self.serial_append("[APP] Reinicio solicitado por DTR. Deja el pedal suelto durante la calibración inicial.")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"No se pudo reiniciar por DTR: {exc}")

    def on_board_change(self):
        self.config["board"] = self.board_var.get()
        self.save_config(quiet=True)
        self.set_status(f"Perfil seleccionado: {self.board_var.get()}")
        if hasattr(self, "assistant_task_var"):
            self.assistant_task_var.set(f"Placa seleccionada: {self.board_var.get()}. Busca el puerto COM y continúa con la detección.")

    def apply_config_form(self):
        try:
            numeric_int = ["device_id", "analog_enabled", "cal_dir", "cal_span", "extra_deadzone_adc", "min_span", "deadzone_min", "deadzone_max", "dir_extra", "confirm_ms", "save_rest_ms", "debounce_ms", "loop_ms", "output_hyst", "virtual_button_id", "virtual_button_on", "virtual_button_off", "gesture_enabled", "gesture_button_a", "gesture_button_b", "gesture_hold_ms"]
            numeric_float = ["top_margin_pct", "alpha_slow", "alpha_medium", "alpha_fast"]
            candidate = {k: v.get().strip() for k, v in self.form_vars.items()}
            for k in numeric_int:
                candidate[k] = int(candidate[k])
            for k in numeric_float:
                candidate[k] = float(candidate[k])
            if candidate["deadzone_min"] < 0 or candidate["deadzone_max"] < candidate["deadzone_min"]:
                raise ValueError("El rango de zona muerta automática no es válido.")
            if not 0 <= candidate["virtual_button_id"] <= 31:
                raise ValueError("El ID del botón virtual debe estar entre 0 y 31.")
            if candidate["cal_dir"] not in (-1, 0, 1):
                raise ValueError("El sentido inicial debe ser -1, 0 (automático) o 1.")
            if candidate["analog_enabled"] not in (0, 1) or candidate["gesture_enabled"] not in (0, 1):
                raise ValueError("Las opciones activas deben ser 1 o 0.")
            if not 1 <= candidate["device_id"] <= 15:
                raise ValueError("El ID HID debe estar entre 1 y 15.")
            if candidate["gesture_button_a"] == candidate["gesture_button_b"]:
                raise ValueError("Los dos botones del gesto físico deben ser diferentes.")
            if candidate["virtual_button_off"] >= candidate["virtual_button_on"]:
                raise ValueError("El umbral de liberación debe ser menor que el de pulsación.")
            if not 0 <= candidate["top_margin_pct"] <= 30:
                raise ValueError("El margen superior debe estar entre 0 y 30 %.")
            for k, v in candidate.items():
                self.config[k] = v
            self.config["board"] = self.board_var.get()
            self.save_config(quiet=True)
            self.refresh_button_labels()
            self.set_status("Variables aplicadas al perfil. Exporta el .ino y vuelve a cargar el firmware para aplicar cambios estructurales.")
            messagebox.showinfo(APP_NAME, "Configuración guardada. La zona muerta se puede cambiar en vivo por COM; las demás constantes se aplican al exportar y cargar el firmware.")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"Revisa los valores: {exc}")

    def add_button_row(self):
        self.edit_button_dialog(None)

    def edit_button_row(self):
        sel = self.pin_tree.selection()
        if not sel:
            messagebox.showinfo(APP_NAME, "Selecciona un botón de la tabla.")
            return
        self.edit_button_dialog(int(sel[0]))

    def edit_button_dialog(self, idx):
        current = {"pin": "", "id": 0, "label": "Botón", "active_low": True}
        if idx is not None and idx < len(self.config.get("buttons", [])):
            current.update(self.config["buttons"][idx])
        win = tk.Toplevel(self.root)
        win.title("Configurar botón")
        win.transient(self.root)
        win.grab_set()
        fields = {}
        for r, (key, label) in enumerate([("pin", "Pin físico"), ("id", "ID HID (0–31)"), ("label", "Etiqueta")]):
            ttk.Label(win, text=label).grid(row=r, column=0, padx=10, pady=7, sticky="w")
            var = tk.StringVar(value=str(current.get(key, "")))
            ttk.Entry(win, textvariable=var, width=25).grid(row=r, column=1, padx=10, pady=7)
            fields[key] = var
        low = tk.BooleanVar(value=bool(current.get("active_low", True)))
        ttk.Checkbutton(win, text="Activo en LOW (INPUT_PULLUP)", variable=low).grid(row=3, column=0, columnspan=2, padx=10, pady=7, sticky="w")
        def save():
            try:
                pin = fields["pin"].get().strip()
                hid = int(fields["id"].get())
                if not pin or not 0 <= hid <= 31:
                    raise ValueError("Pin e ID deben ser válidos.")
                data = {"pin": pin, "id": hid, "label": fields["label"].get().strip() or f"Pin {pin}", "active_low": low.get()}
                buttons = list(self.config.get("buttons", []))
                if idx is None:
                    if len(buttons) >= 16:
                        raise ValueError("El perfil admite hasta 16 botones físicos.")
                    buttons.append(data)
                else:
                    buttons[idx] = data
                self.config["buttons"] = buttons
                self.save_config(quiet=True)
                self.refresh_pin_table()
                self.refresh_button_labels()
                win.destroy()
            except Exception as exc:
                messagebox.showerror(APP_NAME, str(exc), parent=win)
        ttk.Button(win, text="Guardar", command=save).grid(row=4, column=0, columnspan=2, pady=10)

    def delete_button_row(self):
        sel = self.pin_tree.selection()
        if not sel:
            return
        idx = int(sel[0])
        self.config["buttons"].pop(idx)
        self.save_config(quiet=True)
        self.refresh_pin_table()
        self.refresh_button_labels()

    def apply_promicro_template(self):
        self.config["board"] = "Arduino Pro Micro (HID)"
        self.config["pot_pin"] = "A1"
        self.config["buttons"] = [{"pin": p, "id": i, "label": f"Pin {p}", "active_low": True} for i, p in enumerate(DEFAULT_BUTTON_PINS)]
        self.load_config_to_form()
        self.set_status("Plantilla Pro Micro / Leonardo cargada.")

    def save_profile(self):
        self.apply_config_form_silent()
        path = filedialog.asksaveasfilename(title="Guardar perfil Garrucho", defaultextension=".json", filetypes=[("Perfil JSON", "*.json")], initialfile="perfil_garrucho.json")
        if path:
            Path(path).write_text(json.dumps(self.config, indent=2, ensure_ascii=False), encoding="utf-8")
            self.set_status(f"Perfil guardado: {path}")

    def load_profile(self):
        profiles_dir = resource_dir() / "profiles"
        path = filedialog.askopenfilename(title="Cargar perfil Garrucho", initialdir=str(profiles_dir), filetypes=[("Perfil JSON", "*.json")])
        if not path:
            return
        try:
            loaded = json.loads(Path(path).read_text(encoding="utf-8"))
            self.config.update(loaded)
            self.save_config(quiet=True)
            self.load_config_to_form()
            self.set_status(f"Perfil cargado: {path}")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"No se pudo cargar el perfil:\n{exc}")

    def apply_config_form_silent(self):
        for key, var in self.form_vars.items():
            value = var.get().strip()
            try:
                value = float(value) if key in ("top_margin_pct", "alpha_slow", "alpha_medium", "alpha_fast") else int(value) if key not in ("pot_pin", "axis_out") else value
            except ValueError:
                pass
            self.config[key] = value
        self.config["board"] = self.board_var.get()
        self.save_config(quiet=True)

    def export_firmware(self):
        try:
            template, target, _serial_only = self._render_firmware()
        except Exception as exc:
            messagebox.showerror(APP_NAME, str(exc))
            return
        path = filedialog.asksaveasfilename(title="Exportar firmware Arduino", defaultextension=".ino", filetypes=[("Arduino sketch", "*.ino")], initialfile="GarruchoControl.ino")
        if path:
            Path(path).write_text(template, encoding="utf-8")
            self.set_status(f"Firmware exportado: {path}")
            messagebox.showinfo(APP_NAME, f"Firmware generado para {target}. Para cargarlo sin abrir ni editar el código, usa «Cargar en el Arduino» en la pestaña Asistente.")

    def add_log(self, event_type, control, detail):
        now = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        elapsed = int((time.monotonic() - self.session_start) * 1000)
        row = (now, elapsed, event_type, control, detail)
        self.log_rows.append(row)
        if hasattr(self, "log_tree"):
            self.log_tree.insert("", "end", values=row)
            if len(self.log_rows) > MAX_LOG_ROWS:
                del self.log_rows[:500]
                self.log_tree.delete(*self.log_tree.get_children()[:500])
            if self.auto_scroll.get():
                self.log_tree.yview_moveto(1.0)

    def export_logs(self):
        path = filedialog.asksaveasfilename(title="Guardar registro", defaultextension=".txt", filetypes=[("Texto", "*.txt"), ("CSV", "*.csv")], initialfile="Garrucho_log.txt")
        if not path:
            return
        try:
            delimiter = "," if path.lower().endswith(".csv") else "\t"
            with open(path, "w", encoding="utf-8-sig", newline="") as handle:
                writer = csv.writer(handle, delimiter=delimiter)
                writer.writerow(["Hora", "Tiempo_ms", "Evento", "Control", "Detalle"])
                writer.writerows([[str(x).replace("\n", " ") for x in row] for row in self.log_rows])
            self.set_status(f"Registro exportado: {path}")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"No se pudo guardar el registro:\n{exc}")

    def copy_logs(self):
        text = "\n".join(" | ".join(map(str, r)) for r in self.log_rows)
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.set_status("Registro copiado al portapapeles")

    def clear_logs(self):
        self.log_rows.clear()
        for item in self.log_tree.get_children():
            self.log_tree.delete(item)

    def apply_button_states(self, buttons, source="HID"):
        buttons = list(buttons)[:32]
        buttons.extend([0] * (32 - len(buttons)))
        active_count = sum(1 for x in buttons if x)
        self.button_summary_var.set("Ninguno pulsado" if not active_count else f"{active_count} pulsado" + ("s" if active_count > 1 else ""))
        for i, pressed in enumerate(buttons):
            pressed = bool(pressed)
            if pressed == bool(self.prev_buttons[i]):
                continue
            self.prev_buttons[i] = pressed
            name = f"Botón {i + 1} (ID {i})"
            if pressed:
                self.button_counts[i] += 1
                self.button_down_ms[i] = time.monotonic()
                self.add_log("PULSADO", name, f"{self.button_label(i)}, por {source}")
            else:
                duration = int((time.monotonic() - self.button_down_ms.pop(i, time.monotonic())) * 1000)
                self.add_log("SOLTADO", name, f"{self.button_label(i)}, por {source}, tras {duration} ms")
            self._paint_button(i)
        return active_count

    def update_hid(self):
        selected = self.hid_var.get()
        if selected == "Serie / sin HID" or not self.joystick.available or not self.joystick.devices or self.hid_index < 0:
            return
        try:
            self.hid_index = int(selected.split("—")[0].strip())
        except ValueError:
            pass
        data = self.joystick.read(self.hid_index)
        if time.monotonic() - self.last_scan_line < 1.0:
            self.hid_status_var.set("Con el programa de prueba, la placa todavía no funciona como mando.")
            return
        if not data:
            self.hid_status_var.set("El mando no responde. Comprueba el cable y pulsa «Actualizar».")
            return
        if time.monotonic() - self.last_tel >= 1.0:  # si la placa ya informa por el puerto, manda ella
            self.apply_button_states(data["buttons"], source="Windows")
        self.hid_status_var.set("Leyendo el mando")
        pov = data.get("pov")
        self.pov_var.set("Cruceta: centrada" if pov is None else f"Cruceta: {pov / 100.0:.0f}°")
        self._gauge_from_axes(data["axes"])
        for i, (value, (bar, val)) in enumerate(zip(data["axes"], self.axis_vars)):
            prev = self.prev_axes[i]
            if prev is None or abs(value - prev) >= 0.05:
                bar["value"] = value
                val.set(f"{value:.1f} %")
            if prev is not None and abs(value - prev) >= 2.0:
                self.add_log("EJE", AXIS_NAMES[i], f"{prev:.1f} → {value:.1f} %")
            self.prev_axes[i] = value

    def tick(self):
        self.update_hid()
        while True:
            try:
                line = self.serial_queue.get_nowait()
            except queue.Empty:
                break
            if line is None:
                self.disconnect_serial()
                self.set_status("Se ha perdido la conexión con la placa")
                continue
            self.parse_serial_line(line)
        while True:
            try:
                kind, payload = self.task_queue.get_nowait()
            except queue.Empty:
                break
            self._finish_background_task(kind, payload)
        self.root.after(40, self.tick)

    def on_close(self):
        if self.task_busy:
            if not messagebox.askyesno(APP_NAME, "Hay una operación en curso con el Arduino. Si cierras ahora, la placa puede quedarse a medias.\n\n¿Cerrar de todas formas?", icon="warning", default="no"):
                return
            process = self.cli_process
            if process is not None:
                process.kill()
        self.save_config(quiet=True)
        self.disconnect_serial()
        self.root.withdraw()
        remove_work_dirs(own=True)
        self.root.destroy()


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--extraer-herramientas":
        shutil.copyfile(resource_dir() / "herramientas.zip", Path(sys.argv[2]) / "herramientas.zip")
        return
    if sys.platform == "win32":
        try:
            ctypes.WinDLL("shcore").SetProcessDpiAwareness(1)  # texto nítido con la escala de Windows
        except (OSError, AttributeError):
            pass
    root = tk.Tk()
    GarruchoApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
