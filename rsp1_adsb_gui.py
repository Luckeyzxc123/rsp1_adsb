# -*- coding: utf-8 -*-
"""Graphical ADS-B display for the RSP1 receiver, version 1.0."""

from __future__ import annotations

import ctypes
import json
import os
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from tkinter import ttk

import numpy as np

import rsp1_adsb as adsb

VERSION = "v1.0"
MAP_PORT = 8766

TEXT = {
    "zh": {
        "title": "RSP1 ADS-B v1.0",
        "gain": "增益衰减",
        "start": "开始接收",
        "stop": "停止",
        "map": "打开地图",
        "units_ft": "单位 ft / kt",
        "units_m": "单位 m / km/h",
        "lang_menu": "语言",
        "not_started": "未开始",
        "opening": "正在打开 RSP1",
        "stopped": "接收停止",
        "error": "接收出错",
        "peak": "峰值",
        "noise": "噪声",
        "frames": "报文",
        "planes": "飞机",
        "dropped": "丢块",
        "icao": "ICAO",
        "callsign": "呼号",
        "alt_ft": "高度 ft",
        "alt_m": "高度 m",
        "lat": "纬度",
        "lon": "经度",
        "spd_kt": "速度 kt",
        "spd_kmh": "速度 km/h",
        "heading": "航向",
        "messages": "报文",
        "age": "秒",
        "pos": "位置",
        "located": "已定位",
        "no_odd": "缺奇帧",
        "no_even": "缺偶帧",
        "no_pos": "无位置帧",
        "plot": "位置图",
        "plot_wait": "收到成对的位置报文后，\n飞机出现在这里",
        "map_title": "RSP1 ADS-B v1.0 地图",
        "map_wait": "等待已定位的飞机",
        "map_wait_long": "等待已定位的飞机。呼号和高度可以先出现，经纬度要等位置报文成对到达。",
        "map_count": "已定位 %d 架",
        "alt_unit_ft": "ft",
        "alt_unit_m": "m",
    },
    "en": {
        "title": "RSP1 ADS-B v1.0",
        "gain": "Gain reduction",
        "start": "Start",
        "stop": "Stop",
        "map": "Open map",
        "units_ft": "Units ft / kt",
        "units_m": "Units m / km/h",
        "lang_menu": "Language",
        "not_started": "Not started",
        "opening": "Opening RSP1",
        "stopped": "Receiver stopped",
        "error": "Receiver error",
        "peak": "Peak",
        "noise": "Noise",
        "frames": "Frames",
        "planes": "Aircraft",
        "dropped": "Dropped",
        "icao": "ICAO",
        "callsign": "Callsign",
        "alt_ft": "Alt ft",
        "alt_m": "Alt m",
        "lat": "Lat",
        "lon": "Lon",
        "spd_kt": "Spd kt",
        "spd_kmh": "Spd km/h",
        "heading": "Hdg",
        "messages": "Msgs",
        "age": "Age",
        "pos": "Position",
        "located": "Located",
        "no_odd": "Need odd",
        "no_even": "Need even",
        "no_pos": "No position",
        "plot": "Plot",
        "plot_wait": "Aircraft appear here after\na paired position message",
        "map_title": "RSP1 ADS-B v1.0 map",
        "map_wait": "Waiting for a located aircraft",
        "map_wait_long": "Waiting for a located aircraft. Callsign and altitude can appear first.",
        "map_count": "%d located",
        "alt_unit_ft": "ft",
        "alt_unit_m": "m",
    },
}


def enable_dpi_awareness():
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def ui_font(root, size=10, bold=False):
    families = set(tkfont.families(root))
    for name in ("Microsoft YaHei", "微软雅黑", "SimSun", "宋体", "Tahoma"):
        if name in families:
            return (name, size, "bold" if bold else "normal")
    return ("TkDefaultFont", size, "bold" if bold else "normal")


class Receiver(threading.Thread):
    def __init__(self, gain):
        super().__init__(daemon=True)
        self.gain = gain
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.status = "opening"
        self.status_detail = ""
        self.error = ""
        self.stats = {"rate": 0.0, "peak": 0.0, "noise": 0.0, "frames": 0, "dropped": 0}
        self.rows = []
        self.trails = {}

    def snapshot(self):
        with self.lock:
            return self.status, self.status_detail, self.error, dict(self.stats), list(self.rows), {
                k: list(v) for k, v in self.trails.items()
            }

    def run(self):
        radio = adsb.Rsp1()
        dec = adsb.Decoder()
        try:
            adsb.check_layout()
            adsb.self_test()
            ver = radio.open_rsp1()
            radio.configure(self.gain)
            radio.start()
            with self.lock:
                self.status = "running"
                self.status_detail = f"RSP1 {radio.serial}  API {ver:.2f}  1090 MHz"
            carry = np.zeros(0, dtype=np.float32)
            t0 = time.time()
            peak = 0.0
            noise = 1.0
            current_gain = self.gain
            last_gain = 0.0
            last_publish = 0.0
            while not self.stop_event.is_set():
                try:
                    first = radio.samples.get(timeout=0.3)
                except Exception:
                    continue
                chunks = [first]
                while True:
                    try:
                        chunks.append(radio.samples.get_nowait())
                    except Exception:
                        break
                i = np.concatenate([item[0] for item in chunks])
                q = np.concatenate([item[1] for item in chunks])
                mag = np.hypot(i.astype(np.float32), q.astype(np.float32))
                peak = max(peak, float(mag.max()) if mag.size else 0.0)
                noise = float(np.median(mag)) if mag.size else noise
                buf = np.concatenate((carry, mag))
                now = time.time()
                with self.lock:
                    for bits in adsb.find_frames(buf, noise):
                        dec.feed_bits(bits, now)
                    dec.expire(now)
                    self._remember(dec, now)
                carry = buf[-360:]
                if now - last_gain > 1.0:
                    if peak > 1800 and current_gain < 59:
                        radio.set_gain(current_gain + 2)
                        current_gain = min(59, current_gain + 2)
                        last_gain = now
                    elif peak < 200 and current_gain > 20:
                        radio.set_gain(current_gain - 2)
                        current_gain = max(20, current_gain - 2)
                        last_gain = now
                if now - last_publish >= 0.4:
                    elapsed = max(now - t0, 1e-3)
                    with self.lock:
                        self.stats = {
                            "rate": radio.received / elapsed / 1e6,
                            "peak": peak,
                            "noise": noise,
                            "frames": dec.frames,
                            "dropped": radio.dropped,
                        }
                        self.rows = self._rows(dec, now)
                    peak = 0.0
                    last_publish = now
        except SystemExit as exc:
            with self.lock:
                self.error = str(exc)
                self.status = "stopped"
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                self.status = "error"
        finally:
            radio.close()

    def _remember(self, dec, now):
        live = set()
        for icao, plane in dec.planes.items():
            live.add(icao)
            if plane.lat is None or plane.lon is None:
                continue
            trail = self.trails.setdefault(icao, [])
            if not trail or abs(trail[-1][0] - plane.lat) > 1e-5 or abs(trail[-1][1] - plane.lon) > 1e-5:
                trail.append((plane.lat, plane.lon, now))
            if len(trail) > 40:
                del trail[:-40]
        for icao in list(self.trails):
            if icao not in live:
                del self.trails[icao]

    def _rows(self, dec, now):
        rows = []
        for plane in sorted(dec.planes.values(), key=lambda p: p.seen, reverse=True):
            if plane.lat is not None and plane.lon is not None:
                pos = "located"
            elif plane.even is not None and plane.odd is None:
                pos = "no_odd"
            elif plane.odd is not None and plane.even is None:
                pos = "no_even"
            else:
                pos = "no_pos"
            rows.append(
                {
                    "icao": plane.icao,
                    "callsign": plane.callsign,
                    "alt_ft": plane.altitude,
                    "speed_kt": plane.speed,
                    "altitude": "" if plane.altitude is None else str(plane.altitude),
                    "lat": "" if plane.lat is None else f"{plane.lat:.4f}",
                    "lon": "" if plane.lon is None else f"{plane.lon:.4f}",
                    "speed": "" if plane.speed is None else f"{plane.speed:.0f}",
                    "heading": "" if plane.heading is None else f"{plane.heading:.0f}",
                    "messages": str(plane.messages),
                    "age": f"{now - plane.seen:.0f}",
                    "pos": pos,
                    "lat_v": plane.lat,
                    "lon_v": plane.lon,
                }
            )
        return rows


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.lang = "zh"
        self.metric = False
        self.title(TEXT[self.lang]["title"])
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        self.geometry("%dx%d" % (min(1280, screen_w - 60), min(740, screen_h - 80)))
        self.minsize(960, 560)
        self.configure(bg="#102030")
        self.receiver = None
        self.ui_font = ui_font(self, 10)
        self.option_add("*Font", self.ui_font)

        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)

        top = tk.Frame(self, bg="#102030")
        top.grid(row=0, column=0, sticky="ew", padx=10, pady=(8, 4))
        self.gain_label = tk.Label(top, text="", fg="#d6e4f0", bg="#102030")
        self.gain_label.pack(side="left")
        self.gain = tk.IntVar(value=26)
        tk.Spinbox(top, from_=20, to=59, width=4, textvariable=self.gain).pack(side="left", padx=6)
        self.start_btn = tk.Button(top, text="", command=self.start)
        self.start_btn.pack(side="left", padx=4)
        self.stop_btn = tk.Button(top, text="", command=self.stop, state="disabled")
        self.stop_btn.pack(side="left", padx=4)
        self.map_btn = tk.Button(top, text="", command=self.open_map)
        self.map_btn.pack(side="left", padx=4)
        self.unit_btn = tk.Button(top, text="", command=self.toggle_units)
        self.unit_btn.pack(side="left", padx=4)

        self.status = tk.Label(self, text="", fg="#f2f2f2", bg="#102030", anchor="w", justify="left")
        self.status.grid(row=1, column=0, sticky="ew", padx=12, pady=(0, 6))
        self.bind("<Configure>", self._on_resize)

        body = tk.Frame(self, bg="#102030")
        body.grid(row=2, column=0, sticky="nsew", padx=10, pady=(0, 10))
        body.columnconfigure(0, weight=3, minsize=420)
        body.columnconfigure(1, weight=2, minsize=240)
        body.rowconfigure(0, weight=1)

        table_frame = tk.Frame(body, bg="#102030")
        columns = ("icao", "callsign", "altitude", "lat", "lon", "speed", "heading", "messages", "age", "pos")
        self.table = ttk.Treeview(table_frame, columns=columns, show="headings")
        widths = {
            "icao": 72,
            "callsign": 84,
            "altitude": 72,
            "lat": 78,
            "lon": 86,
            "speed": 72,
            "heading": 52,
            "messages": 52,
            "age": 42,
            "pos": 78,
        }
        for col in columns:
            self.table.heading(col, text=col)
            self.table.column(col, width=widths[col], minwidth=widths[col], anchor="center", stretch=True)
        scroll = ttk.Scrollbar(table_frame, orient="vertical", command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        table_frame.grid(row=0, column=0, sticky="nsew")

        self.canvas = tk.Canvas(body, bg="#071820", highlightthickness=0, width=240, height=200)
        self.canvas.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        self._last_rows = []
        self._last_trails = {}
        self.canvas.bind("<Configure>", self._redraw_plot)

        self.protocol("WM_DELETE_WINDOW", self.close)
        self.map_server = start_map_server(self)
        self.apply_language()
        self.after(400, self.refresh)
        self.start()
        self.after(800, self.open_map)

    def t(self, key):
        return TEXT[self.lang][key]

    def _build_menu(self):
        self.menu_bar = tk.Menu(self)
        self.lang_menu = tk.Menu(self.menu_bar, tearoff=0)
        self.lang_menu.add_command(label="中文", command=lambda: self.set_lang("zh"))
        self.lang_menu.add_command(label="English", command=lambda: self.set_lang("en"))
        self.menu_bar.add_cascade(label=self.t("lang_menu"), menu=self.lang_menu)
        self.config(menu=self.menu_bar)

    def set_lang(self, lang):
        self.lang = lang
        self.apply_language()
        self._fill_table(self._last_rows)
        self._draw_map(self._last_rows, self._last_trails)

    def toggle_units(self):
        self.metric = not self.metric
        self.apply_language()
        self._fill_table(self._last_rows)

    def apply_language(self):
        self.title(self.t("title"))
        self.gain_label.configure(text=self.t("gain"))
        self.start_btn.configure(text=self.t("start"))
        self.stop_btn.configure(text=self.t("stop"))
        self.map_btn.configure(text=self.t("map"))
        self.unit_btn.configure(text=self.t("units_m") if self.metric else self.t("units_ft"))
        self._build_menu()
        labels = {
            "icao": self.t("icao"),
            "callsign": self.t("callsign"),
            "altitude": self.t("alt_m") if self.metric else self.t("alt_ft"),
            "lat": self.t("lat"),
            "lon": self.t("lon"),
            "speed": self.t("spd_kmh") if self.metric else self.t("spd_kt"),
            "heading": self.t("heading"),
            "messages": self.t("messages"),
            "age": self.t("age"),
            "pos": self.t("pos"),
        }
        for col, text in labels.items():
            self.table.heading(col, text=text)
        if not self.receiver:
            self.status.configure(text=self.t("not_started"))

    def _alt_text(self, row):
        if row.get("alt_ft") is None:
            return ""
        if self.metric:
            return str(int(round(row["alt_ft"] * 0.3048)))
        return str(int(row["alt_ft"]))

    def _speed_text(self, row):
        if row.get("speed_kt") is None:
            return ""
        if self.metric:
            return str(int(round(row["speed_kt"] * 1.852)))
        return str(int(round(row["speed_kt"])))

    def start(self):
        if self.receiver and self.receiver.is_alive():
            return
        self.receiver = Receiver(int(self.gain.get()))
        self.receiver.start()
        self.start_btn.configure(state="disabled")
        self.stop_btn.configure(state="normal")
        self.status.configure(text=self.t("opening"))

    def stop(self):
        if self.receiver:
            self.receiver.stop_event.set()
        self.start_btn.configure(state="normal")
        self.stop_btn.configure(state="disabled")

    def refresh(self):
        if self.receiver:
            status, detail, error, stats, rows, trails = self.receiver.snapshot()
            if error:
                self.status.configure(text=error)
                self.start_btn.configure(state="normal")
                self.stop_btn.configure(state="disabled")
            else:
                head = detail if status == "running" else self.t(status)
                self.status.configure(
                    text=(
                        f"{head}    {stats['rate']:.2f} Msps    "
                        f"{self.t('peak')} {stats['peak']:.0f}    {self.t('noise')} {stats['noise']:.0f}    "
                        f"{self.t('frames')} {stats['frames']}    {self.t('planes')} {len(rows)}    "
                        f"{self.t('dropped')} {stats['dropped']}"
                    )
                )
            self._fill_table(rows)
            self._last_rows = rows
            self._last_trails = trails
            self._draw_map(rows, trails)
            if self.receiver and not self.receiver.is_alive() and not error:
                self.start_btn.configure(state="normal")
                self.stop_btn.configure(state="disabled")
        self.after(400, self.refresh)

    def _fill_table(self, rows):
        selected = self.table.selection()
        self.table.delete(*self.table.get_children())
        for row in rows:
            self.table.insert(
                "",
                "end",
                iid=row["icao"],
                values=(
                    row["icao"],
                    row["callsign"],
                    self._alt_text(row),
                    row["lat"],
                    row["lon"],
                    self._speed_text(row),
                    row["heading"],
                    row["messages"],
                    row["age"],
                    self.t(row["pos"]),
                ),
            )
        for item in selected:
            if self.table.exists(item):
                self.table.selection_add(item)

    def _on_resize(self, event):
        if event.widget is self:
            self.status.configure(wraplength=max(self.winfo_width() - 24, 200))

    def _redraw_plot(self, _event=None):
        self._draw_map(self._last_rows, self._last_trails)

    def _draw_map(self, rows, trails):
        self.canvas.delete("all")
        w = max(self.canvas.winfo_width(), 100)
        h = max(self.canvas.winfo_height(), 100)
        located = [r for r in rows if r["lat_v"] is not None and r["lon_v"] is not None]
        self.canvas.create_text(12, 12, anchor="nw", fill="#d6e4f0", text=self.t("plot"), font=self.ui_font)
        if not located:
            self.canvas.create_text(
                w / 2,
                h / 2,
                fill="#9bb0c0",
                width=max(w - 36, 120),
                justify="center",
                text=self.t("plot_wait"),
                font=self.ui_font,
            )
            return
        lats = [r["lat_v"] for r in located]
        lons = [r["lon_v"] for r in located]
        for trail in trails.values():
            for lat, lon, _ts in trail:
                lats.append(lat)
                lons.append(lon)
        min_lat, max_lat = min(lats), max(lats)
        min_lon, max_lon = min(lons), max(lons)
        if max_lat - min_lat < 0.2:
            mid = (min_lat + max_lat) / 2
            min_lat, max_lat = mid - 0.1, mid + 0.1
        if max_lon - min_lon < 0.2:
            mid = (min_lon + max_lon) / 2
            min_lon, max_lon = mid - 0.1, mid + 0.1
        pad_lat = (max_lat - min_lat) * 0.15
        pad_lon = (max_lon - min_lon) * 0.15
        min_lat -= pad_lat
        max_lat += pad_lat
        min_lon -= pad_lon
        max_lon += pad_lon

        def xy(lat, lon):
            x = 30 + (lon - min_lon) / (max_lon - min_lon) * (w - 50)
            y = 30 + (max_lat - lat) / (max_lat - min_lat) * (h - 50)
            return x, y

        for i in range(5):
            lat = min_lat + (max_lat - min_lat) * i / 4
            _x, y = xy(lat, min_lon)
            self.canvas.create_line(30, y, w - 16, y, fill="#1c3a4a")
            self.canvas.create_text(4, y, anchor="w", fill="#7f98a8", text=f"{lat:.2f}", font=("Consolas", 8))
        for i in range(5):
            lon = min_lon + (max_lon - min_lon) * i / 4
            x, _y = xy(min_lat, lon)
            self.canvas.create_line(x, 28, x, h - 16, fill="#1c3a4a")
            self.canvas.create_text(x, h - 6, anchor="s", fill="#7f98a8", text=f"{lon:.2f}", font=("Consolas", 8))

        for icao, trail in trails.items():
            if len(trail) < 2:
                continue
            pts = []
            for lat, lon, _ts in trail:
                pts.extend(xy(lat, lon))
            self.canvas.create_line(*pts, fill="#3d7ea6", width=2)

        for row in located:
            x, y = xy(row["lat_v"], row["lon_v"])
            self.canvas.create_oval(x - 5, y - 5, x + 5, y + 5, fill="#f0c14a", outline="")
            label = row["callsign"] or row["icao"]
            self.canvas.create_text(x + 8, y - 8, anchor="w", fill="#f4f7fa", text=label, font=self.ui_font)

    def open_map(self):
        webbrowser.open("http://127.0.0.1:%d/" % MAP_PORT)

    def aircraft_payload(self):
        rows = []
        trails = {}
        if self.receiver:
            _status, _detail, _error, _stats, rows, trails = self.receiver.snapshot()
        aircraft = []
        unit = self.t("alt_unit_m") if self.metric else self.t("alt_unit_ft")
        for row in rows:
            if row["lat_v"] is None or row["lon_v"] is None:
                continue
            alt = self._alt_text(row)
            aircraft.append(
                {
                    "icao": row["icao"],
                    "callsign": row["callsign"],
                    "altitude": alt,
                    "altitude_text": (alt + " " + unit) if alt else "",
                    "lat": row["lat_v"],
                    "lon": row["lon_v"],
                    "speed": self._speed_text(row),
                    "heading": row["heading"],
                    "trail": [[lat, lon] for lat, lon, _ts in trails.get(row["icao"], [])],
                }
            )
        count = len(aircraft)
        return {
            "lang": self.lang,
            "metric": self.metric,
            "map_title": self.t("map_title"),
            "map_wait": self.t("map_wait"),
            "map_wait_long": self.t("map_wait_long"),
            "map_count": self.t("map_count") % count,
            "aircraft": aircraft,
        }

    def close(self):
        self.stop()
        if self.map_server:
            self.map_server.shutdown()
        self.destroy()


MAP_PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <title>RSP1 ADS-B v1.0</title>
  <link rel="stylesheet" href="https://unpkg.com/leaflet@1.7.1/dist/leaflet.css">
  <style>
    html, body, #map { height: 100%; margin: 0; }
    #note { position: absolute; z-index: 1000; left: 12px; top: 12px; background: #102030; color: #f2f2f2;
            padding: 8px 10px; font: 14px "Microsoft YaHei", sans-serif; }
  </style>
</head>
<body>
  <div id="note">等待已定位的飞机</div>
  <div id="map"></div>
  <script src="https://unpkg.com/leaflet@1.7.1/dist/leaflet.js"></script>
  <script>
    var map = L.map("map").setView([23.0, 113.3], 8);
    L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
      maxZoom: 18,
      attribution: "&copy; OpenStreetMap"
    }).addTo(map);
    var markers = {};
    var lines = {};
    var fitted = false;
    function refresh() {
      var xhr = new XMLHttpRequest();
      xhr.open("GET", "/aircraft.json", true);
      xhr.onreadystatechange = function () {
        if (xhr.readyState !== 4 || xhr.status !== 200) return;
        var data = JSON.parse(xhr.responseText);
        document.documentElement.lang = data.lang === "en" ? "en" : "zh-CN";
        document.title = data.map_title || document.title;
        var seen = {};
        var bounds = [];
        var i, plane, label, text, icao;
        for (i = 0; i < data.aircraft.length; i++) {
          plane = data.aircraft[i];
          seen[plane.icao] = true;
          label = plane.callsign || plane.icao;
          text = label + (plane.altitude_text ? "  " + plane.altitude_text : "");
          if (!markers[plane.icao]) {
            markers[plane.icao] = L.marker([plane.lat, plane.lon]).addTo(map).bindPopup(text);
          } else {
            markers[plane.icao].setLatLng([plane.lat, plane.lon]).setPopupContent(text);
          }
          markers[plane.icao].bindTooltip(label, {permanent: true, direction: "right"});
          if (plane.trail && plane.trail.length > 1) {
            if (!lines[plane.icao]) lines[plane.icao] = L.polyline(plane.trail, {color: "#d89a1a"}).addTo(map);
            else lines[plane.icao].setLatLngs(plane.trail);
          }
          bounds.push([plane.lat, plane.lon]);
        }
        for (icao in markers) {
          if (markers.hasOwnProperty(icao) && !seen[icao]) {
            map.removeLayer(markers[icao]);
            delete markers[icao];
            if (lines[icao]) { map.removeLayer(lines[icao]); delete lines[icao]; }
          }
        }
        document.getElementById("note").innerHTML = bounds.length
          ? data.map_count
          : data.map_wait_long;
        if (!fitted && bounds.length) {
          map.fitBounds(bounds, {padding: [40, 40], maxZoom: 10});
          fitted = true;
        }
      };
      xhr.send(null);
    }
    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>
"""


def start_map_server(app):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/aircraft.json"):
                body = json.dumps(app.aircraft_payload()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            body = MAP_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt, *args):
            return

    server = ThreadingHTTPServer(("127.0.0.1", MAP_PORT), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


def main():
    enable_dpi_awareness()
    app = App()
    app.mainloop()


if __name__ == "__main__":
    main()
