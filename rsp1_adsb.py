# -*- coding: utf-8 -*-
"""RSP1 ADS-B receiver.

Opens the original SDRplay RSP1 through the installed API 3 service,
tunes 1090 MHz, and decodes Mode S / ADS-B frames.
"""

from __future__ import annotations

import argparse
import ctypes
import os
import queue
import sys
import threading
import time
from ctypes import (
    POINTER,
    Structure,
    byref,
    c_char,
    c_double,
    c_float,
    c_int,
    c_short,
    c_ubyte,
    c_uint,
    c_ushort,
    c_void_p,
)

import numpy as np

def _api_candidates():
    here = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
    bits = "x64" if ctypes.sizeof(ctypes.c_void_p) == 8 else "x86"
    return [
        os.path.join(here, "API", bits),
        os.path.join(here, bits),
        os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "SDRplay", "API", bits),
        os.path.join(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"), "SDRplay", "API", bits),
    ]


def find_api_dll():
    for folder in _api_candidates():
        dll = os.path.join(folder, "sdrplay_api.dll")
        if os.path.isfile(dll):
            return folder, dll
    return None, None


API_DIR, API_DLL = find_api_dll()
if API_DIR is None:
    API_DIR = _api_candidates()[0]
    API_DLL = os.path.join(API_DIR, "sdrplay_api.dll")
RSP1_ID = 1
FREQ_HZ = 1090e6
FS_HZ = 8e6
DECIM = 4
OUT_HZ = FS_HZ / DECIM  # 2 Msps, 2 samples per microsecond

SUCCESS = 0


class GainValues(Structure):
    _fields_ = [("curr", c_float), ("max", c_float), ("min", c_float)]


class Gain(Structure):
    _fields_ = [
        ("gRdB", c_int),
        ("LNAstate", c_ubyte),
        ("syncUpdate", c_ubyte),
        ("_pad", c_ubyte * 2),
        ("minGr", c_int),
        ("gainVals", GainValues),
    ]


class RfFreq(Structure):
    _fields_ = [("rfHz", c_double), ("syncUpdate", c_ubyte), ("_pad", c_ubyte * 7)]


class DcOffsetTuner(Structure):
    _fields_ = [
        ("dcCal", c_ubyte),
        ("speedUp", c_ubyte),
        ("_pad", c_ubyte * 2),
        ("trackTime", c_int),
        ("refreshRateTime", c_int),
    ]


class TunerParams(Structure):
    _fields_ = [
        ("bwType", c_int),
        ("ifType", c_int),
        ("loMode", c_int),
        ("gain", Gain),
        ("rfFreq", RfFreq),
        ("dcOffsetTuner", DcOffsetTuner),
    ]


class DcOffset(Structure):
    _fields_ = [("DCenable", c_ubyte), ("IQenable", c_ubyte)]


class Decimation(Structure):
    _fields_ = [
        ("enable", c_ubyte),
        ("decimationFactor", c_ubyte),
        ("wideBandSignal", c_ubyte),
    ]


class Agc(Structure):
    _fields_ = [
        ("enable", c_int),
        ("setPoint_dBfs", c_int),
        ("attack_ms", c_ushort),
        ("decay_ms", c_ushort),
        ("decay_delay_ms", c_ushort),
        ("decay_threshold_dB", c_ushort),
        ("syncUpdate", c_int),
    ]


class ControlParams(Structure):
    _fields_ = [
        ("dcOffset", DcOffset),
        ("decimation", Decimation),
        ("_pad", c_ubyte * 3),
        ("agc", Agc),
        ("adsbMode", c_int),
    ]


class Rsp1aTuner(Structure):
    _fields_ = [("biasTEnable", c_ubyte)]


class Rsp2Tuner(Structure):
    _fields_ = [
        ("biasTEnable", c_ubyte),
        ("_pad", c_ubyte * 3),
        ("amPortSel", c_int),
        ("antennaSel", c_int),
        ("rfNotchEnable", c_ubyte),
        ("_pad2", c_ubyte * 3),
    ]


class RspDuoTuner(Structure):
    _fields_ = [
        ("biasTEnable", c_ubyte),
        ("_pad", c_ubyte * 3),
        ("tuner1AmPortSel", c_int),
        ("tuner1AmNotchEnable", c_ubyte),
        ("rfNotchEnable", c_ubyte),
        ("rfDabNotchEnable", c_ubyte),
        ("_pad2", c_ubyte),
    ]


class RspDxTuner(Structure):
    _fields_ = [("hdrBw", c_int)]


class RxChannel(Structure):
    _fields_ = [
        ("tunerParams", TunerParams),
        ("ctrlParams", ControlParams),
        ("rsp1aTunerParams", Rsp1aTuner),
        ("_pad", c_ubyte * 3),
        ("rsp2TunerParams", Rsp2Tuner),
        ("rspDuoTunerParams", RspDuoTuner),
        ("rspDxTunerParams", RspDxTuner),
    ]


class FsFreq(Structure):
    _fields_ = [
        ("fsHz", c_double),
        ("syncUpdate", c_ubyte),
        ("reCal", c_ubyte),
        ("_pad", c_ubyte * 6),
    ]


class SyncUpdate(Structure):
    _fields_ = [("sampleNum", c_uint), ("period", c_uint)]


class ResetFlags(Structure):
    _fields_ = [
        ("resetGainUpdate", c_ubyte),
        ("resetRfUpdate", c_ubyte),
        ("resetFsUpdate", c_ubyte),
    ]


class Rsp1aParams(Structure):
    _fields_ = [("rfNotchEnable", c_ubyte), ("rfDabNotchEnable", c_ubyte)]


class Rsp2Params(Structure):
    _fields_ = [("extRefOutputEn", c_ubyte)]


class RspDuoParams(Structure):
    _fields_ = [("extRefOutputEn", c_int)]


class RspDxParams(Structure):
    _fields_ = [
        ("hdrEnable", c_ubyte),
        ("biasTEnable", c_ubyte),
        ("_pad", c_ubyte * 2),
        ("antennaSel", c_int),
        ("rfNotchEnable", c_ubyte),
        ("rfDabNotchEnable", c_ubyte),
        ("_pad2", c_ubyte * 2),
    ]


class DevParams(Structure):
    _fields_ = [
        ("ppm", c_double),
        ("fsFreq", FsFreq),
        ("syncUpdate", SyncUpdate),
        ("resetFlags", ResetFlags),
        ("_pad", c_ubyte),
        ("mode", c_int),
        ("samplesPerPkt", c_uint),
        ("rsp1aParams", Rsp1aParams),
        ("rsp2Params", Rsp2Params),
        ("_pad2", c_ubyte),
        ("rspDuoParams", RspDuoParams),
        ("rspDxParams", RspDxParams),
    ]


class DeviceParams(Structure):
    _fields_ = [
        ("devParams", POINTER(DevParams)),
        ("rxChannelA", POINTER(RxChannel)),
        ("rxChannelB", POINTER(RxChannel)),
    ]


class Device(Structure):
    _fields_ = [
        ("SerNo", c_char * 64),
        ("hwVer", c_ubyte),
        ("_pad", c_ubyte * 3),
        ("tuner", c_int),
        ("rspDuoMode", c_int),
        ("valid", c_ubyte),
        ("_pad2", c_ubyte * 3),
        ("rspDuoSampleFreq", c_double),
        ("dev", c_void_p),
    ]


class StreamCbParams(Structure):
    _fields_ = [
        ("firstSampleNum", c_uint),
        ("grChanged", c_int),
        ("rfChanged", c_int),
        ("fsChanged", c_int),
        ("numSamples", c_uint),
    ]


STREAM_CB = ctypes.CFUNCTYPE(
    None, POINTER(c_short), POINTER(c_short), POINTER(StreamCbParams), c_uint, c_uint, c_void_p
)
EVENT_CB = ctypes.CFUNCTYPE(None, c_int, c_int, c_void_p, c_void_p)


class CallbackFns(Structure):
    _fields_ = [
        ("StreamACbFn", STREAM_CB),
        ("StreamBCbFn", STREAM_CB),
        ("EventCbFn", EVENT_CB),
    ]


def check_layout():
    expect = {
        TunerParams: 72,
        ControlParams: 32,
        RxChannel: 144,
        DevParams: 64,
        Device: 96,
    }
    for cls, size in expect.items():
        got = ctypes.sizeof(cls)
        if got != size:
            raise SystemExit(f"结构体 {cls.__name__} 大小是 {got}，应为 {size}")


class Rsp1:
    def __init__(self):
        folder, dll = find_api_dll()
        if not dll:
            raise SystemExit("找不到 sdrplay_api.dll。请确认已安装 SDRplay API。")
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(folder)
        else:
            os.environ["PATH"] = folder + os.pathsep + os.environ.get("PATH", "")
        self.dll = ctypes.CDLL(dll)
        self._bind()
        self.dev = None
        self.device = None
        self.opened = False
        self.selected = False
        self.streaming = False
        self.samples = queue.Queue(maxsize=4000)
        self.dropped = 0
        self.received = 0
        self.overload = False
        self._stream_cb = STREAM_CB(self._on_stream)
        self._stream_cb_b = STREAM_CB(self._on_stream_b)
        self._event_cb = EVENT_CB(self._on_event)
        self.channels = None
        self.params = None

    def _bind(self):
        d = self.dll
        d.sdrplay_api_Open.restype = c_int
        d.sdrplay_api_Close.restype = c_int
        d.sdrplay_api_ApiVersion.argtypes = [POINTER(c_float)]
        d.sdrplay_api_ApiVersion.restype = c_int
        d.sdrplay_api_LockDeviceApi.restype = c_int
        d.sdrplay_api_UnlockDeviceApi.restype = c_int
        d.sdrplay_api_GetDevices.argtypes = [POINTER(Device), POINTER(c_uint), c_uint]
        d.sdrplay_api_GetDevices.restype = c_int
        d.sdrplay_api_SelectDevice.argtypes = [POINTER(Device)]
        d.sdrplay_api_SelectDevice.restype = c_int
        d.sdrplay_api_ReleaseDevice.argtypes = [POINTER(Device)]
        d.sdrplay_api_ReleaseDevice.restype = c_int
        d.sdrplay_api_GetErrorString.argtypes = [c_int]
        d.sdrplay_api_GetErrorString.restype = ctypes.c_char_p
        d.sdrplay_api_GetDeviceParams.argtypes = [c_void_p, POINTER(POINTER(DeviceParams))]
        d.sdrplay_api_GetDeviceParams.restype = c_int
        d.sdrplay_api_Init.argtypes = [c_void_p, POINTER(CallbackFns), c_void_p]
        d.sdrplay_api_Init.restype = c_int
        d.sdrplay_api_Uninit.argtypes = [c_void_p]
        d.sdrplay_api_Uninit.restype = c_int
        d.sdrplay_api_Update.argtypes = [c_void_p, c_int, c_int, c_int]
        d.sdrplay_api_Update.restype = c_int

    def err(self, rc):
        text = self.dll.sdrplay_api_GetErrorString(rc)
        return text.decode("ascii", "replace") if text else str(rc)

    def check(self, rc, what):
        if rc != SUCCESS:
            raise SystemExit(f"{what} 失败: {self.err(rc)}")

    def open_rsp1(self):
        self.check(self.dll.sdrplay_api_Open(), "打开 API")
        self.opened = True
        ver = c_float()
        self.check(self.dll.sdrplay_api_ApiVersion(byref(ver)), "读取 API 版本")
        if abs(ver.value - 3.09) > 0.02:
            raise SystemExit(f"API 版本是 {ver.value:.2f}，这份程序按 3.09 写的")
        self.check(self.dll.sdrplay_api_LockDeviceApi(), "锁定设备")
        devs = (Device * 16)()
        n = c_uint(0)
        rc = self.dll.sdrplay_api_GetDevices(devs, byref(n), 16)
        if rc != SUCCESS:
            self.dll.sdrplay_api_UnlockDeviceApi()
            raise SystemExit(f"列举设备失败: {self.err(rc)}")
        chosen = None
        for i in range(n.value):
            if devs[i].hwVer == RSP1_ID:
                chosen = i
                break
        if chosen is None:
            self.dll.sdrplay_api_UnlockDeviceApi()
            names = ", ".join(f"hwVer={devs[i].hwVer}" for i in range(n.value)) or "无"
            raise SystemExit("没有找到 RSP1。当前设备: " + names + "。请插上 RSP1，并关掉 SDR# 和 SDRuno。")
        self.device = Device.from_buffer_copy(devs[chosen])
        # Keep a live struct; SelectDevice writes the handle back into it.
        self._live = devs[chosen]
        rc = self.dll.sdrplay_api_SelectDevice(byref(self._live))
        self.dll.sdrplay_api_UnlockDeviceApi()
        self.check(rc, "选择 RSP1")
        self.selected = True
        self.dev = self._live.dev
        params = POINTER(DeviceParams)()
        self.check(self.dll.sdrplay_api_GetDeviceParams(self.dev, byref(params)), "读取设备参数")
        self.params = params.contents
        ch = self.params.rxChannelA.contents
        dp = self.params.devParams.contents
        if abs(dp.fsFreq.fsHz - 2e6) > 1 or abs(ch.tunerParams.rfFreq.rfHz - 200e6) > 1 or ch.tunerParams.gain.gRdB != 50:
            raise SystemExit(
                "设备参数布局不对: "
                f"fs={dp.fsFreq.fsHz} rf={ch.tunerParams.rfFreq.rfHz} gr={ch.tunerParams.gain.gRdB}"
            )
        self.channels = ch
        self.serial = self._live.SerNo.split(b"\x00", 1)[0].decode("ascii", "replace")
        return ver.value

    def configure(self, gain_reduction):
        ch = self.channels
        dp = self.params.devParams.contents
        ch.ctrlParams.dcOffset.DCenable = 1
        ch.ctrlParams.dcOffset.IQenable = 0
        ch.tunerParams.bwType = 5000
        ch.tunerParams.ifType = 0
        ch.tunerParams.loMode = 1
        ch.tunerParams.rfFreq.rfHz = FREQ_HZ
        ch.tunerParams.gain.gRdB = int(gain_reduction)
        ch.tunerParams.gain.LNAstate = 0
        ch.tunerParams.gain.minGr = 20
        ch.tunerParams.dcOffsetTuner.dcCal = 4
        ch.tunerParams.dcOffsetTuner.speedUp = 0
        ch.tunerParams.dcOffsetTuner.trackTime = 63
        ch.ctrlParams.agc.enable = 0
        ch.ctrlParams.adsbMode = 1  # NO_DECIMATION_LOWPASS, then we decimate to 2 Msps
        ch.ctrlParams.decimation.enable = 1
        ch.ctrlParams.decimation.decimationFactor = DECIM
        ch.ctrlParams.decimation.wideBandSignal = 0
        dp.fsFreq.fsHz = FS_HZ
        dp.mode = 0

    def start(self):
        fns = CallbackFns(self._stream_cb, self._stream_cb_b, self._event_cb)
        self._fns = fns
        self.check(self.dll.sdrplay_api_Init(self.dev, byref(fns), None), "开始接收")
        self.streaming = True
        # Frequency sometimes needs an explicit update after Init.
        self.channels.tunerParams.rfFreq.rfHz = FREQ_HZ
        self.check(
            self.dll.sdrplay_api_Update(self.dev, self._live.tuner or 1, 0x00020000, 0),
            "设置 1090 MHz",
        )

    def set_gain(self, gain_reduction):
        gain_reduction = max(20, min(59, int(gain_reduction)))
        self.channels.tunerParams.gain.gRdB = gain_reduction
        rc = self.dll.sdrplay_api_Update(self.dev, self._live.tuner or 1, 0x00008000, 0)
        return rc == SUCCESS, gain_reduction

    def _on_stream(self, xi, xq, params, num_samples, reset, ctx):
        n = int(num_samples)
        if n <= 0:
            return
        self.received += n
        i = np.ctypeslib.as_array(xi, shape=(n,)).copy()
        q = np.ctypeslib.as_array(xq, shape=(n,)).copy()
        try:
            self.samples.put_nowait((i, q))
        except queue.Full:
            self.dropped += 1

    def _on_stream_b(self, xi, xq, params, num_samples, reset, ctx):
        return

    def _on_event(self, event_id, tuner, params, ctx):
        if event_id == 1:
            self.overload = True
        elif event_id == 2:
            self.overload = False

    def close(self):
        if self.streaming:
            self.dll.sdrplay_api_Uninit(self.dev)
            self.streaming = False
        if self.selected:
            self.dll.sdrplay_api_ReleaseDevice(byref(self._live))
            self.selected = False
        if self.opened:
            self.dll.sdrplay_api_Close()
            self.opened = False


# --- Mode S / ADS-B -------------------------------------------------------

CRC_POLY = 0xFFF409
CHARSET = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######"


def modes_crc(msg_bits):
    """True when the Mode S CRC of a DF11/17/18 frame is valid."""
    df = bits_to_int(msg_bits[:5])
    if df not in (11, 17, 18):
        return False
    crc = 0
    for bit in msg_bits:
        high = crc & 0x800000
        crc = ((crc << 1) | int(bit)) & 0xFFFFFF
        if high:
            crc ^= CRC_POLY
    return crc == 0


def bits_to_int(bits):
    v = 0
    for bit in bits:
        v = (v << 1) | int(bit)
    return v


def hex_to_bits(text):
    raw = bytes.fromhex(text)
    bits = np.unpackbits(np.frombuffer(raw, dtype=np.uint8))
    return bits


def decode_callsign(me):
    chars = []
    for i in range(8):
        chars.append(CHARSET[bits_to_int(me[8 + i * 6 : 14 + i * 6])])
    return "".join(chars).replace("#", "").strip()


def decode_altitude(me):
    ac = bits_to_int(me[8:20])
    if ac == 0:
        return None
    q = (ac >> 4) & 1
    if not q:
        return None
    n = ((ac & 0x0FE0) >> 1) | (ac & 0x000F)
    return n * 25 - 1000


def cpr_nl(lat):
    if abs(lat) >= 87.0:
        return 1
    # Standard ADS-B NL lookup via the published formula.
    nz = 15.0
    a = 1.0 - np.cos(np.pi / (2.0 * nz))
    b = np.cos(np.pi / 180.0 * lat) ** 2
    try:
        nl = int(np.floor(2.0 * np.pi / np.arccos(1.0 - a / b)))
    except (ValueError, ZeroDivisionError):
        return 1
    return max(nl, 1)


def decode_cpr(even, odd):
    lat_e, lon_e = even
    lat_o, lon_o = odd
    dlat_e = 360.0 / 60.0
    dlat_o = 360.0 / 59.0
    j = int(np.floor(((59.0 * lat_e - 60.0 * lat_o) / 131072.0) + 0.5))
    lat_even = dlat_e * ((j % 60) + lat_e / 131072.0)
    lat_odd = dlat_o * ((j % 59) + lat_o / 131072.0)
    if lat_even >= 270.0:
        lat_even -= 360.0
    if lat_odd >= 270.0:
        lat_odd -= 360.0
    if cpr_nl(lat_even) != cpr_nl(lat_odd):
        return None
    if abs(lat_even) > 87.0 or abs(lat_odd) > 87.0:
        return None
    # Use the most recent frame's latitude. Caller passes even/odd only;
    # the fresher one is chosen outside if needed. Here return both and let caller pick.
    return lat_even, lat_odd


def decode_lon(lat, lon_e, lon_o, odd_is_newer):
    nl = cpr_nl(lat)
    ni = max(nl - 1, 1) if odd_is_newer else max(nl, 1)
    dlon = 360.0 / ni
    if odd_is_newer:
        m = int(np.floor(((lon_e * (nl - 1) - lon_o * nl) / 131072.0) + 0.5))
        lon = dlon * ((m % ni) + lon_o / 131072.0)
    else:
        ni = max(nl, 1)
        dlon = 360.0 / ni
        m = int(np.floor(((lon_e * (nl - 1) - lon_o * nl) / 131072.0) + 0.5))
        lon = dlon * ((m % ni) + lon_e / 131072.0)
    if lon >= 180.0:
        lon -= 360.0
    return lon


def decode_velocity(me):
    subtype = bits_to_int(me[5:8])
    if subtype not in (1, 2):
        return None, None
    ew_sign = bits_to_int(me[13:14])
    ew = bits_to_int(me[14:24])
    ns_sign = bits_to_int(me[24:25])
    ns = bits_to_int(me[25:35])
    if ew == 0 or ns == 0:
        return None, None
    scale = 4 if subtype == 2 else 1
    vew = (ew - 1) * scale
    vns = (ns - 1) * scale
    if ew_sign:
        vew = -vew
    if ns_sign:
        vns = -vns
    speed = float(np.hypot(vew, vns))
    heading = float(np.degrees(np.arctan2(vew, vns)) % 360.0)
    return speed, heading


class Aircraft:
    def __init__(self, icao):
        self.icao = icao
        self.callsign = ""
        self.altitude = None
        self.lat = None
        self.lon = None
        self.speed = None
        self.heading = None
        self.seen = 0.0
        self.messages = 0
        self.even = None
        self.odd = None


class Decoder:
    def __init__(self):
        self.planes = {}
        self.frames = 0
        self.bad = 0

    def feed_bits(self, bits, now):
        if not modes_crc(bits):
            self.bad += 1
            return None
        df = bits_to_int(bits[:5])
        if df not in (11, 17, 18):
            return None
        icao = f"{bits_to_int(bits[8:32]):06X}"
        me = bits[32:88]
        tc = bits_to_int(me[:5])
        plane = self.planes.get(icao)
        if plane is None:
            plane = Aircraft(icao)
            self.planes[icao] = plane
        plane.seen = now
        plane.messages += 1
        self.frames += 1
        if df == 11:
            return plane
        if 1 <= tc <= 4:
            plane.callsign = decode_callsign(me)
        elif tc == 19:
            speed, heading = decode_velocity(me)
            if speed is not None:
                plane.speed = speed
                plane.heading = heading
        elif 9 <= tc <= 18 or 20 <= tc <= 22:
            alt = decode_altitude(me)
            if alt is not None:
                plane.altitude = alt
            odd = bits_to_int(me[21:22])
            lat_cpr = bits_to_int(me[22:39])
            lon_cpr = bits_to_int(me[39:56])
            if odd:
                plane.odd = (lat_cpr, lon_cpr, now)
            else:
                plane.even = (lat_cpr, lon_cpr, now)
            self._fix(plane, odd_is_newer=bool(odd), now=now)
        return plane

    def _fix(self, plane, odd_is_newer, now):
        if plane.even is None or plane.odd is None:
            return
        if abs(plane.even[2] - plane.odd[2]) > 10.0:
            return
        lats = decode_cpr(plane.even[:2], plane.odd[:2])
        if lats is None:
            return
        lat = lats[1] if odd_is_newer else lats[0]
        lon = decode_lon(lat, plane.even[1], plane.odd[1], odd_is_newer)
        plane.lat = lat
        plane.lon = lon

    def expire(self, now, ttl=60.0):
        dead = [k for k, p in self.planes.items() if now - p.seen > ttl]
        for k in dead:
            del self.planes[k]


def _slice_bits(mag, start, length):
    base = start + 16
    if start < 0 or base + length * 2 > mag.size:
        return None
    bits = np.empty(length, dtype=np.uint8)
    for b in range(length):
        bits[b] = 1 if mag[base + 2 * b] >= mag[base + 2 * b + 1] else 0
    return bits


def find_frames(mag, noise):
    """Return Mode S frames found in a 2 Msps magnitude buffer.

    Real RSP1 pulses are a couple of samples wide, so the preamble is found
    from peak spacing rather than a single-sample template.
    """
    if mag.size < 240:
        return []
    thr = max(220.0, float(noise) * 2.0)
    peaks = np.flatnonzero((mag[1:-1] >= mag[:-2]) & (mag[1:-1] > mag[2:]) & (mag[1:-1] > thr)) + 1
    frames = []
    used_until = -1
    for i in range(len(peaks) - 3):
        d1 = int(peaks[i + 1] - peaks[i])
        d2 = int(peaks[i + 2] - peaks[i + 1])
        d3 = int(peaks[i + 3] - peaks[i + 2])
        if d1 not in (1, 2, 3) or d2 not in (4, 5, 6) or d3 not in (1, 2, 3):
            continue
        hit = int(peaks[i])
        if hit < used_until:
            continue
        for start in range(hit - 4, hit + 5):
            bits = _slice_bits(mag, start, 112)
            if bits is None:
                continue
            df = bits_to_int(bits[:5])
            length = 56 if df < 16 else 112
            bits = bits[:length]
            if not modes_crc(bits):
                continue
            frames.append(bits)
            used_until = start + 16 + length * 2
            break
    return frames


def self_test():
    samples = [
        "8D4840D6202CC371C32CE0576098",
        "8D75804B580FF2CF7E9BA6F701D0",
        "8D75804B580FF6B283EB7A157117",
    ]
    dec = Decoder()
    now = time.time()
    names = []
    for text in samples:
        bits = hex_to_bits(text)
        if not modes_crc(bits):
            raise SystemExit("自检失败，CRC 不通过: " + text)
        plane = dec.feed_bits(bits, now)
        if plane is None:
            raise SystemExit("自检失败，报文没有解开: " + text)
        names.append(plane.callsign or plane.icao)
    plane = dec.planes.get("4840D6")
    if plane is None or plane.callsign != "KLM1023":
        raise SystemExit("自检失败，呼号不是 KLM1023: " + str(None if plane is None else plane.callsign))
    other = dec.planes.get("75804B")
    if other is None or other.lat is None or other.lon is None:
        raise SystemExit("自检失败，位置没有算出来")
    return other.lat, other.lon


def render(dec, stats):
    lines = []
    lines.append(
        f"RSP1 ADS-B   1090 MHz   {stats['rate']:.2f} Msps   "
        f"峰值 {stats['peak']:.0f}   噪声 {stats['noise']:.0f}   "
        f"报文 {dec.frames}   飞机 {len(dec.planes)}   丢块 {stats['dropped']}"
    )
    if stats["overload"]:
        lines.append("前端过载，已自动加大增益衰减。")
    lines.append(f"{'ICAO':<8}{'呼号':<10}{'高度ft':>8}{'纬度':>11}{'经度':>12}{'速度kt':>8}{'航向':>7}{'报文':>6}")
    now = time.time()
    rows = sorted(dec.planes.values(), key=lambda p: p.seen, reverse=True)
    if not rows:
        lines.append("还没有解出飞机。继续等飞机的 ADS-B 报文。")
    for p in rows[:20]:
        alt = "" if p.altitude is None else str(p.altitude)
        lat = "" if p.lat is None else f"{p.lat:.4f}"
        lon = "" if p.lon is None else f"{p.lon:.4f}"
        spd = "" if p.speed is None else f"{p.speed:.0f}"
        hdg = "" if p.heading is None else f"{p.heading:.0f}"
        age = now - p.seen
        lines.append(
            f"{p.icao:<8}{p.callsign:<10}{alt:>8}{lat:>11}{lon:>12}{spd:>8}{hdg:>7}{p.messages:>6}  {age:4.0f}s"
        )
    return "\n".join(lines)


def run(seconds, gain):
    check_layout()
    lat, lon = self_test()
    print(f"解码自检通过。示例位置 {lat:.4f}, {lon:.4f}")
    radio = Rsp1()
    dec = Decoder()
    try:
        ver = radio.open_rsp1()
        print(f"已打开 RSP1  序列号 {radio.serial}  API {ver:.2f}")
        radio.configure(gain)
        radio.start()
        print("正在收 1090 MHz。按 Ctrl+C 停止。")
        carry = np.zeros(0, dtype=np.float32)
        t0 = time.time()
        sample_count = 0
        last_draw = 0.0
        peak = 0.0
        noise = 1.0
        current_gain = gain
        last_gain_adjust = 0.0
        while True:
            if seconds and time.time() - t0 >= seconds:
                break
            try:
                i, q = radio.samples.get(timeout=0.5)
            except queue.Empty:
                if time.time() - t0 > 3 and sample_count == 0:
                    raise SystemExit("RSP1 已打开，但没有收到采样。请关掉正在使用它的 SDR# 或 SDRuno。")
                continue
            sample_count += i.size
            mag = np.hypot(i.astype(np.float32), q.astype(np.float32))
            peak = float(mag.max()) if mag.size else peak
            noise = float(np.median(mag)) if mag.size else noise
            buf = np.concatenate((carry, mag))
            now = time.time()
            for bits in find_frames(buf, noise):
                dec.feed_bits(bits, now)
            carry = buf[-360:]
            dec.expire(now)
            # Keep the strongest pulses below clipping. 12-bit samples sit inside int16.
            if now - last_gain_adjust > 1.0:
                if peak > 1800 and current_gain < 59:
                    ok, current_gain = radio.set_gain(current_gain + 2)
                    last_gain_adjust = now
                elif peak < 200 and current_gain > 20:
                    ok, current_gain = radio.set_gain(current_gain - 2)
                    last_gain_adjust = now
            if now - last_draw >= 1.0:
                elapsed = max(now - t0, 1e-3)
                stats = {
                    "rate": radio.received / elapsed / 1e6,
                    "peak": peak,
                    "noise": noise,
                    "dropped": radio.dropped,
                    "overload": radio.overload,
                }
                text = render(dec, stats)
                sys.stdout.write("\n" + text + "\n")
                sys.stdout.flush()
                last_draw = now
                peak = 0.0
    except KeyboardInterrupt:
        print("\n已停止。")
    finally:
        radio.close()
    return dec


def main():
    parser = argparse.ArgumentParser(description="用 RSP1 接收 1090 MHz ADS-B")
    parser.add_argument("--seconds", type=float, default=0, help="运行秒数，0 表示一直运行")
    parser.add_argument("--gain", type=int, default=40, help="增益衰减 dB，20 最灵敏，59 最不灵敏")
    parser.add_argument("--self-test", action="store_true", help="只做解码自检，不打开设备")
    args = parser.parse_args()
    if args.self_test:
        lat, lon = self_test()
        print(f"解码自检通过。示例位置 {lat:.4f}, {lon:.4f}")
        return
    run(args.seconds, args.gain)


if __name__ == "__main__":
    main()
