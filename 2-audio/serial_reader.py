#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
串口消息读取和验证脚本
Serial Message Reading and Validation Script

用于读取串口发送的消息，验证头部和校验码，并打印消息数据。
Used to read messages sent via serial port, validate headers and checksums, and print message data.

消息格式 / Message Format:
同步头(1) + 用户ID(1) + 消息类型(1) + 消息长度(2) + 消息ID(2) + 消息数据(N) + 校验码(1)
Sync Header(1) + User ID(1) + Message Type(1) + Message Length(2) + Message ID(2) + Message Data(N) + Checksum(1)
"""

import gzip
import re
import serial
import struct
import time
import sys
import argparse
import json
import threading
import select
from typing import Optional, Tuple

try:
    import numpy as np
except ImportError:
    np = None

DEFAULT_CONTROL_PORT = '/dev/ttyUSB0'
DEFAULT_AUDIO_PORT = '/dev/ttyACM0'


class SerialMessageReader:
    """
    串口消息读取器
    Serial Message Reader
    """

    # 消息格式常量 / Message format constants
    SYNC_HEADER = 0xA5
    USER_ID = 0x01
    WAKEUP_MSG_TYPE = 0x04
    MANUAL_WAKEUP_TYPE = 0x05
    AUDIO_DATA_TYPE = 0x06
    HANDSHAKE_MSG_TYPE = 0x01
    HANDSHAKE_ACK_TYPE = 0xFF
    HEADER_SIZE = 7
    MAX_MESSAGE_SIZE = 1024

    def __init__(self, port: str, raw_audio_port: str,
                 baudrate: int = 115200, pcm_file: Optional[str] = 'audio.pcm'):
        self.port = port
        self.raw_audio_port = raw_audio_port
        self.single_port_mode = (self.port == self.raw_audio_port)
        self.baudrate = baudrate
        self.serial_conn: Optional[serial.Serial] = None
        self.raw_audio_serial_conn: Optional[serial.Serial] = None
        self.message_count = 0
        self.message_id = 0
        # None means estimate DOA from the live stream and do not write a file.
        self.pcm_file = pcm_file
        self.running = True
        self.lock = threading.Lock()
        self.audio_lock = threading.Lock()
        self.pcm_lock = threading.Lock()
        self.is_recording = False  # 是否正在录制音频 / Whether recording audio
        self.unexpected_audio_on_control_warned = False
        self._control_text = b''
        # 六麦环形阵列，半径按 40 mm 估算。0° 对准通道 0 所在方向。
        # Circular 6-mic array. Radius is assumed 40 mm. 0° faces channel 0.
        self.doa_radius_m = 0.040
        self.doa_sample_rate = 16000
        self._doa_pending = None
        self._last_doa_angle = None
        self._last_doa_print = 0.0
        self._record_started = 0.0
        self._audio_samples = 0
        self._audio_peak = 0
        self._silence_reported = False
        self._started_at = 0.0
        self._want_original_audio = False
        self._handshake_seen = False
        self._enable_attempts = 0
        self._audio_prompt_shown = False
        # 每次 RMS 过门限的估计都通知。打印抑制不作用在这里。
        # Notified for every estimate that passes the RMS gate, including
        # ones the print suppressor drops.
        self.on_doa = None

    # =============================
    # 串口操作 / Serial Port Operations
    # =============================
    def open_serial(self) -> bool:
        """
        打开控制串口和音频串口
        Open control and audio serial ports

        ListenGo Circular 6-Microphone 有两个口：
        CH340 /dev/ttyUSB0 走控制协议（版本、唤醒、声源角度），
        CDC ACM /dev/ttyACM0 只输出原始 PCM。
        两个路径相同才是单串口模式。
        """
        self.serial_conn = self._open_serial_connection(self.port, "控制")
        if not self.serial_conn:
            return False
        # 控制口也是设备的内核控制台。打开串口时线路上的 break 会让
        # Magic SysRq 吃掉下一字节，开启音频的帧头 0xA5 就会丢掉。
        # The control port is also the kernel console. A break arms Magic
        # SysRq for one byte and would swallow the 0xA5 frame header.
        self._absorb_sysrq_byte()

        if self.single_port_mode:
            self.raw_audio_serial_conn = self.serial_conn
            print(f"单串口模式: 控制与原始音频共用 {self.port}")
            return True

        self.raw_audio_serial_conn = self._open_serial_connection(
            self.raw_audio_port, "原始音频")
        if not self.raw_audio_serial_conn:
            self.close_serial()
            return False

        print(f"原始音频将从独立串口接收: {self.raw_audio_port}")

        return True

    def _open_serial_connection(self, port: str, label: str) -> Optional[serial.Serial]:
        """
        打开单个串口连接
        Open one serial connection
        """
        try:
            serial_conn = serial.Serial(
                port=port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0
            )
            if serial_conn.is_open:
                print(f"{label}串口已打开: {port}, 波特率: {self.baudrate}")
                return serial_conn
            print(f"无法打开{label}串口: {port}")
            return None
        except Exception as e:
            print(f"{label}串口打开失败: {e}")
            return None

    def _absorb_sysrq_byte(self):
        """
        先送一个空字节，把已经武装的 SysRq 消化掉，再丢掉启动时的控制台输出。
        Send one NUL so an armed SysRq consumes that instead of a frame header.
        """
        try:
            with self.lock:
                self.serial_conn.write(b'\x00')
                self.serial_conn.flush()
            time.sleep(0.08)
            with self.lock:
                waiting = self.serial_conn.in_waiting
                if waiting:
                    self.serial_conn.read(waiting)
        except Exception as e:
            print(f"清理控制口启动数据失败: {e}")

    def close_serial(self):
        """
        关闭控制串口和音频串口
        Close control and audio serial ports
        """
        if self.single_port_mode:
            if self.serial_conn and self.serial_conn.is_open:
                self.serial_conn.close()
                print("串口已关闭")
            self.serial_conn = None
            self.raw_audio_serial_conn = None
            return

        if self.raw_audio_serial_conn and self.raw_audio_serial_conn.is_open:
            self.raw_audio_serial_conn.close()
            print("原始音频串口已关闭")
            self.raw_audio_serial_conn = None

        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            print("控制串口已关闭")
            self.serial_conn = None

    # =============================
    # 校验与编码 / Checksum and Encoding
    # =============================
    def calculate_checksum(self, data: bytes) -> int:
        """
        计算校验码
        Calculate checksum
        """
        checksum = sum(data) & 0xFF
        return ((~checksum) + 1) & 0xFF

    def encode_message(self, msg_type: int, payload: bytes, custom_msg_id: Optional[int] = None) -> bytes:
        """
        编码消息
        Encode message
        """
        payload_len = len(payload)
        total_size = self.HEADER_SIZE + payload_len + 1
        message = bytearray(total_size)
        offset = 0

        message[offset] = self.SYNC_HEADER
        offset += 1
        message[offset] = self.USER_ID
        offset += 1
        message[offset] = msg_type
        offset += 1
        message[offset:offset + 2] = struct.pack('<H', payload_len)
        offset += 2
        msg_id = custom_msg_id if custom_msg_id is not None else self.message_id
        message[offset:offset + 2] = struct.pack('<H', msg_id)
        offset += 2
        message[offset:offset + payload_len] = payload
        offset += payload_len
        message[offset] = self.calculate_checksum(message[:offset])

        if custom_msg_id is None:
            self.message_id = (self.message_id + 1) % 65536
        return bytes(message)

    # =============================
    # 握手处理 / Handshake Handling
    # =============================
    def send_handshake_ack(self, handshake_msg_id: int, quiet: bool = False) -> bool:
        """
        发送确认帧。设备在没收到确认时会重发，声源角度事件可能因此被丢掉。
        Send the confirm frame. The device resends when it is not confirmed,
        and a direction event can be dropped after those retries.
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送握手确认")
            return False
        try:
            handshake_ack_data = bytes([0xA5, 0x00, 0x00, 0x00])
            message = self.encode_message(
                self.HANDSHAKE_ACK_TYPE, handshake_ack_data, handshake_msg_id)
            with self.lock:
                self.serial_conn.write(message)
            if not quiet:
                print(f"握手确认消息已发送 (ID: {handshake_msg_id})")
            return True
        except Exception as e:
            print(f"发送握手确认失败: {e}")
            return False

    # =============================
    # 消息解析与验证 / Message Parsing and Validation
    # =============================
    def parse_message_header(self, data: bytes) -> Optional[dict]:
        """
        解析消息头
        Parse message header
        """
        if len(data) < self.HEADER_SIZE:
            return None
        try:
            return {
                'sync_header': data[0],
                'user_id': data[1],
                'msg_type': data[2],
                'msg_length': struct.unpack('<H', data[3:5])[0],
                'msg_id': struct.unpack('<H', data[5:7])[0]
            }
        except struct.error:
            return None

    def validate_message(self, data: bytes) -> Tuple[bool, Optional[dict], Optional[bytes]]:
        """
        验证消息格式与校验码
        Validate message format and checksum
        """
        if len(data) < self.HEADER_SIZE + 1:
            return False, None, None
        header_info = self.parse_message_header(data)
        if not header_info:
            return False, None, None

        if header_info['sync_header'] != self.SYNC_HEADER:
            print(f"无效同步头: 0x{header_info['sync_header']:02X}")
            return False, None, None
        if header_info['user_id'] != self.USER_ID:
            print(f"无效用户ID: 0x{header_info['user_id']:02X}")
            return False, None, None

        expected_total_length = self.HEADER_SIZE + \
            header_info['msg_length'] + 1
        if len(data) < expected_total_length:
            return False, None, None

        message_data = data[self.HEADER_SIZE:self.HEADER_SIZE +
                            header_info['msg_length']]
        received_checksum = data[self.HEADER_SIZE + header_info['msg_length']]
        expected_checksum = self.calculate_checksum(
            data[:self.HEADER_SIZE + header_info['msg_length']])

        if received_checksum != expected_checksum:
            print(
                f"校验码错误: 期望0x{expected_checksum:02X} 实际0x{received_checksum:02X}")
            return False, None, None

        return True, header_info, message_data

    # =============================
    # 输出与读取循环 / Output and Read Loop
    # =============================
    def get_message_type_name(self, msg_type: int) -> str:
        """
        获取消息类型名
        Get message type name
        """
        mapping = {
            self.HANDSHAKE_MSG_TYPE: "握手消息",
            self.WAKEUP_MSG_TYPE: "设备消息",
            self.MANUAL_WAKEUP_TYPE: "手动唤醒",
            self.AUDIO_DATA_TYPE: "音频数据",
            self.HANDSHAKE_ACK_TYPE: "握手确认"
        }
        return mapping.get(msg_type, f"未知类型(0x{msg_type:02X})")

    def _decode_json_payload(self, message_data: bytes):
        """
        把一帧载荷解码成 JSON。AIUI 的 0x04 载荷有时是 gzip。
        Decode one payload as JSON. AIUI 0x04 payloads are sometimes gzip.
        """
        data = message_data
        if len(data) >= 2 and data[0] == 0x1F and data[1] == 0x8B:
            try:
                data = gzip.decompress(data)
            except Exception:
                return None
        try:
            text = data.decode('utf-8').strip('\x00 \r\n\t')
        except UnicodeDecodeError:
            return None
        if not text or text[0] not in '{[':
            return None
        try:
            return json.loads(text)
        except json.JSONDecodeError:
            return None

    def _extract_direction(self, obj) -> dict:
        """
        从任意嵌套 JSON 里取出声源角度、波束和唤醒词。
        Pull angle, beam and keyword out of any nested JSON shape.
        """
        found = {'angle': None, 'beam': None, 'keyword': None, 'score': None}
        angle_keys = ('angle', 'doa', 'doa_angle', 'azimuth')
        beam_keys = ('beam', 'physical')
        keyword_keys = ('keyword', 'wakeup_word', 'wake_word')

        def consider(key, value):
            if isinstance(value, str):
                stripped = value.strip()
                if stripped.lstrip('-').isdigit():
                    value = int(stripped)
                elif stripped.startswith('{') or stripped.startswith('['):
                    try:
                        parsed = json.loads(stripped)
                    except json.JSONDecodeError:
                        parsed = None
                    if parsed is not None:
                        walk(parsed)
                        return
            if key in angle_keys and found['angle'] is None and isinstance(value, (int, float)):
                found['angle'] = value
            elif key in beam_keys and found['beam'] is None and isinstance(value, (int, float)):
                found['beam'] = value
            elif key in keyword_keys and found['keyword'] is None and isinstance(value, str):
                found['keyword'] = value
            elif key == 'score' and found['score'] is None and isinstance(value, (int, float)):
                found['score'] = value

        def walk(node, depth=0):
            if depth > 8 or node is None:
                return
            if isinstance(node, dict):
                for key, value in node.items():
                    consider(str(key).lower(), value)
                for value in node.values():
                    if isinstance(value, (dict, list)):
                        walk(value, depth + 1)
            elif isinstance(node, list):
                for item in node:
                    walk(item, depth + 1)

        walk(obj)
        return found

    def report_direction(self, message_data: bytes, banner: str = "检测到声源方向") -> bool:
        """
        从帧载荷里解析并打印 DOA。解析到角度或唤醒词时返回 True。
        Parse and print DOA from a payload. True when an angle or keyword is found.
        """
        msg_json = self._decode_json_payload(message_data)
        if msg_json is None:
            return False
        info = self._extract_direction(msg_json)
        if info['angle'] is None and info['beam'] is None and info['keyword'] is None:
            return False

        print("\n" + "=" * 50)
        print(banner)
        print("=" * 50)
        if info['angle'] is not None:
            print(f"声源角度: {info['angle']}°")
        if info['beam'] is not None:
            print(f"波束索引: {info['beam']}")
        if info['keyword'] is not None:
            print(f"唤醒词: {info['keyword']}")
        if info['score'] is not None:
            print(f"唤醒得分: {info['score']}")
        print("=" * 50 + "\n")
        return True

    def handle_wakeup_message(self, message_data: bytes):
        """
        处理设备唤醒 / DOA 消息
        Handle a device wakeup or DOA message
        """
        try:
            if self.report_direction(message_data, "检测到唤醒事件!"):
                return
            msg_json = self._decode_json_payload(message_data)
            if msg_json is None:
                print(f"唤醒消息解析失败，原始数据: {message_data[:80]!r}")
                return
            print("\n" + "=" * 50)
            print("检测到唤醒事件!")
            print("  原始数据:")
            print(json.dumps(msg_json, indent=4, ensure_ascii=False))
            print("=" * 50 + "\n")
        except Exception as e:
            print(f"唤醒消息处理异常: {e}")

    def _feed_control_text(self, data: bytes):
        """
        保留控制口上不在 0xA5 帧里的文本。ListenGo 会把日志和 DOA 直接打成一行。
        Keep unframed text from the control port. ListenGo prints logs and DOA as lines.
        """
        if not data:
            return
        self._control_text += data
        while True:
            split_at = None
            for index, byte in enumerate(self._control_text):
                if byte in (10, 13):
                    split_at = index
                    break
            if split_at is None:
                break
            line = self._control_text[:split_at]
            self._control_text = self._control_text[split_at + 1:]
            if self._control_text.startswith(b'\n'):
                self._control_text = self._control_text[1:]
            text = line.decode('utf-8', errors='replace').strip()
            if not text:
                continue
            if self.report_direction(text.encode('utf-8'), "检测到声源方向"):
                continue
            match = re.search(
                r'(?i)\b(?:doa[ _]?angle|azimuth|angle|doa)\b\s*[:=]\s*(-?\d+(?:\.\d+)?)',
                text)
            if match:
                print("\n" + "=" * 50)
                print("检测到声源方向")
                print("=" * 50)
                print(f"声源角度: {match.group(1)}°")
                print("=" * 50 + "\n")
                continue
            print(f"[控制口] {text}")
        if len(self._control_text) > 4096:
            self._control_text = self._control_text[-1024:]

    def init_pcm_file(self):
        """
        初始化PCM文件（程序启动时清空）
        Initialize PCM file (clear on program start)
        """
        if not self.pcm_file:
            return
        try:
            with open(self.pcm_file, 'wb') as f:
                pass  # 创建/清空文件 / Create/clear file
            print(f"PCM文件已初始化: {self.pcm_file}")
        except Exception as e:
            print(f"初始化PCM文件失败: {e}")

    def append_pcm_data(self, pcm_data: bytes):
        """
        追加PCM数据到文件
        Append PCM data to file
        """
        if not self.pcm_file or not pcm_data:
            return

        try:
            with self.pcm_lock:
                with open(self.pcm_file, 'ab') as f:
                    f.write(pcm_data)
        except Exception as e:
            print(f"保存音频数据失败: {e}")

    def handle_audio_data(self, message_data: bytes):
        """
        处理音频数据，追加到PCM文件
        Process audio data and append to PCM file
        
        硬件发送的数据格式：每16字节为一帧
        Hardware data format: each frame is 16 bytes
        - 前12字节：6个麦克风的音频数据（每个麦克风2字节，16-bit）
        - First 12 bytes: audio data from 6 microphones (2 bytes per mic, 16-bit)
        - 后4字节：帧控制信息（需要去除）
        - Last 4 bytes: frame control info (to be removed)
        
        保存时只提取纯音频数据（前12字节），播放参数：16000Hz, 6声道, 16-bit
        Only extract pure audio data (first 12 bytes) when saving, playback params: 16000Hz, 6 channels, 16-bit
        """
        try:
            frame_size = 16
            usable = len(message_data) // frame_size * frame_size
            if usable == 0:
                return
            if np is None:
                pcm_data = bytearray()
                for i in range(0, usable, frame_size):
                    pcm_data.extend(message_data[i:i + 12])
                self.append_pcm_data(bytes(pcm_data))
                return

            frames = np.frombuffer(message_data[:usable], dtype='<i2').reshape(-1, 8)
            six = np.ascontiguousarray(frames[:, :6])
            self.append_pcm_data(six.tobytes())
            self._audio_samples += six.shape[0]
            self._audio_peak = max(self._audio_peak, int(np.max(np.abs(six))))
            self._update_doa(six.astype(np.float32))
            self._maybe_report_silence()
        except Exception as e:
            print(f"保存音频数据失败: {e}")

    def _estimate_doa(self, channels) -> int:
        """
        用六路麦克风的到达时间差估计方位角，不依赖唤醒词。
        Estimate azimuth from the six microphones. No wake word involved.
        channels: shape (6, n)
        """
        speed = 343.0
        nfft = 512
        specs = [np.fft.rfft(channels[i, -nfft:], n=nfft) for i in range(6)]
        freqs = np.fft.rfftfreq(nfft, 1.0 / self.doa_sample_rate)
        band = (freqs >= 300) & (freqs <= 4000)
        mic_angles = np.deg2rad(np.arange(6) * 60.0)
        best_angle = 0
        best_power = -1.0
        for degree in range(0, 360, 5):
            theta = np.deg2rad(degree)
            combined = None
            for index in range(6):
                delay = self.doa_radius_m * np.cos(theta - mic_angles[index]) / speed
                steered = specs[index] * np.exp(2j * np.pi * freqs * delay)
                steered = steered / (np.abs(steered) + 1e-9)
                combined = steered if combined is None else combined + steered
            power = float(np.sum(np.abs(combined[band]) ** 2))
            if power > best_power:
                best_power = power
                best_angle = degree
        return best_angle

    def _update_doa(self, mics):
        """
        mics: shape (frames, 6). Print an angle when someone is actually talking.
        """
        if self._doa_pending is None or self._doa_pending.size == 0:
            self._doa_pending = mics
        else:
            self._doa_pending = np.concatenate((self._doa_pending, mics), axis=0)

        need = 1024
        hop = 800
        while self._doa_pending.shape[0] >= need:
            block = self._doa_pending[:need]
            self._doa_pending = self._doa_pending[hop:]
            rms = float(np.sqrt(np.mean(block * block)))
            if rms < 80:
                continue
            angle = self._estimate_doa(block.T)
            now = time.time()
            if self.on_doa is not None:
                self.on_doa(angle, rms, now)
            if self._last_doa_angle is not None:
                delta = abs((angle - self._last_doa_angle + 180) % 360 - 180)
            else:
                delta = 360
            if delta < 10 and now - self._last_doa_print < 0.5:
                continue
            self._last_doa_angle = angle
            self._last_doa_print = now
            print(f"声源角度: {angle}°", flush=True)

    def _service_audio_enable(self):
        """
        握手之后再打开原始音频。没等到握手时，过一秒再发。
        Enable the raw stream after the handshake. If none arrives, send anyway.
        """
        if not self._want_original_audio or self._audio_samples or self._enable_attempts >= 3:
            return
        if self._enable_attempts == 0:
            if not self._handshake_seen and time.time() - self._started_at < 1.0:
                return
        elif time.time() - self._record_started < 1.5:
            return
        else:
            print("原始音频还没有数据，重新发送开启命令。", flush=True)
        self.send_get_original_audio()

    def _maybe_report_silence(self):
        """
        采样值一直是 0 时不要假装算出了角度。
        Do not invent an angle while every sample is zero.
        """
        if self._silence_reported or not self.is_recording or not self._record_started:
            return
        if self._enable_attempts < 3 and self._audio_samples == 0:
            return
        if time.time() - self._record_started < 1.5:
            return
        self._silence_reported = True
        if self._audio_samples == 0:
            print(
                "原始音频口没有数据，算不出声源角度。",
                flush=True)
            return
        if self._audio_peak <= 2:
            print(
                "麦克风采样几乎全是 0，没有声音可定位。"
                "请靠近阵列说话；若仍然没有角度，阵列没有把麦克风信号送出来。",
                flush=True)

    def _read_available_bytes(self, serial_conn, read_lock=None) -> bytes:
        """
        读取串口当前可用字节
        Read currently available bytes from a serial connection
        """
        if read_lock:
            with read_lock:
                bytes_waiting = serial_conn.in_waiting
                if bytes_waiting > 0:
                    return serial_conn.read(bytes_waiting)
                return b''

        bytes_waiting = serial_conn.in_waiting
        if bytes_waiting > 0:
            return serial_conn.read(bytes_waiting)
        return b''

    def _consume_protocol_buffer(self, buffer: bytes, message_handler,
                                 max_payload: int = 8192,
                                 text_handler=None) -> bytes:
        """
        消费缓冲区中的完整协议消息。
        同步头必须是 A5 01。单独的 0xA5 会在中文 UTF-8（例如“好”= E5 A5 BD）里出现，
        不能拿它当帧头，否则声源角度那一行会被拆掉。
        Consume complete framed messages. Sync is A5 01, not a lone 0xA5:
        that byte occurs inside UTF-8 text such as 好 (E5 A5 BD).
        """
        sync = bytes([self.SYNC_HEADER, self.USER_ID])
        while True:
            sync_pos = buffer.find(sync)
            if sync_pos == -1:
                if buffer.endswith(bytes([self.SYNC_HEADER])):
                    if text_handler and len(buffer) > 1:
                        text_handler(buffer[:-1])
                    return buffer[-1:]
                if text_handler and buffer:
                    text_handler(buffer)
                return b''
            if sync_pos > 0 and text_handler:
                text_handler(buffer[:sync_pos])
            buffer = buffer[sync_pos:]

            if len(buffer) < self.HEADER_SIZE:
                return buffer

            header_info = self.parse_message_header(buffer)
            if not header_info or header_info['msg_length'] > max_payload:
                buffer = buffer[1:]
                continue

            total_len = self.HEADER_SIZE + header_info['msg_length'] + 1
            if len(buffer) < total_len:
                return buffer

            message = buffer[:total_len]
            buffer = buffer[total_len:]

            valid, header_info, msg_data = self.validate_message(message)
            if valid:
                message_handler(header_info, msg_data)
            else:
                print("无效消息，已跳过。")

    def _read_protocol_stream(self, serial_conn, message_handler, read_lock=None,
                              max_payload: int = 8192, text_handler=None):
        """
        持续读取并解析串口协议流
        Continuously read and parse framed serial messages
        """
        buffer = b''
        while self.running:
            chunk = self._read_available_bytes(serial_conn, read_lock)
            if chunk:
                buffer = self._consume_protocol_buffer(
                    buffer + chunk, message_handler,
                    max_payload=max_payload, text_handler=text_handler)
            else:
                self._service_audio_enable()
                self._maybe_report_silence()
                time.sleep(0.01)

    def _handle_raw_audio_message(self, header_info: dict, msg_data: bytes):
        """
        处理原始音频串口消息
        Handle messages received from the raw-audio port
        """
        if header_info['msg_type'] == self.AUDIO_DATA_TYPE:
            if self.is_recording:
                self.handle_audio_data(msg_data)
            return
        if header_info['msg_type'] == self.HANDSHAKE_MSG_TYPE:
            print(f"原始音频串口收到握手消息 (ID: {header_info['msg_id']})，忽略。")
            return
        if self.report_direction(msg_data):
            return
        print(
            f"原始音频串口收到非音频消息，类型: {self.get_message_type_name(header_info['msg_type'])}")

    def _handle_control_message(self, header_info: dict, msg_data: bytes):
        """
        处理控制串口消息
        Handle messages received from the control port
        """
        if header_info['msg_type'] == self.AUDIO_DATA_TYPE:
            if self.single_port_mode:
                if self.is_recording:
                    self.handle_audio_data(msg_data)
                return

            if not self.unexpected_audio_on_control_warned:
                print(
                    f"警告: 控制串口收到音频数据帧，当前配置要求原始音频只能来自 {self.raw_audio_port}，已忽略。")
                self.unexpected_audio_on_control_warned = True
            return

        self.print_message_info(header_info, msg_data)

        if header_info['msg_type'] == self.HANDSHAKE_MSG_TYPE:
            print(f"检测到握手消息 -> 自动回复握手确认 (ID: {header_info['msg_id']})")
            self._handshake_seen = True
            self.send_handshake_ack(header_info['msg_id'])
            if self._want_original_audio and self._audio_samples == 0:
                self.send_get_original_audio()
            return

        # 0x04 是 AIUI 事件；ListenGo 的唤醒/DOA 也可能用 0x05 或其它类型带上 JSON。
        # 0x04 is an AIUI event. ListenGo may also carry wakeup/DOA JSON on 0x05 or another type.
        if header_info['msg_type'] == self.WAKEUP_MSG_TYPE:
            self.handle_wakeup_message(msg_data)
        else:
            self.report_direction(msg_data)

        if header_info['msg_type'] != self.HANDSHAKE_ACK_TYPE:
            self.send_handshake_ack(header_info['msg_id'], quiet=True)

    def read_audio_stream(self):
        """
        从独立原始音频串口读取协议消息，并提取音频payload
        Read framed messages from dedicated raw-audio port and extract audio payload
        """
        if not self.raw_audio_serial_conn or not self.raw_audio_serial_conn.is_open:
            print("原始音频串口未打开")
            return

        print(f"开始监听原始音频串口 {self.raw_audio_port} ...")
        try:
            self._read_protocol_stream(
                self.raw_audio_serial_conn,
                self._handle_raw_audio_message,
                read_lock=self.audio_lock,
            )
        except Exception as e:
            print(f"原始音频串口读取错误: {e}")
            self.running = False
        finally:
            print(f"原始音频串口监听结束: {self.raw_audio_port}")

    def send_get_original_audio(self):
        """
        发送开启原始音频消息
        Send enable original audio message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        try:
            if self.raw_audio_serial_conn and self.raw_audio_serial_conn.is_open:
                with self.audio_lock:
                    self.raw_audio_serial_conn.reset_input_buffer()
            reply = {
                "type": "get_original_audio",
                "content": {
                    "audio": 1
                }
            }
            reply_bytes = json.dumps(reply, ensure_ascii=False).encode('utf-8')
            message = self.encode_message(self.MANUAL_WAKEUP_TYPE, reply_bytes)
            with self.lock:
                self.serial_conn.write(message)
                self.serial_conn.flush()
            self._enable_attempts += 1
            self.is_recording = True
            self._record_started = time.time()
            self._audio_samples = 0
            self._audio_peak = 0
            self._silence_reported = False
            if not self._audio_prompt_shown:
                self._audio_prompt_shown = True
                print("正在从六路麦克风估计声源角度，直接说话即可，不需要唤醒词。(按 0 停止)")
            return True
        except Exception as e:
            print(f"发送开启原始音频消息失败: {e}")
            return False

    def send_stop_original_audio(self):
        """
        发送关闭原始音频消息
        Send disable original audio message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        try:
            reply = {
                "type": "get_original_audio",
                "content": {
                    "audio": 0
                }
            }
            reply_bytes = json.dumps(reply, ensure_ascii=False).encode('utf-8')
            message = self.encode_message(self.MANUAL_WAKEUP_TYPE, reply_bytes)
            with self.lock:
                self.serial_conn.write(message)
            self.is_recording = False
            self._record_started = 0.0
            if self.pcm_file:
                print(f"\n录制已停止，音频已保存到: {self.pcm_file}")
            else:
                print("\n原始音频已关闭")
            return True
        except Exception as e:
            print(f"发送关闭原始音频消息失败: {e}")
            return False

    def send_manual_wakeup(self):
        """
        发送手动唤醒消息
        Send manual wakeup message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        try:
            reply = {
                "type": "manual_wakeup",
                "content": {
                    "beam": 0
                }
            }
            reply_bytes = json.dumps(reply, ensure_ascii=False).encode('utf-8')
            message = self.encode_message(self.MANUAL_WAKEUP_TYPE, reply_bytes)
            with self.lock:
                self.serial_conn.write(message)
            print(f"已发送手动唤醒消息 (0x05) len is {len(reply_bytes)}")
            return True
        except Exception as e:
            print(f"发送手动唤醒消息失败: {e}")
            return False

    def send_wakeup_keywords(self):
        """
        发送唤醒关键词消息
        Send wakeup keyword message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        try:
            # 注意：支持任意中文唤醒词，仅支持1个自定义词（设置新词覆盖旧词）
            # Note: Supports any Chinese wakeup word, only 1 custom word supported (new word overwrites old)
            # 阈值范围：500-1500（字符串格式），越高越严格
            # Threshold range: 500-1500 (string format), higher = stricter
            # 警告：threshold 必须是字符串，否则硬件会卡死！
            # WARNING: threshold MUST be a string, otherwise hardware will freeze!
            # 设置后需重新上电才生效，掉电保留
            # Power cycle required after setting, retained after power off
            wakeup_keywords_msg = {
                "type": "wakeup_keywords",
                "content": {
                    "keyword": "你好小亚",
                    "threshold": "700"  # 必须是字符串！ / Must be string!
                }
            }
            wakeup_keywords_bytes = json.dumps(
                wakeup_keywords_msg, ensure_ascii=False).encode('utf-8')
            wakeup_keywords_message = self.encode_message(
                self.MANUAL_WAKEUP_TYPE, wakeup_keywords_bytes)
            with self.lock:
                self.serial_conn.write(wakeup_keywords_message)
            print(f"已发送唤醒关键词消息: keyword={wakeup_keywords_msg['content']['keyword']}, threshold={wakeup_keywords_msg['content']['threshold']}")
            return True
        except Exception as e:
            print(f"发送唤醒关键词消息失败: {e}")
            return False

    def send_get_version(self):
        """
        发送获取版本消息
        Send get version message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        try:
            version_msg = {
                "type": "version",
            }
            version_bytes = json.dumps(version_msg, ensure_ascii=False).encode('utf-8')
            version_message = self.encode_message(self.MANUAL_WAKEUP_TYPE, version_bytes)
            with self.lock:
                self.serial_conn.write(version_message)
            print(f"已发送获取版本消息")
            return True
        except Exception as e:
            print(f"发送获取版本消息失败: {e}")
            return False

    def send_set_beam(self, beam: int = 0):
        """
        发送设置波束消息
        Send set beam message
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开，无法发送消息")
            return False
        if beam < 0 or beam > 5:
            print(f"波束值无效: {beam}，有效范围是 0-5")
            return False
        try:
            # 波束范围：0-5，对应六个方向
            # Beam range: 0-5, corresponding to six directions
            beam_msg = {
                "type": "manual_wakeup",
                "content": {
                    "beam": beam
                }
            }
            beam_bytes = json.dumps(beam_msg, ensure_ascii=False).encode('utf-8')
            beam_message = self.encode_message(self.MANUAL_WAKEUP_TYPE, beam_bytes)
            with self.lock:
                self.serial_conn.write(beam_message)
            print(f"已发送设置波束消息: beam={beam}")
            return True
        except Exception as e:
            print(f"发送设置波束消息失败: {e}")
            return False

    def handle_keyboard_input(self):
        """
        处理键盘输入（在独立线程中运行）
        Handle keyboard input (runs in separate thread)
        """
        print("\n键盘控制说明:")
        print("  0 - 【关闭】原始音频输出")
        print("  1 - 【开启】原始音频输出")
        print("  2 - 手动唤醒（触发唤醒事件）")
        print("  声源角度来自六路麦克风，不需要唤醒词")
        print("  3 - 设置唤醒关键词")
        print("  4 - 获取固件版本")
        print("  5 - 设置波束方向")
        print("  q - 退出程序")
        print("=" * 50)

        waiting_for_beam = False  # 是否正在等待波束输入 / Whether waiting for beam input
        input_buffer = ""  # Windows 下的输入缓冲 / Input buffer for Windows

        # 检测操作系统 / Detect operating system
        is_windows = sys.platform == 'win32'
        
        if is_windows:
            import msvcrt

        try:
            while self.running:
                try:
                    key = None
                    
                    if is_windows:
                        # Windows: 使用 msvcrt 检测键盘输入
                        # Windows: Use msvcrt to detect keyboard input
                        if msvcrt.kbhit():
                            char = msvcrt.getwch()
                            if char == '\r':  # 回车键 / Enter key
                                key = input_buffer.strip()
                                input_buffer = ""
                            elif char == '\x03':  # Ctrl+C
                                raise KeyboardInterrupt
                            else:
                                input_buffer += char
                                print(char, end='', flush=True)
                        else:
                            time.sleep(0.05)
                            continue
                    else:
                        # Linux: 使用 select
                        # Linux: Use select
                        ready, _, _ = select.select([sys.stdin], [], [], 0.1)
                        if ready:
                            key = sys.stdin.readline().strip()
                        else:
                            continue
                    
                    if not key:
                        continue
                    
                    print()  # Windows 下需要换行 / Need newline on Windows

                    # 如果正在等待波束输入 / If waiting for beam input
                    if waiting_for_beam:
                        if key.isdigit() and 0 <= int(key) <= 5:
                            self.send_set_beam(int(key))
                        else:
                            print(f"无效的波束值: {key}，请输入 0-5")
                        waiting_for_beam = False
                        continue

                    if key == 'q' or key == 'Q':
                        print("\n正在退出...")
                        self.running = False
                        break
                    elif key == '0':
                        self.send_stop_original_audio()
                    elif key == '1':
                        self.send_get_original_audio()
                    elif key == '2':
                        self.send_manual_wakeup()
                    elif key == '3':
                        self.send_wakeup_keywords()
                    elif key == '4':
                        self.send_get_version()
                    elif key == '5':
                        print("请输入波束值 (0-5): ", end='', flush=True)
                        waiting_for_beam = True
                    else:
                        print(f"未知按键: {key}，请按 0/1/2/3/4/5/q")
                except (OSError, ValueError) as e:
                    time.sleep(0.1)
                    continue
        except Exception as e:
            print(f"键盘输入处理异常: {e}")
            self.running = False

    def print_message_info(self, header_info: dict, message_data: bytes):
        """
        打印消息内容
        Print message content
        """
        self.message_count += 1
        print(f"\n--- 消息 #{self.message_count} ---")
        print(f"类型: {self.get_message_type_name(header_info['msg_type'])}")
        print(f"ID: {header_info['msg_id']}")
        print(f"长度: {header_info['msg_length']} 字节")

        if message_data:
            if message_data[:2] == b'\x1f\x8b':
                print(f"数据: gzip {len(message_data)} 字节")
            else:
                try:
                    text_data = message_data.decode('utf-8')
                    if text_data.isprintable() or any(c.isprintable() for c in text_data):
                        print(f"数据(文本): {text_data}")
                except UnicodeDecodeError:
                    pass

    def read_messages(self):
        """
        持续读取消息
        Continuously read messages
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            print("串口未打开")
            return

        # 程序启动时清空PCM文件 / Clear PCM file on program start
        self.init_pcm_file()

        # 启动键盘输入线程 / Start keyboard input thread
        keyboard_thread = threading.Thread(
            target=self.handle_keyboard_input, daemon=True)
        keyboard_thread.start()

        audio_thread = None
        if not self.single_port_mode:
            audio_thread = threading.Thread(
                target=self.read_audio_stream, daemon=True)
            audio_thread.start()

        mode_desc = "单串口" if self.single_port_mode else "控制串口"
        print(f"开始监听{mode_desc} {self.port} ... (按 'q' 退出)")
        self._started_at = time.time()
        if np is None:
            print("未安装 numpy，无法在没有唤醒词的情况下估计声源角度。")
        else:
            self._want_original_audio = True

        try:
            self._read_protocol_stream(
                self.serial_conn,
                self._handle_control_message,
                max_payload=4096,
                text_handler=self._feed_control_text,
            )
        except KeyboardInterrupt:
            print(f"\n收到中断信号，正在退出...")
            self.running = False
        except Exception as e:
            print(f"读取错误: {e}")
            self.running = False
        finally:
            self.running = False
            if audio_thread and audio_thread.is_alive():
                audio_thread.join(timeout=1.0)
            print(f"\n退出，共读取 {self.message_count} 条消息。")


def main():
    parser = argparse.ArgumentParser(description='双串口消息读取与原始PCM录制工具')
    parser.add_argument('-p', '--port', '--control-port', dest='control_port',
                        default=DEFAULT_CONTROL_PORT,
                        help=f'控制串口设备路径 (默认: {DEFAULT_CONTROL_PORT})')
    parser.add_argument('--raw-audio-port', default=DEFAULT_AUDIO_PORT,
                        help=f'原始PCM输出串口设备路径 (默认: {DEFAULT_AUDIO_PORT})')
    parser.add_argument('-b', '--baudrate', type=int,
                        default=115200, help='波特率 (默认: 115200)')
    parser.add_argument('-o', '--output', default='audio.pcm',
                        help='PCM音频输出文件路径 (默认: audio.pcm)')
    args = parser.parse_args()

    reader = SerialMessageReader(
        args.control_port, args.raw_audio_port, args.baudrate, args.output)
    try:
        if not reader.open_serial():
            sys.exit(1)
        reader.read_messages()
    finally:
        reader.close_serial()


if __name__ == '__main__':
    main()

