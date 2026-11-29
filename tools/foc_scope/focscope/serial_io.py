# -*- coding: utf-8 -*-
"""串口收发: 后台线程读取 -> Justfloat 解析 -> 队列; 主线程 poll 取走."""
import queue
import threading
import time

from .protocol import JustfloatParser, pack_cmd, CFG_MAGIC, STATUS_MAGIC

try:
    import serial
    from serial.tools import list_ports
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False


class SerialIO:
    def __init__(self, baud=115200):
        self.baud = baud
        self.ser = None
        self.thread = None
        self.q = queue.Queue(maxsize=20000)
        self.cfg_q = queue.Queue()
        self.status_q = queue.Queue()
        self._lock = threading.Lock()
        self._parser = JustfloatParser()
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.frames = 0
        self.dropped = 0
        self.link_lost = False      # 设备断开/复位导致读失败

    # ---------- 端口 ----------
    @staticmethod
    def ports_info():
        """返回端口信息列表, 已按 USB串口 -> 其它 -> 调试器 -> 蓝牙 排序."""
        if not HAVE_SERIAL:
            return []
        out = []
        for p in list_ports.comports():
            desc = (p.description or "").strip()
            hwid = (p.hwid or "").strip()
            s = (desc + " " + hwid).lower()
            if any(k in s for k in ("bluetooth", "bth", "蓝牙")):
                kind = "bt"
            elif any(k in s for k in ("jlink", "j-link", "stlink", "st-link",
                                      "segger", "cmsis", "dap")):
                kind = "debug"
            elif ("usb" in s or "串行" in s) and \
                 ("serial" in s or "串行" in s or "uart" in s or "cdc" in s):
                kind = "usb"
            elif "usb" in s:
                kind = "usb"
            else:
                kind = "other"
            out.append({"device": p.device, "desc": desc or "未知设备",
                        "hwid": hwid, "kind": kind})
        order = {"usb": 0, "other": 1, "debug": 2, "bt": 3}
        out.sort(key=lambda d: (order[d["kind"]], d["device"]))
        return out

    @staticmethod
    def ports():
        return [d["device"] for d in SerialIO.ports_info()]

    # ---------- 打开/关闭 ----------
    def open(self, dev):
        if not HAVE_SERIAL:
            raise RuntimeError("未安装 pyserial: pip install pyserial")
        self.close()
        self.link_lost = False
        last = None
        for _ in range(4):
            try:
                self.ser = serial.Serial(dev, self.baud, timeout=0.05,
                                         write_timeout=0.05)
                break
            except Exception as e:
                last = e
                time.sleep(0.15)
        if self.ser is None:
            raise last if last else RuntimeError("打开串口失败")
        self._parser.reset()
        self.thread = threading.Thread(target=self._reader, args=(self.ser,),
                                       daemon=True)
        self.thread.start()

    def close(self):
        with self._lock:
            port, self.ser = self.ser, None
            if port is not None:
                try:
                    port.close()
                except OSError:
                    pass
        if self.thread:
            self.thread.join(timeout=0.3)
            self.thread = None
        self.poll_config()
        self.poll_status()
        while True:
            try:
                self.q.get_nowait()
            except queue.Empty:
                break

    def is_open(self):
        return self.ser is not None

    # ---------- 发送 ----------
    def send(self, cid, val=None):
        try:
            frame = pack_cmd(cid, val)
        except (TypeError, ValueError, OverflowError):
            return False
        return self.write(frame)

    def write(self, data):
        with self._lock:
            if self.ser is None or self.link_lost:
                return False
            try:
                count = self.ser.write(data)
            except OSError:
                self.link_lost = True
                return False
            self.tx_bytes += count
            if count != len(data):
                self.link_lost = True
                return False
            return True

    # ---------- 接收 ----------
    def _feed(self, data):
        for vals in self._parser.feed(data):
            try:
                self.q.put_nowait(vals)
            except queue.Full:
                self.dropped += 1

    def _ingest(self, buf, data):
        """剥离 ASCII 配置/状态行, 其余内容按 Justfloat 波形解析."""
        buf += data
        magics = (CFG_MAGIC, STATUS_MAGIC)
        while True:
            found = [(buf.find(magic), magic) for magic in magics]
            found = [(idx, magic) for idx, magic in found if idx >= 0]
            if not found:
                hold = 0
                for magic in magics:
                    for k in range(min(len(magic) - 1, len(buf)), 0, -1):
                        if buf[-k:] == magic[:k]:
                            hold = max(hold, k)
                            break
                split = len(buf) - hold
                if split:
                    self._feed(bytes(buf[:split]))
                    del buf[:split]
                break
            idx, magic = min(found, key=lambda item: item[0])
            if idx > 0:
                self._feed(bytes(buf[:idx]))
                del buf[:idx]
            end = buf.find(b"\n")
            if end < 0:
                break
            line = bytes(buf[:end]).decode("ascii", "ignore").strip()
            del buf[:end + 1]
            if line:
                if magic == CFG_MAGIC:
                    self.cfg_q.put(line)
                else:
                    self.status_q.put(line)

    def _reader(self, port):
        buf = bytearray()
        while self.ser is port and not self.link_lost:
            try:
                data = port.read(4096)
            except OSError:
                with self._lock:
                    if self.ser is port:
                        self.link_lost = True
                break
            with self._lock:
                if self.ser is not port or self.link_lost:
                    break
                if data:
                    self.rx_bytes += len(data)
                    self._ingest(buf, data)

    def poll_config(self):
        out = []
        while True:
            try:
                out.append(self.cfg_q.get_nowait())
            except queue.Empty:
                break
        return out

    def poll_status(self):
        out = []
        while True:
            try:
                out.append(self.status_q.get_nowait())
            except queue.Empty:
                break
        return out

    def poll(self, maxn=20000):
        out = []
        while len(out) < maxn:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                break
        self.frames += len(out)
        return out

    def stats(self):
        return {
            "rx": self.rx_bytes,
            "tx": self.tx_bytes,
            "frames": self.frames,
            "dropped": self.dropped,
        }
