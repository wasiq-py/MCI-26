r"""
cdp.py - a very small Chrome DevTools Protocol client (standard library only), for the page tests and the screenshots.

    with Browser(chrome_path) as b:
        b.open("http://127.0.0.1:8765/#tab=T3", width=1300, height=1000)
        time.sleep(3)
        b.screenshot("T3.png")

Why not "chrome --screenshot": that exits right after the page loaded, but this page needs a few seconds of live data.
"""
import base64
import json
import os
import socket
import struct
import subprocess
import tempfile
import time
import urllib.request


class WebSocket:
    """Minimal client side websocket (text frames only)."""

    def __init__(self, url):
        host, rest = url[len("ws://"):].split("/", 1)
        ip, port = host.split(":")
        self.sock = socket.create_connection((ip, int(port)), timeout=20)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall(("GET /%s HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (rest, host, key)).encode())
        reply = b""
        while b"\r\n\r\n" not in reply:
            reply += self.sock.recv(1)
        if b" 101 " not in reply.split(b"\r\n")[0]:
            raise IOError("websocket refused: %r" % reply[:80])

    def send(self, text):
        data = text.encode()
        head = bytes([0x81])
        n = len(data)
        if n < 126:
            head += bytes([0x80 | n])
        elif n < 65536:
            head += bytes([0x80 | 126]) + struct.pack(">H", n)
        else:
            head += bytes([0x80 | 127]) + struct.pack(">Q", n)
        mask = os.urandom(4)
        self.sock.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _read(self, n):
        out = b""
        while len(out) < n:
            chunk = self.sock.recv(n - len(out))
            if not chunk:
                raise IOError("websocket closed")
            out += chunk
        return out

    def recv(self):
        message = b""
        while True:
            b1, b2 = self._read(2)
            n = b2 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            payload = self._read(n)
            if b1 & 0x0F in (1, 0, 2):           # text / continuation / binary
                message += payload
                if b1 & 0x80:
                    return message.decode()


class Browser:
    """Starts a headless Chrome with remote debugging and drives one tab."""

    def __init__(self, chrome, port=9333):
        self.port = port
        self.profile = tempfile.mkdtemp(prefix="cdp_profile_")
        self.proc = subprocess.Popen([chrome, "--headless=new", "--disable-gpu", "--remote-debugging-port=%d" % port,
                                      "--user-data-dir=" + self.profile, "--no-first-run", "about:blank"],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.ws, self.next_id = None, 0
        for _ in range(100):
            try:
                targets = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/json" % port, timeout=2).read())
                page = [t for t in targets if t.get("type") == "page"][0]
                self.ws = WebSocket(page["webSocketDebuggerUrl"])
                break
            except Exception:
                time.sleep(0.2)
        if self.ws is None:
            self.close()
            raise IOError("cannot reach Chrome remote debugging")

    def call(self, method, **params):
        self.next_id += 1
        self.ws.send(json.dumps({"id": self.next_id, "method": method, "params": params}))
        while True:
            message = json.loads(self.ws.recv())
            if message.get("id") == self.next_id:
                if "error" in message:
                    raise IOError("%s: %s" % (method, message["error"]))
                return message.get("result", {})

    def open(self, url, width=1300, height=1000):
        self.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1, mobile=False)
        self.call("Page.navigate", url=url)

    def evaluate(self, expression):
        return self.call("Runtime.evaluate", expression=expression, returnByValue=True).get("result", {}).get("value")

    def screenshot(self, path, full_page=True):
        if full_page:                                # make the window as tall as the page
            height = self.evaluate("document.documentElement.scrollHeight") or 1000
            width = self.evaluate("window.innerWidth") or 1300
            self.call("Emulation.setDeviceMetricsOverride", width=width, height=int(height), deviceScaleFactor=1, mobile=False)
        data = self.call("Page.captureScreenshot", format="png")["data"]
        with open(path, "wb") as f:
            f.write(base64.b64decode(data))

    def close(self):
        try:
            self.proc.kill()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()
