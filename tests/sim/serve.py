"""Run the real console with a local controller process. No serial or device traffic."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import subprocess
import sys
import threading
import time


PAGE = Path("main_controller/web/index.html").read_text(encoding="utf-8")
PAGE = PAGE.replace("<header>", """<header>
<div style="color:#ffd99a;padding-bottom:.4rem">本机仿真 · 雨林湿度固定 65%　
<button onclick="fetch('/reset',{method:'POST'}).then(()=>location.reload())">重置演示</button></div>""")
PAGE = PAGE.replace("poll();\n</script>", """$('climateTab').click();
poll();
</script>""").encode()
LOCK = threading.Lock()


class Controller:
    def __init__(self):
        self.process = subprocess.Popen(
            [sys.argv[1], "--interactive"], text=True,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, start_new_session=True,
        )
        self.last = time.monotonic()

    def close(self):
        self.process.stdin.close()
        self.process.wait()
        self.process.stdout.close()

    def request(self, method, path, key, body):
        now = time.monotonic()
        elapsed = round((now - self.last) * 1000)
        self.last = now
        self.process.stdin.write(f"{elapsed} {method} {path} {key} {body}\n")
        self.process.stdin.flush()
        code, response = self.process.stdout.readline().split(" ", 1)
        return int(code), response.encode()


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, body, mime="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            return self.reply(200, PAGE, "text/html")
        self.dispatch()

    def do_POST(self):
        self.dispatch()

    def dispatch(self):
        if self.path != "/reset" and not re.fullmatch(r"/api/[a-z_/]+(?:\?id=\d+)?", self.path):
            return self.reply(404, b"{}")
        key = self.headers.get("Idempotency-Key", "-")
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,48}", key):
            return self.reply(400, b"{}")
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 <= size <= 4096:
                return self.reply(413, b"{}")
            body = json.dumps(json.loads(self.rfile.read(size) or b"{}"), separators=(",", ":"))
        except ValueError:
            return self.reply(400, b"{}")
        with LOCK:
            if self.path == "/reset" and self.command == "POST":
                self.server.controller.close()
                self.server.controller = Controller()
                return self.reply(200, b"{}")
            response = self.server.controller.request(self.command, self.path, key, body)
        self.reply(*response)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    with ThreadingHTTPServer(("127.0.0.1", int(sys.argv[2])), Handler) as server:
        server.controller = Controller()
        print(f"本机仿真 http://127.0.0.1:{server.server_port}/  将雨林目标调到 75%，保存并应用", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.controller.close()
