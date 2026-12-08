"""devkit HTTP 서버 (표준 라이브러리만 사용)."""

import json
import mimetypes
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

WEB = Path(__file__).resolve().parent / "web"


def make_handler(hub):
    class H(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _json(self, obj, status=HTTPStatus.OK):
            body = json.dumps(obj, ensure_ascii=False, default=str).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _file(self, path, download_name=None):
            data = Path(path).read_bytes()
            ctype = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
            if ctype.startswith("text/") or ctype.endswith("javascript"):
                ctype += "; charset=utf-8"
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            if download_name:
                self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            n = int(self.headers.get("Content-Length", "0"))
            return json.loads(self.rfile.read(n).decode("utf-8")) if n else {}

        def do_GET(self):
            u = urlparse(self.path)
            p, q = u.path, parse_qs(u.query)
            try:
                if p in ("/", "/index.html"):
                    return self._file(WEB / "index.html")
                if p in ("/app.js", "/style.css"):
                    return self._file(WEB / p.lstrip("/"))
                if p == "/api/state":
                    return self._json(hub.state())
                if p == "/api/telemetry":
                    tel = hub.telemetry()
                    tel["checks"] = hub.checks()
                    return self._json(tel)
                if p == "/api/yaml":
                    return self._json({"ok": True, "yaml": hub.yaml()})
                if p == "/api/runs":
                    return self._json({"ok": True, "runs": hub.rec.list_runs(),
                                       "presets": {k: v["label"] for k, v in hub.cfg.get("record_presets", {}).items()}})
                if p == "/api/runs/file":
                    d = hub.rec.run_dir(q.get("id", [""])[0])
                    name = q.get("name", [""])[0]
                    allowed = {"meta.json", "events.jsonl", "telemetry.csv"} | {f.name for f in d.glob("ai_report*.zip")}
                    if name not in allowed:
                        raise ValueError("받을 수 없는 파일")
                    return self._file(d / name, download_name=f"{d.name}_{name}")
            except (ValueError, FileNotFoundError) as e:
                return self._json({"ok": False, "error": str(e)}, HTTPStatus.BAD_REQUEST)
            except Exception as e:
                return self._json({"ok": False, "error": str(e)}, HTTPStatus.INTERNAL_SERVER_ERROR)
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            p = urlparse(self.path).path
            try:
                b = self._body()
                if p == "/api/apply":
                    res = hub.apply(b.get("changes", {}))
                    res["state"] = hub.state()
                    return self._json(res, HTTPStatus.OK if res["ok"] else HTTPStatus.BAD_REQUEST)
                if p == "/api/pending/clear":
                    hub.clear_pending(b.get("ids"))
                    return self._json({"ok": True, "state": hub.state()})
                if p == "/api/presets/save":
                    hub.save_preset(b.get("name", ""), b.get("note", ""))
                    return self._json({"ok": True, "presets": hub.presets.list()})
                if p == "/api/presets/load":
                    res = hub.load_preset(b.get("name", ""))
                    res["state"] = hub.state()
                    return self._json(res, HTTPStatus.OK if res["ok"] else HTTPStatus.BAD_REQUEST)
                if p == "/api/presets/delete":
                    hub.presets.delete(b.get("name", ""))
                    return self._json({"ok": True, "presets": hub.presets.list()})
                if p == "/api/record/start":
                    d = hub.record_start(b.get("label", "run"), b.get("notes", ""), b.get("preset", "light"))
                    return self._json({"ok": True, "dir": d})
                if p == "/api/record/stop":
                    return self._json({"ok": True, "dir": hub.record_stop()})
                if p == "/api/marker":
                    hub.marker(b.get("text", ""), b.get("tag", "note"))
                    return self._json({"ok": True})
                if p == "/api/laps/reset":
                    hub.laps.reset()
                    return self._json({"ok": True})
                if p == "/api/runs/compare":
                    return self._json({"ok": True, "markdown": hub.compare(b.get("ids"))})
                if p == "/api/runs/report":
                    path = hub.make_report(b.get("id", ""))
                    return self._json({"ok": True, "path": path, "runs": hub.rec.list_runs()})
            except (ValueError, FileNotFoundError) as e:
                return self._json({"ok": False, "error": str(e)}, HTTPStatus.BAD_REQUEST)
            except Exception as e:
                return self._json({"ok": False, "error": str(e)}, HTTPStatus.INTERNAL_SERVER_ERROR)
            self.send_error(HTTPStatus.NOT_FOUND)

    return H


def run_server(hub, host, port):
    httpd = ThreadingHTTPServer((host, port), make_handler(hub))
    print(f"[devkit] http://{host}:{port}  (mode={hub.ad.mode})  — 같은 Wi-Fi 의 폰·노트북에서 http://<Jetson IP>:{port}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        hub.close()
