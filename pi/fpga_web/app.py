"""Basys 3 remote programmer: a plain Flask page around openFPGALoader, meant to run on the
Raspberry Pi the board is plugged into.

    python3 app.py                         # http://<pi>:8080
    FPGA_WEB_PASSWORD=... python3 app.py   # ask for a password before any board action

Upload a .bit or .bin from Vivado and either
  - load it into the FPGA (SRAM): quick test, gone after a power cycle, or
  - write it to the SPI flash: permanent, the board boots it on power-up (verified after writing).
Also: detect the board, reboot it from flash, download a backup of the whole flash, and a history of
every upload with its SHA-256. Only one board operation runs at a time.

Every upload carries the SHA-256 the sender computed (the browser fills it in, or paste the one
from `sha256sum Main.bin`); the Pi hashes what it received and refuses to program on a mismatch.

Scripted upload (needs FPGA_WEB_TOKEN):
    curl -H "Authorization: Bearer $TOKEN" -F bitfile=@Main.bin -F sha256=$(sha256sum Main.bin | cut -c1-64) \
         -F mode=flash https://radar.salihaydogdu.com.tr/api/program

Environment: FPGA_WEB_PORT (8080), FPGA_WEB_HOST (0.0.0.0; 127.0.0.1 behind a tunnel),
FPGA_WEB_DIR (uploads/backups, default ./data), FPGA_WEB_BOARD (basys3), FPGA_WEB_OFL (openFPGALoader),
FPGA_WEB_PASSWORD (empty = no login), FPGA_WEB_TOKEN (API token, empty = API off),
FPGA_WEB_PROXY=1 (behind nginx: trust X-Forwarded-*, secure cookies).
"""
import datetime
import hashlib
import html
import json
import os
import re
import hmac
import subprocess
import threading
import time
from pathlib import Path

from flask import Flask, Response, jsonify, redirect, request, send_file, session, url_for

PORT = int(os.environ.get("FPGA_WEB_PORT", "8080"))
DATA = Path(os.environ.get("FPGA_WEB_DIR", Path(__file__).resolve().parent / "data"))
BOARD = os.environ.get("FPGA_WEB_BOARD", "basys3")
OFL = os.environ.get("FPGA_WEB_OFL", "openFPGALoader")
PASSWORD = os.environ.get("FPGA_WEB_PASSWORD", "")
TOKEN = os.environ.get("FPGA_WEB_TOKEN", "")
HOST = os.environ.get("FPGA_WEB_HOST", "0.0.0.0")
BEHIND_PROXY = os.environ.get("FPGA_WEB_PROXY") == "1"
FLASH_BYTES = 4 * 1024 * 1024           # Basys 3: 32 Mbit SPI flash
MAX_UPLOAD = 16 * 1024 * 1024

UPLOADS = DATA / "uploads"
BACKUPS = DATA / "backups"
HISTORY = DATA / "history.jsonl"
for d in (UPLOADS, BACKUPS):
    d.mkdir(parents=True, exist_ok=True)

app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = MAX_UPLOAD
app.secret_key = os.environ.get("FPGA_WEB_SECRET") or os.urandom(24)
if BEHIND_PROXY:
    from werkzeug.middleware.proxy_fix import ProxyFix
    app.wsgi_app = ProxyFix(app.wsgi_app, x_for=1, x_proto=1, x_host=1)
    app.config.update(SESSION_COOKIE_SECURE=True, SESSION_COOKIE_HTTPONLY=True, SESSION_COOKIE_SAMESITE="Lax")
board_lock = threading.Lock()
last_result = {}                         # shown once on the next page load


def now():
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def run_ofl(args, timeout=300):
    """Run openFPGALoader; returns (ok, combined output). Only one at a time."""
    if not board_lock.acquire(blocking=False):
        return False, "Another board operation is still running. Try again in a moment."
    try:
        cmd = [OFL, "-b", BOARD] + args
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        out = (p.stdout + p.stderr).replace("\r", "\n")
        lines = [l for l in out.splitlines() if l.strip()]
        # progress bars print one line per percent; keep the last one of each run
        kept = [l for i, l in enumerate(lines)
                if not (("[" in l and "%" in l) and i + 1 < len(lines) and "%" in lines[i + 1])]
        return p.returncode == 0, "$ " + " ".join(cmd) + "\n" + "\n".join(kept)
    except FileNotFoundError:
        return False, f"{OFL} not found. Install it (sudo apt install openfpgaloader) or set FPGA_WEB_OFL."
    except subprocess.TimeoutExpired:
        return False, f"openFPGALoader did not finish within {timeout} s."
    finally:
        board_lock.release()


def log_history(entry):
    with open(HISTORY, "a") as f:
        f.write(json.dumps(entry) + "\n")


def read_history(n=20):
    if not HISTORY.exists():
        return []
    rows = [json.loads(l) for l in HISTORY.read_text().splitlines() if l.strip()]
    return rows[-n:][::-1]


@app.before_request
def require_login():
    if request.endpoint == "api_program":
        return None                                   # token checked in the endpoint
    if PASSWORD and not session.get("ok") and request.endpoint not in ("login", "static"):
        return redirect(url_for("login"))


@app.route("/login", methods=["GET", "POST"])
def login():
    msg = ""
    if request.method == "POST":
        if hmac.compare_digest(request.form.get("password", ""), PASSWORD):
            session["ok"] = True
            return redirect(url_for("index"))
        time.sleep(2)                                  # slow down guessing
        msg = "<p class=bad>Wrong password.</p>"
    return page("Login", f"""{msg}<form method=post><input type=password name=password autofocus>
                <button>Log in</button></form>""")


def page(title, body):
    return f"""<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width, initial-scale=1"><title>{title}</title>
<style>
 body {{ font-family: sans-serif; max-width: 860px; margin: 24px auto; padding: 0 16px; color: #222; }}
 h1 {{ font-size: 1.4em; }} h2 {{ font-size: 1.1em; margin-top: 28px; }}
 fieldset {{ border: 1px solid #ccc; padding: 12px 16px; margin: 12px 0; }}
 pre {{ background: #f4f4f4; padding: 10px; overflow-x: auto; font-size: 0.85em; }}
 table {{ border-collapse: collapse; width: 100%; font-size: 0.9em; }}
 td, th {{ border-bottom: 1px solid #ddd; padding: 4px 6px; text-align: left; }}
 .ok {{ color: #1a7f37; font-weight: bold; }} .bad {{ color: #c62828; font-weight: bold; }}
 button {{ padding: 6px 14px; margin: 4px 4px 4px 0; }} code {{ font-size: 0.9em; }}
</style></head><body>{body}</body></html>"""


@app.route("/")
def index():
    res = ""
    if last_result:
        r = last_result.copy()
        last_result.clear()
        res = (f"<h2>Last action: {html.escape(r['action'])} "
               f"<span class={'ok' if r['ok'] else 'bad'}>{'OK' if r['ok'] else 'FAILED'}</span></h2>"
               f"<pre>{html.escape(r['output'])}</pre>")
    rows = "".join(
        f"<tr><td>{html.escape(h['time'])}</td><td>{html.escape(h['file'])}</td><td>{html.escape(h['mode'])}</td>"
        f"<td><code>{h['sha256'][:12]}</code></td><td>{h.get('size', 0) // 1024} KiB</td>"
        f"<td class={'ok' if h['ok'] else 'bad'}>{'ok' if h['ok'] else 'failed'}</td>"
        f"<td><form method=post action=/program style=margin:0><input type=hidden name=stored value='{html.escape(h['stored'])}'>"
        f"<input type=hidden name=mode value=sram><button title='load this file into the FPGA again'>SRAM</button>"
        f"</form></td></tr>"
        for h in read_history())
    backups = "".join(f"<li><a href=/backups/{p.name}>{p.name}</a> ({p.stat().st_size // 1024} KiB)</li>"
                      for p in sorted(BACKUPS.glob("*.bin"), reverse=True)[:10])
    busy = "<p class=bad>A board operation is running...</p>" if board_lock.locked() else ""
    return page("Basys 3 programmer", f"""
<h1>Basys 3 programmer <small style="font-weight:normal;color:#777">({html.escape(BOARD)}, openFPGALoader)</small></h1>
{busy}{res}
<h2>Program</h2>
<form method=post action=/program enctype=multipart/form-data>
<fieldset>
 <p><input type=file name=bitfile id=bitfile accept=".bit,.bin" required> <small>.bit or .bin from Vivado</small></p>
 <p>SHA-256 of the file <small>(filled in by the browser; or paste the one from <code>sha256sum</code> on the build PC)</small><br>
    <input name=sha256 id=sha256 size=70 required placeholder="64 hex digits (a whole sha256sum line is fine too)"></p>
 <p><label><input type=radio name=mode value=sram checked> <b>Load to FPGA (SRAM)</b>: quick test, lost after power-off</label><br>
    <label><input type=radio name=mode value=flash> <b>Write to flash</b>: permanent, boots on power-up (verified, ~1 min)</label></p>
 <p><input name=note placeholder="note (optional, e.g. 'spectrum tx v1')" size=40></p>
 <button>Upload and program</button>
</fieldset></form>
<script>
document.getElementById("bitfile").addEventListener("change", async e => {{
  const f = e.target.files[0], box = document.getElementById("sha256");
  if (!f || !window.crypto || !crypto.subtle) return;
  const h = await crypto.subtle.digest("SHA-256", await f.arrayBuffer());
  box.value = [...new Uint8Array(h)].map(b => b.toString(16).padStart(2, "0")).join("");
}});
// pasted text may carry spaces, a newline or "  Main.bin": keep only the 64 hex digits
document.getElementById("sha256").addEventListener("input", e => {{
  const m = e.target.value.match(/[0-9a-fA-F]{{64}}/);
  if (m && m[0] !== e.target.value) e.target.value = m[0].toLowerCase();
}});
</script>
<h2>Board</h2>
<form method=post action=/detect style=display:inline><button>Detect board</button></form>
<form method=post action=/reset style=display:inline><button>Reboot from flash</button></form>
<form method=post action=/backup style=display:inline><button>Back up flash (~1 min)</button></form>
<p><small>Before the first flash write, make a backup: it is the way back to the old design
(write the backup .bin to flash).</small></p>
<ul>{backups or "<li>no backups yet</li>"}</ul>
<h2>History</h2>
<table><tr><th>time</th><th>file</th><th>mode</th><th>sha256</th><th>size</th><th>result</th><th></th></tr>
{rows or "<tr><td colspan=7>nothing programmed yet</td></tr>"}</table>
""")


def do_program(form, files, require_sha=True):
    """Shared by the page and the API. Returns (ok, action, output)."""
    mode = form.get("mode", "sram")
    if mode not in ("sram", "flash"):
        mode = "sram"
    note = form.get("note", "").strip()[:80]
    raw = form.get("sha256", "").strip().lower()
    m = re.search(r"[0-9a-f]{64}", raw)            # accept a pasted "hash  Main.bin" line
    expected = m.group(0) if m else raw
    if "stored" in form:                                          # re-run a file from the history
        path = UPLOADS / Path(form["stored"]).name
        if not path.exists():
            return False, "program", "file no longer exists"
        orig = path.name.split("_", 2)[-1]
        expected = expected or hashlib.sha256(path.read_bytes()).hexdigest()   # checked at upload time
    else:
        f = files.get("bitfile")
        if f is None or not f.filename:
            return False, "program", "no file chosen"
        orig = Path(f.filename).name
        if Path(orig).suffix.lower() not in (".bit", ".bin"):
            return False, "program", "only .bit or .bin files"
        if require_sha and (len(expected) != 64 or any(c not in "0123456789abcdef" for c in expected)):
            return False, "program", "the SHA-256 of the file (64 hex digits) is required"
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        safe = "".join(c if c.isalnum() or c in "._-" else "_" for c in orig)
        path = UPLOADS / f"{stamp}_{safe}"
        f.save(path)
    data = path.read_bytes()
    sha = hashlib.sha256(data).hexdigest()
    if expected and not hmac.compare_digest(sha, expected):
        path.unlink(missing_ok=True)
        log_history(dict(time=now(), file=orig, stored="", mode=mode, sha256=sha, size=len(data), ok=False,
                         client=request.remote_addr, error="sha256 mismatch"))
        return False, "program", (f"SHA-256 MISMATCH: nothing was programmed.\n expected {expected}\n"
                                  f" received {sha}\nThe file was damaged or is not the one you meant.")
    if mode == "flash" and len(data) > FLASH_BYTES:
        return False, "program", "file larger than the 4 MiB flash"
    args = ["-f", "--verify", str(path)] if mode == "flash" else [str(path)]
    ok, out = run_ofl(args)
    out = f"file {orig}  {len(data)} bytes  sha256 {sha}  (matches the expected hash)\n" + out
    log_history(dict(time=now(), file=orig + (f"  ({note})" if note else ""), stored=path.name, mode=mode,
                     sha256=sha, size=len(data), ok=ok, client=request.remote_addr))
    return ok, f"program ({'flash' if mode == 'flash' else 'SRAM'})", out


@app.route("/program", methods=["POST"])
def program():
    ok, action, out = do_program(request.form, request.files)
    last_result.update(action=action, ok=ok, output=out)
    return redirect(url_for("index"))


@app.route("/api/program", methods=["POST"])
def api_program():
    auth = request.headers.get("Authorization", "")
    if not TOKEN or not hmac.compare_digest(auth, "Bearer " + TOKEN):
        time.sleep(2)
        return jsonify(ok=False, error="unauthorized"), 401
    ok, action, out = do_program(request.form, request.files)
    return jsonify(ok=ok, action=action, output=out), (200 if ok else 400)


@app.route("/detect", methods=["POST"])
def detect():
    ok, out = run_ofl(["--detect"], timeout=30)
    last_result.update(action="detect", ok=ok, output=out)
    return redirect(url_for("index"))


@app.route("/reset", methods=["POST"])
def reset():
    ok, out = run_ofl(["--reset"], timeout=30)
    last_result.update(action="reboot from flash", ok=ok, output=out)
    return redirect(url_for("index"))


@app.route("/backup", methods=["POST"])
def backup():
    path = BACKUPS / datetime.datetime.now().strftime("basys3_flash_%Y%m%d_%H%M%S.bin")
    ok, out = run_ofl(["--dump-flash", "--file-size", str(FLASH_BYTES), str(path)], timeout=600)
    if ok and path.exists():
        out += f"\nsaved {path.name}, sha256 {hashlib.sha256(path.read_bytes()).hexdigest()}"
        # reading the flash replaced the running design with the SPI bridge: boot the flash again
        ok2, out2 = run_ofl(["--reset"], timeout=30)
        out += "\n\n" + out2
    last_result.update(action="flash backup", ok=ok, output=out)
    return redirect(url_for("index"))


@app.route("/backups/<name>")
def get_backup(name):
    p = BACKUPS / Path(name).name
    if not p.exists():
        return Response("not found", 404)
    return send_file(p, as_attachment=True)


if __name__ == "__main__":
    print(f"Basys 3 programmer on http://{HOST}:{PORT}  (data in {DATA}, "
          f"{'password set' if PASSWORD else 'no password'})")
    app.run(host=HOST, port=PORT, threaded=True)
