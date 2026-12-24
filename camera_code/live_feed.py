"""Headless browser preview of the camera, detection overlay and parking status."""

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Thread
from time import monotonic

import cv2 as cv


_PAGE = b"""<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lane camera</title>
<style>
  body { background:#101315; color:#f4f6f8; margin:0; font:1rem system-ui,sans-serif }
  main { width:94%; max-width:min(1120px, max(740px, 165vh - 500px)); margin:3vh auto }
  header, figcaption { display:flex; align-items:center; justify-content:space-between; gap:1rem }
  h1 { font-size:clamp(1.2rem, 3vw, 1.65rem); letter-spacing:-.035em; margin:0 }
  label, a, ul { font-size:.9rem }
  label { display:flex; align-items:center; gap:.5rem; cursor:pointer }
  input { accent-color:#8fe4b9; width:1.1rem; height:1.1rem; margin:0 }
  #mode { color:#8fe4b9; font-size:.85rem; margin:.2rem 0 0 }
  .offline #mode, #reason, .warning { color:#ffb294 }
  .offline img { opacity:.45 }
  aside { margin:1.1rem 0; background:#1d2428; border-radius:8px; padding:.9rem 1rem }
  dl { display:grid; grid-template-columns:1fr 1fr 1fr 1.35fr 1.2fr; gap:.8rem; margin:0 }
  dt, footer { font-size:.85rem; color:#bac5cc }
  dd { margin:.2rem 0 0; font-weight:600 }
  .active { color:#8fe4b9 }
  footer { display:flex; flex-wrap:wrap; gap:.4rem 1.4rem; margin-top:.8rem;
           padding-top:.65rem; border-top:1px solid #344046 }
  output { color:#f4f6f8; font-variant-numeric:tabular-nums }
  section { display:grid; gap:1.25rem }
  figure { margin:0; min-width:0 }
  figcaption { margin-bottom:.65rem; font-weight:600 }
  img { display:block; width:100%; aspect-ratio:16/9; object-fit:contain; background:#000; border-radius:8px }
  a { color:#8fe4b9; font-weight:500; text-underline-offset:.2rem }
  ul { display:flex; flex-wrap:wrap; gap:.65rem 1.5rem; padding:0; color:#cad0d4 }
  li { display:flex; align-items:center; gap:.45rem }
  li::before { content:""; background:var(--color); width:1.1rem; height:3px; border-radius:2px }
  .dot::before { width:.65rem; height:.65rem; border-radius:50% }
  .box::before { background:none; height:.6rem; border:2px solid var(--color) }
  main:not(:has(input:checked)) #raw { display:none }
  @media (max-width:700px) {
    dl { grid-template-columns:1fr 1fr }
    dl div:last-child { grid-column:span 2 }
    header { flex-wrap:wrap; gap:.5rem }
  }
  @media (min-width:850px) {
    main:has(input:checked) { max-width:1640px }
    main:has(input:checked) section { grid-template-columns:1fr 1fr }
  }
</style>
<main>
  <header>
    <div>
      <h1>Lane camera</h1>
      <p id="mode" role="status">Connecting...</p>
    </div>
    <label><input type="checkbox" aria-controls="raw">Compare raw feed</label>
  </header>
  <aside aria-label="Parking status">
    <dl>
      <div><dt>Blue tape now</dt><dd id="visible">-</dd></div>
      <div><dt>Remembered</dt><dd id="remembered">-</dd></div>
      <div><dt>Direction</dt><dd id="direction">-</dd></div>
      <div><dt>Approach</dt><dd id="phase">-</dd></div>
      <div><dt>Turn trigger</dt><dd id="turn">-</dd></div>
    </dl>
    <footer>
      <span>Second stripe: <output id="second">-</output></span>
      <span>Stripe row: <output id="row">-</output></span>
      <span>Inner edge: <output id="x">-</output></span>
      <span>Horizon: <output id="horizon">-</output></span>
      <span>Lane ends: <output id="ends">-</output></span>
      <span>Turn row: <output id="target">-</output></span>
      <span id="prediction">Turn ETA: <output id="eta">-</output></span>
      <strong id="reason"></strong>
    </footer>
  </aside>
  <section>
    <figure>
      <figcaption>Detected lines <a href="/frame.jpg" target="_blank">Snapshot &#8599;</a></figcaption>
      <img src="/video_feed" alt="Live camera with detected lane lines and parking markers">
      <ul aria-label="Detection colors">
        <li style="--color:#eb5aff">Lane lines</li>
        <li class="dot" style="--color:#ffdc00">Lane center</li>
        <li class="box" style="--color:#19b4ff">Parking tape</li>
        <li class="dot" style="--color:#78ff8c">Lane ends and stripe 2</li>
        <li style="--color:#ff9600">Turn line</li>
      </ul>
    </figure>
    <figure id="raw">
      <figcaption>Raw camera <a href="/raw.jpg" target="_blank">Snapshot &#8599;</a></figcaption>
      <img src="/raw_feed" loading="lazy" alt="Live camera without annotations">
    </figure>
  </section>
</main>
<script>
  function show(id, text, style = "") {
    const el = document.getElementById(id);
    if (el.textContent !== text) el.textContent = text;
    if (el.className !== style) el.className = style;
  }

  function unavailable(message) {
    document.body.classList.add("offline");
    show("mode", message);
    for (const key of ["visible", "remembered", "direction", "phase", "turn", "row", "x",
                       "horizon", "target", "eta", "second", "ends"])
      show(key, "-");
    show("reason", "");
  }

  function render(s) {
    if (document.body.classList.contains("offline")) {
      for (const img of document.images) img.src = img.src;
      document.body.classList.remove("offline");
    }
    show("mode", s.preview_only ? "Preview only - motors disconnected" :
         "Controller: " + (s.controller || "waiting"));
    show("visible", s.visible ? "Visible" : "Not visible", s.visible ? "active" : "");
    show("remembered", s.remembered ? "Yes" : "No", s.remembered ? "active" : "");
    show("direction", s.orientation === -1 ? "Right" : s.orientation === 1 ? "Left" : "-");
    show("phase", s.state[0] + s.state.slice(1).toLowerCase().replaceAll("_", " "),
         s.state === "STOPPED" ? "warning" : "");
    const acknowledged = ["ROTATING", "PARKING_GUIDE", "COMPLETE"].includes(s.state);
    const trigger = s.turn ? "Yes" : (acknowledged && s.source ? "Sent" : "No");
    show("turn", trigger + (s.source && trigger !== "No" ? " / " + s.source : ""),
         trigger !== "No" ? "active" : "");
    const percent = v => v == null ? "-" : (v * 100).toFixed(1) + "%";
    show("second", s.use_second_line ? (s.second_locked ? "Confirmed" : "Waiting") : "Off",
         s.second_locked ? "active" : "");
    show("ends", percent(s.end_row));
    document.getElementById("prediction").hidden = s.use_second_line;
    const last = s.row == null && s.last_row != null ? " (last)" : "";
    show("row", percent(s.row ?? s.last_row) + last);
    show("x", percent(s.last_x) + last);
    show("horizon", percent(s.horizon));
    show("target", percent(s.turn_line));
    show("eta", s.eta == null ? "-" : s.eta.toFixed(2) + " s");
    show("reason", s.reason);
  }

  async function poll() {
    try {
      const r = await fetch("/status.json", {signal: AbortSignal.timeout(1500)});
      if (!r.ok) unavailable(r.status === 503 ? "Waiting for camera" : "Disconnected");
      else if (Number(r.headers.get("X-Frame-Age-Ms")) > 1000) unavailable("Camera feed stale");
      else render(await r.json());
    } catch {
      unavailable("Disconnected - retrying");
    }
    setTimeout(poll, 200);
  }
  poll();
</script>
</html>"""


class LiveFeed(ThreadingHTTPServer):
    """Bind immediately and serve the latest frame pair inside a with block."""

    def __init__(self, host, port):
        super().__init__((host, port), _Handler)
        self.port = self.server_port
        self.changed = Condition()
        self.frames = None
        self.stopped = False

    def __enter__(self):
        self._thread = Thread(target=self.serve_forever, args=(0.1,), daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *args):
        with self.changed:
            self.stopped = True
            self.changed.notify_all()
        self.shutdown()
        self._thread.join()
        self.server_close()

    def publish(self, raw, overlay, status=None):
        """Publish an immutable snapshot of the guidance and its matching images."""
        frames = {}
        for view, frame in (("raw", raw), ("overlay", overlay)):
            success, jpeg = cv.imencode(".jpg", frame, [cv.IMWRITE_JPEG_QUALITY, 80])
            if not success:
                return
            frames[view] = jpeg.tobytes()
        frames["status"] = json.dumps(status, allow_nan=False).encode() if status is not None else None
        frames["published"] = monotonic()
        with self.changed:
            self.frames = frames
            self.changed.notify_all()


class _Handler(BaseHTTPRequestHandler):
    timeout = 5  # Bound writes to clients that stop reading.

    def do_GET(self):
        path = self.path.partition("?")[0]
        try:
            if path == "/":
                self._send("text/html; charset=utf-8", _PAGE)
            elif path == "/status.json":
                with self.server.changed:
                    frames = self.server.frames
                if frames is None or frames["status"] is None:
                    self._send("application/json", b"null", code=503)
                else:
                    self._send("application/json", frames["status"], published=frames["published"])
            elif path in ("/raw.jpg", "/frame.jpg"):
                with self.server.changed:
                    frames = self.server.frames
                if frames is None:
                    self.send_error(503, "Waiting for the first camera frame")
                else:
                    self._send("image/jpeg", frames["raw" if path == "/raw.jpg" else "overlay"])
            elif path in ("/raw_feed", "/video_feed"):
                self._stream("raw" if path == "/raw_feed" else "overlay")
            else:
                self.send_error(404)
        except (ConnectionError, TimeoutError):
            pass  # Viewer closed the page or stopped reading.

    def _send(self, content_type, body=None, *, code=200, published=None):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        if published is not None:
            self.send_header("X-Frame-Age-Ms", str(round(1000 * (monotonic() - published))))
        if body is not None:
            self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body is not None:
            self.wfile.write(body)

    def _stream(self, view):
        self._send("multipart/x-mixed-replace; boundary=frame")
        feed = self.server
        last = None
        while True:
            with feed.changed:
                feed.changed.wait_for(lambda: feed.stopped or feed.frames is not last)
                if feed.stopped:
                    return
                last = feed.frames

            # Write outside the lock. Slow viewers skip straight to the latest pair.
            jpeg = last[view]
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
            self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
            self.wfile.write(jpeg)
            self.wfile.write(b"\r\n")

    def log_message(self, format, *args):
        pass
