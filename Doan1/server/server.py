"""Tong hop du lieu tau -> trang web cho Truong tau / Tram / Tieu vien.
ESP32 gui THANG len web: POST /api/telemetry (header X-API-Key). Khong can MQTT, khong can pip install.
Chay:
    set API_KEY=chuoi-bi-mat-cua-ban        (Windows PowerShell: $env:API_KEY="...")
    python server.py
Mo: http://localhost:8080
Muon nhan them qua MQTT nhu cu: dat USE_MQTT=1 va cai paho-mqtt.
"""
import csv, hmac, io, json, math, os, sqlite3, threading, time
from urllib.parse import parse_qs, urlparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

BROKER, MQTT_PORT = "localhost", 1883
WEB_PORT = int(os.environ.get("PORT", 8080))                 # nhieu dich vu hosting tu cap bien PORT
API_KEY = os.environ.get("API_KEY", "doi-chuoi-bi-mat-nay")  # PHAI trung voi API_KEY trong firmware
USE_MQTT = os.environ.get("USE_MQTT", "0") == "1"
SPEED_LIMIT_KMH = 80
OFFLINE_S = 5                                    # qua 5 giay khong co du lieu = mat ket noi
STATIONS = [("Ga A", 21.0245, 105.8412),         # SUA thanh toa do ga that
            ("Ga B", 21.0300, 105.8500)]

trains, lock = {}, threading.Lock()
tracks = {}                                       # id -> [[lat, lon, km/h], ...]
# ---- Co so du lieu SQL (SQLite): 1 file, khong can cai may chu CSDL ----
DB_PATH = os.environ.get("DB_PATH", os.path.join(os.path.dirname(os.path.abspath(__file__)), "hanh_trinh.db"))
db = sqlite3.connect(DB_PATH, check_same_thread=False)    # moi lan ghi/doc deu nam trong `lock`
db.execute("PRAGMA journal_mode=WAL")
db.execute("PRAGMA synchronous=NORMAL")
db.execute("""CREATE TABLE IF NOT EXISTS telemetry (
    id         INTEGER PRIMARY KEY AUTOINCREMENT,
    pc_time    TEXT NOT NULL,        -- gio may chu nhan (gio dia phuong)
    device_ts  INTEGER,              -- gio thiet bi (Unix, giay); 0 = chua dong bo NTP
    node_id    TEXT NOT NULL,
    seq        INTEGER,
    lat        REAL,
    lon        REAL,
    speed_kmh  REAL,
    ax REAL, ay REAL, az REAL,       -- gia toc tho 3 truc (m/s2)
    sats       INTEGER,
    rssi       INTEGER,
    status     TEXT                  -- ok / warn / no_gps
)""")
db.execute("CREATE INDEX IF NOT EXISTS idx_telemetry_node ON telemetry(node_id, id)")
db.commit()


def dist_m(la1, lo1, la2, lo2):
    p = math.pi / 180
    h = (math.sin((la2 - la1) * p / 2) ** 2 +
         math.cos(la1 * p) * math.cos(la2 * p) * math.sin((lo2 - lo1) * p / 2) ** 2)
    return 12742000 * math.asin(math.sqrt(h))


def on_connect(c, u, flags, rc, properties=None):
    c.subscribe("railway/train/+/telemetry")


def on_message(c, u, msg):                               # nhan qua MQTT (tuy chon)
    try:
        ingest(json.loads(msg.payload))
    except Exception:
        pass


def ingest(d):                                           # xu ly 1 ban tin, tu MQTT hoac HTTP
    if not isinstance(d, dict) or "seq" not in d or "id" not in d:
        return
    acc = d.get("acc", [0, 0, 0])
    mag = math.sqrt(sum(x * x for x in acc))
    speed = d.get("speed", 0) * 3.6                       # m/s -> km/h
    gps = d.get("status", "no_gps")

    al = []
    if gps == "no_gps": al.append("Mất tín hiệu GPS")
    elif gps == "warn": al.append("GPS yếu")
    if speed > SPEED_LIMIT_KMH: al.append(f"Quá tốc độ {SPEED_LIMIT_KMH} km/h")
    if d.get("fwd", 0) < -1.5: al.append("Phanh gấp")
    elif abs(mag - 9.81) > 2.0: al.append("Rung lắc mạnh")

    t = {"id": d["id"], "t": time.time(), "speed": round(speed, 1), "gps": gps,
         "sats": d.get("sats", 0), "rssi": d.get("rssi", 0), "mag": round(mag, 2),
         "alerts": al, "lat": d.get("lat", 0), "lon": d.get("lon", 0)}
    if gps != "no_gps":                                   # tinh ga gan nhat + thoi gian du kien
        name, la, lo = min(STATIONS, key=lambda s: dist_m(d["lat"], d["lon"], s[1], s[2]))
        dm = dist_m(d["lat"], d["lon"], la, lo)
        t.update(station=name, dist=round(dm), eta=round(dm / (speed / 3.6)) if speed > 2 else None)
    with lock:
        t["hist"] = (trains.get(d["id"], {}).get("hist", [])[-119:]) + [round(speed, 1)]
        trains[d["id"]] = t
        if gps != "no_gps" and (d.get("lat") or d.get("lon")):
            tr = tracks.setdefault(d["id"], [])
            if not tr or dist_m(tr[-1][0], tr[-1][1], d["lat"], d["lon"]) > 3:
                tr.append([d["lat"], d["lon"], round(speed, 1)])
                if len(tr) > 20000: tr.pop(0)
        ax, ay, az = (list(acc) + [0, 0, 0])[:3]
        db.execute("INSERT INTO telemetry (pc_time, device_ts, node_id, seq, lat, lon, speed_kmh, ax, ay, az, sats, rssi, status)"
                   " VALUES (datetime('now','localtime'), ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                   (d.get("ts", 0), d["id"], d.get("seq"), d.get("lat"), d.get("lon"), round(speed, 1),
                    ax, ay, az, d.get("sats"), d.get("rssi"), gps))
        db.commit()


def export_csv(node, limit):                             # xuat CSV tu CSDL (mo bang Excel duoc)
    q = "SELECT pc_time, device_ts, node_id, seq, lat, lon, speed_kmh, ax, ay, az, sats, rssi, status FROM telemetry"
    args = []
    if node:
        q += " WHERE node_id = ?"
        args.append(node)
    q += " ORDER BY id DESC LIMIT ?"
    args.append(limit)
    with lock:
        rows = db.execute(q, args).fetchall()[::-1]
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(["pc_time", "device_ts", "id", "seq", "lat", "lon", "speed_kmh", "ax", "ay", "az", "sats", "rssi", "status"])
    w.writerows(rows)
    return out.getvalue().encode("utf-8-sig")             # utf-8-sig de Excel doc dung tieng Viet


def state():
    now = time.time()
    with lock:
        out = []
        for t in trains.values():
            x = dict(t)
            x["online"] = now - t["t"] < OFFLINE_S
            if not x["online"]:
                x["alerts"] = ["Mất kết nối với tàu"]
            out.append(x)
    return out


def track_json():
    with lock:
        out = {}
        for k, tr in tracks.items():
            pts = tr[::max(1, len(tr) // 1500)]       # toi da ~1500 diem/tau
            if tr and pts[-1] is not tr[-1]:
                pts = pts + [tr[-1]]
            out[k] = pts
    return {"stations": STATIONS, "tracks": out}


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"                    # giu ket noi de ESP32 khong phai bat tay TLS lai moi giay

    def do_POST(self):
        code, body = 200, b"ok"
        if self.path != "/api/telemetry":
            code, body = 404, b"not found"
        elif not hmac.compare_digest(self.headers.get("X-API-Key", ""), API_KEY):
            code, body = 401, b"unauthorized"
        else:
            try:
                n = int(self.headers.get("Content-Length", 0))
                if not 0 < n <= 4096:
                    raise ValueError
                ingest(json.loads(self.rfile.read(n)))
            except Exception:
                code, body = 400, b"bad request"
        self.send_response(code)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        qs = parse_qs(u.query)
        if u.path == "/api/export.csv":                  # /api/export.csv?key=API_KEY&id=train01&limit=5000
            key = (qs.get("key") or [self.headers.get("X-API-Key", "")])[0]
            if not hmac.compare_digest(key, API_KEY):
                body, ctype, code = b"unauthorized", "text/plain", 401
            else:
                try:
                    limit = max(1, min(int((qs.get("limit") or ["10000"])[0]), 200000))
                except ValueError:
                    limit = 10000
                body, ctype, code = export_csv((qs.get("id") or [None])[0], limit), "text/csv; charset=utf-8", 200
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            if code == 200:
                self.send_header("Content-Disposition", 'attachment; filename="hanh_trinh.csv"')
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if u.path == "/api/state":
            body, ctype = json.dumps(state()).encode(), "application/json"
        elif u.path == "/api/track":
            body, ctype = json.dumps(track_json()).encode(), "application/json"
        elif u.path == "/world.json":
            with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "world.json"), "rb") as f:
                body, ctype = f.read(), "application/json"
        else:
            with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html"), "rb") as f:
                body, ctype = f.read(), "text/html; charset=utf-8"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


if USE_MQTT and mqtt:
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="dashboard_server")
    except AttributeError:
        client = mqtt.Client(client_id="dashboard_server")
    client.on_connect, client.on_message = on_connect, on_message
    client.connect(BROKER, MQTT_PORT, 30)
    client.loop_start()
print(f"Dashboard: http://localhost:{WEB_PORT}")
class Server(ThreadingHTTPServer):
    request_queue_size = 128                         # mac dinh chi 5: gui dong loat se bi tu choi ket noi
    daemon_threads = True


Server(("0.0.0.0", WEB_PORT), H).serve_forever()