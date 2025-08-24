from flask import Flask, request, jsonify, render_template
import math
import threading
import time

app = Flask(__name__)

# ----- Config -----
# Please set real beacon coordinates (meters)
BEACONS = [
    (0.0, 0.0),    # Beacon 1 (x,y)
    (2.0, 0.0),    # Beacon 2
    (1.0, 1.732)   # Beacon 3 (example: equilateral triangle side 2m)
]

# Path-loss model parameters (tune for your environment)
RSSI_1M = -59.0   # Measured power at 1m (dBm) - adjust after calibration
PATH_LOSS_N = 2.0 # path-loss exponent (2..4 typical)

lock = threading.Lock()

latest = {
    "rssi": [None, None, None],
    "dist": [None, None, None],
    "pos": None,
    "ts": None
}

# ----- Helpers -----
def rssi_to_distance(rssi, A=RSSI_1M, n=PATH_LOSS_N):
    if rssi is None:
        return None
    try:
        return 10 ** ((A - float(rssi)) / (10.0 * n))
    except Exception:
        return None

def trilaterate(p1, r1, p2, r2, p3, r3):
    # Linear solution from three circles (may fail if degenerate)
    x1, y1 = p1
    x2, y2 = p2
    x3, y3 = p3

    # Build linear system
    A = 2*(x2 - x1)
    B = 2*(y2 - y1)
    C = r1*r1 - r2*r2 - x1*x1 + x2*x2 - y1*y1 + y2*y2

    D = 2*(x3 - x1)
    E = 2*(y3 - y1)
    F = r1*r1 - r3*r3 - x1*x1 + x3*x3 - y1*y1 + y3*y3

    denom = (A*E - B*D)
    if abs(denom) < 1e-6:
        return None

    x = (C*E - B*F) / denom
    y = (A*F - C*D) / denom
    return (x, y)

# ----- Routes -----
@app.route('/rssi', methods=['POST'])
def post_rssi():
    """
    Expects JSON: { "data": "rssi1,rssi2,rssi3" }
    Example: { "data": "-60,-62,-59" }
    """
    global latest
    body = request.get_json(force=True, silent=True)
    if not body:
        return jsonify({"ok": False, "msg": "invalid json"}), 400

    s = body.get("data")
    if not s or not isinstance(s, str):
        return jsonify({"ok": False, "msg": "missing data string"}), 400

    # parse ints
    parts = [p.strip() for p in s.split(",") if p.strip() != ""]
    if len(parts) < 3:
        return jsonify({"ok": False, "msg": "need 3 rssi values"}), 400

    try:
        rssi_vals = [int(float(parts[i])) for i in range(3)]
    except Exception as e:
        return jsonify({"ok": False, "msg": "invalid rssi numbers"}), 400

    # compute distances
    dists = [rssi_to_distance(r) for r in rssi_vals]

    # compute position
    pos = trilaterate(BEACONS[0], dists[0], BEACONS[1], dists[1], BEACONS[2], dists[2])

    with lock:
        latest['rssi'] = rssi_vals
        latest['dist'] = dists
        latest['pos'] = pos
        latest['ts']  = time.time()

    return jsonify({"ok": True, "pos": pos, "dist": dists})

@app.route('/latest', methods=['GET'])
def get_latest():
    with lock:
        return jsonify(latest)

@app.route('/')
def index():
    return render_template('index.html')

# ----- Run -----
if __name__ == '__main__':
    # Install: pip3 install flask
    print("Starting server on 0.0.0.0:5000")
    app.run(host='0.0.0.0', port=5000, debug=True)
