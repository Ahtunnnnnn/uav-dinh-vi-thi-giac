"""Create a QGC plan for this PX4 SITL site. Does not connect or fly."""
import csv
import json
import math
from pathlib import Path


def make_plan():
    # GPS coordinates supplied from the user's live sensor_gps output.
    lat, lon, amsl = 47.3977419, 8.5455940, 488.106
    altitude = 3.0  # metres above home; not absolute AMSL
    # Inverse of PX4 v1.14 MapProjection (azimuthal equidistant).
    phi, lam = map(math.radians, (lat, lon))
    def coordinate(north, east):
        x, y = north / 6371000.0, east / 6371000.0
        c = math.hypot(x, y)
        if c == 0:
            return lat, lon
        sc, cc = math.sin(c), math.cos(c)
        p = math.asin(cc * math.sin(phi) + x * sc * math.cos(phi) / c)
        l = lam + math.atan2(y * sc, c * math.cos(phi) * cc - x * math.sin(phi) * sc)
        return math.degrees(p), math.degrees(l)
    corners = [coordinate(n, e) for n, e in [(0, 0), (20, 0), (20, 20), (0, 20)]]
    items = []

    def add(command, params, frame=3):
        item = dict(type="SimpleItem", autoContinue=True, command=command,
                    doJumpId=len(items) + 1, frame=frame, params=params)
        if command in (16, 21, 22):
            item.update(AMSLAltAboveTerrain=None, Altitude=params[6], AltitudeMode=1)
        items.append(item)

    add(22, [0, 0, 0, 0, lat, lon, altitude])  # takeoff at A
    add(178, [1, 1.0, -1, 0, 0, 0, 0], frame=2)  # ground speed 1 m/s
    for x, y in corners[1:] + corners[:1]:  # A -> B -> C -> D -> A
        add(16, [3.0, 0.5, 0, 0, x, y, altitude])
    add(21, [0, 0, 0, 0, lat, lon, 0])  # explicit land at A
    plan = dict(fileType="Plan", groundStation="QGroundControl", version=1,
                geoFence=dict(circles=[], polygons=[], version=2),
                rallyPoints=dict(points=[], version=2),
                mission=dict(cruiseSpeed=15, hoverSpeed=1, firmwareType=12,
                             vehicleType=2, version=2, globalPlanAltitudeMode=1,
                             plannedHomePosition=[lat, lon, amsl], items=items))
    return plan, corners


if __name__ == "__main__":
    plan, corners = make_plan()
    path = Path(__file__).resolve().with_name("vuong_20m_GPS_cao_3m.plan")
    content = json.dumps(plan, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if path.exists() and path.read_text(encoding="utf8") != content:
        raise SystemExit("File already differs; choose another folder: " + str(path))
    path.write_text(content, encoding="utf8")
    with path.with_suffix(".csv").open("w", newline="", encoding="utf8") as f:
        writer = csv.writer(f)
        writer.writerow(["corner", "north_m", "east_m", "latitude", "longitude", "relative_altitude_m"])
        for label, (n, e), (x, y) in zip("ABCD", [(0, 0), (20, 0), (20, 20), (0, 20)], corners):
            writer.writerow([label, n, e, x, y, 3])
    print("PLAN:", path)
    print("A -> B -> C -> D -> A; nominal 20 x 20 m; altitude 3 m above home.")
    print("Ground speed command 1 m/s; hold 3 s per waypoint; explicit land at A.")
    print("File creation only. No upload, arm, takeoff, or parameter changes.")
