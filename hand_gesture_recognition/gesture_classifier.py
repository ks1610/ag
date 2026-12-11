"""Static gesture classification using wrist-relative, palm-scale-normalized geometry."""
import math
from config import FINGER_EXTENDED_ANGLE, FINGER_FOLDED_ANGLE, THUMB_SPREAD_MIN

FINGERS = {"index": (5, 6, 7, 8), "middle": (9, 10, 11, 12),
           "ring": (13, 14, 15, 16), "pinky": (17, 18, 19, 20)}

def xy(p): return float(p[0]), float(p[1])

def distance(a, b):
    ax, ay = xy(a); bx, by = xy(b)
    return math.hypot(ax-bx, ay-by)

def angle(a, b, c):
    ax, ay = xy(a); bx, by = xy(b); cx, cy = xy(c)
    v1, v2 = (ax-bx, ay-by), (cx-bx, cy-by)
    n1, n2 = math.hypot(*v1), math.hypot(*v2)
    if n1 < 1e-6 or n2 < 1e-6: return 0.0
    cosv = (v1[0]*v2[0] + v1[1]*v2[1])/(n1*n2)
    return math.degrees(math.acos(max(-1.0, min(1.0, cosv))))

class GestureClassifier:
    def extract_features(self, points):
        if points is None or len(points) != 21: return None
        wrist = xy(points[0])
        scale = distance(points[5], points[17])
        if scale < 1.0: return None
        # Gốc tọa độ tại cổ tay; chuẩn hóa theo bề rộng lòng bàn tay.
        relative = [((xy(p)[0]-wrist[0])/scale, (xy(p)[1]-wrist[1])/scale) for p in points]
        angles, extended = {}, {}
        for name, (mcp, pip, dip, tip) in FINGERS.items():
            a = angle(points[mcp], points[pip], points[tip])
            angles[name] = a
            extended[name] = a >= FINGER_EXTENDED_ANGLE
        thumb_angle = angle(points[2], points[3], points[4])
        thumb_spread = distance(points[4], points[5])/scale
        thumb_extended = thumb_angle >= FINGER_FOLDED_ANGLE and thumb_spread >= THUMB_SPREAD_MIN
        return {
            "relative_landmarks": relative, "palm_scale": scale,
            "finger_angles": angles, "finger_extended": extended,
            "extended_count": sum(extended.values()),
            "all_fingers_folded": all(a <= FINGER_FOLDED_ANGLE for a in angles.values()),
            "thumb_extended": thumb_extended, "thumb_spread": thumb_spread,
            "thumb_tip_relative": relative[4],
            "extension_metric": sum(angles.values())/(4.0*180.0),
        }

    def classify(self, points, handedness=None):
        f = self.extract_features(points)
        if f is None: return {"label": "UNKNOWN", "confidence": 0.0, "features": None}
        label, confidence = "UNKNOWN", 0.0
        tx, ty = f["thumb_tip_relative"]
        if f["extended_count"] == 4 and f["thumb_extended"]:
            label, confidence = "OPEN_PALM", 0.88
        elif f["all_fingers_folded"] and f["thumb_extended"] and ty < -0.45:
            label, confidence = "THUMBS_UP", 0.90
        elif f["all_fingers_folded"] and not f["thumb_extended"]:
            label, confidence = "FIST", 0.86
        f["handedness"] = handedness
        return {"label": label, "confidence": confidence, "features": f}
