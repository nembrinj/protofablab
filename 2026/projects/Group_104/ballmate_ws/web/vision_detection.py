"""Simple OpenCV detection. HSV values can be adjusted from the dashboard."""

import cv2
import numpy as np

BALL_DIAMETER_CM = 4.0
MARKER_SIZE_CM = 8.0  # Width of the black ArUco square
DEFAULT_HSV = (0, 25, 152, 94)  # H min, H max, S min, V min


def detect_ball(frame, hsv_range=DEFAULT_HSV):
    """Return (ball, color_mask). Do not confuse an orange blob with a ball."""
    h_min, h_max, s_min, v_min = hsv_range
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best = None
    for contour in contours:
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        if area < 80 or perimeter <= 0:
            continue
        (x, y), radius = cv2.minEnclosingCircle(contour)
        if radius < 6:
            continue
        width, height = cv2.boundingRect(contour)[2:]
        aspect = width / height
        circularity = 4 * np.pi * area / (perimeter * perimeter)
        fill = area / (np.pi * radius * radius)
        if not (0.72 <= aspect <= 1.4 and circularity >= 0.64 and fill >= 0.67):
            continue
        if best is None or radius > best['radius']:
            best = {'x': round(x), 'y': round(y), 'radius': round(radius, 1),
                    'diameter_px': round(2 * radius, 2)}
    return best, mask


def find_ball_candidate(mask):
    """Weak orange-circle hint. Only triggers a short camera pause, never movement."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for contour in contours:
        area = cv2.contourArea(contour)
        if not 70 < area < 25000:
            continue
        x, y, width, height = cv2.boundingRect(contour)
        if height < 10 or not 0.60 < width / height < 1.65:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0 or 4 * np.pi * area / (perimeter * perimeter) < 0.35:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        if not 6 < radius < min(mask.shape) / 3:
            continue
        if best is None or area > best['area']:
            best = {'x': round(cx), 'y': round(cy), 'area': round(area)}
    return best


ARUCO_DETECTOR = None
if hasattr(cv2, 'aruco') and hasattr(cv2.aruco, 'ArucoDetector'):
    ARUCO_DETECTOR = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def detect_markers(frame):
    if not hasattr(cv2, 'aruco'):
        return [], False
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if ARUCO_DETECTOR is not None:
        corners, ids, _ = ARUCO_DETECTOR.detectMarkers(gray)
    else:
        corners, ids, _ = aruco.detectMarkers(gray, dictionary)
    result = []
    if ids is None:
        return result, True
    for points, marker_id in zip(corners, ids.flatten()):
        corners_xy = points.reshape(4, 2)
        sides = [np.linalg.norm(corners_xy[i] - corners_xy[(i + 1) % 4])
                 for i in range(4)]
        center = corners_xy.mean(axis=0)
        result.append({'id': int(marker_id), 'x': round(float(center[0])),
                       'y': round(float(center[1])),
                       'size_px': round(float(np.mean(sides)), 2),
                       'corners': corners_xy.astype(int).tolist()})
    return result, True


def estimate_distance_cm(focal_px, object_cm, pixels):
    if not focal_px or pixels <= 0:
        return None
    return round(float(focal_px) * object_cm / pixels, 1)


def detect_sock_patches(frame, hsv_range=(80, 105, 70, 70)):
    """Return two largest cyan patches (left to right) in the image.

    Attach two cyan patches to socks. Camera should face the user's legs.
    Coordinates are image pixels, NOT 3D joint positions.
    """
    h_min, h_max, s_min, v_min = hsv_range
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    points = []
    for c in sorted(contours, key=cv2.contourArea, reverse=True)[:2]:
        if cv2.contourArea(c) < 100:
            continue
        m = cv2.moments(c)
        if m['m00']:
            points.append({'x': round(m['m10'] / m['m00']),
                           'y': round(m['m01'] / m['m00'])})
    return sorted(points, key=lambda p: p['x'])


def marker_pose(marker, focal_px, width, height, marker_size_cm=MARKER_SIZE_CM):
    """Estimate marker center (right/forward) and its front normal in meters.

    Uses a simple pinhole camera (no lens distortion); for prototype only.
    """
    if not focal_px or not 100 < focal_px < 5000:
        return None
    points = np.asarray(marker['corners'], dtype=np.float32)
    if points.shape != (4, 2) or marker['size_px'] < 22:
        return None
    half = marker_size_cm / 200.0  # centimeters -> half side in meters
    obj = np.array([[-half, half, 0], [half, half, 0],
                    [half, -half, 0], [-half, -half, 0]], dtype=np.float32)
    K = np.array([[focal_px, 0, width / 2],
                  [0, focal_px, height / 2], [0, 0, 1]], dtype=np.float64)
    # ITERATIVE is more stable than IPPE_SQUARE for off-center square markers.
    try:
        ok, rvec, tvec = cv2.solvePnP(obj, points, K, np.zeros(5),
                                       flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error:
        return None
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    normal = R[:, 2].copy()
    if normal[2] > 0:
        normal *= -1
    right = float(tvec[0, 0])
    forward = float(tvec[2, 0])
    normal_right = float(normal[0])
    normal_forward = float(normal[2])
    if not np.isfinite([right, forward, normal_right, normal_forward]).all():
        return None
    if forward <= 0:
        return None
    return {'right_m': round(right, 4), 'forward_m': round(forward, 4),
            'normal_right': round(normal_right, 4),
            'normal_forward': round(normal_forward, 4)}


# Learn the orange range from a known ball, not from the entire room.
def fit_ball_hsv(frame, center, radius, current, gentle=False):
    """Favor a solid ball mask while penalizing unrelated foreground pixels."""
    if radius < 7:
        raise ValueError('Ball is too small for reliable color calibration')
    small = cv2.resize(frame, (frame.shape[1] // 2, frame.shape[0] // 2))
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    h, w = hsv.shape[:2]
    x, y, r = center[0] / 2, center[1] / 2, radius / 2
    yy, xx = np.ogrid[:h, :w]
    dist2 = (xx - x) ** 2 + (yy - y) ** 2
    inside = dist2 <= (r * .76) ** 2
    outside = dist2 >= (r * 1.40) ** 2
    ring = (dist2 >= (r * 1.08) ** 2) & (dist2 <= (r * 1.40) ** 2)

    pixels = hsv[inside]
    orange = pixels[(pixels[:, 0] <= 35) & (pixels[:, 1] >= 45) &
                    (pixels[:, 2] >= 35)]
    if len(orange) < max(18, pixels.shape[0] // 6):
        raise ValueError('Not enough orange pixels near the selected ball')
    if gentle:
        hue_mins = {current[0], max(0, current[0] - 2), min(34, current[0] + 2)}
        hue_maxes = {current[1], max(1, current[1] - 2), min(35, current[1] + 2)}
        sat = {current[2], max(60, current[2] - 9), min(245, current[2] + 9)}
        val = {current[3], max(35, current[3] - 9), min(245, current[3] + 9)}
    else:
        hue_mins = {current[0], max(0, int(np.percentile(orange[:, 0], 7)) - 3),
                    max(0, current[0] - 3)}
        hue_maxes = {current[1], min(35, int(np.percentile(orange[:, 0], 94)) + 4),
                     min(35, current[1] + 4)}
        sat = {current[2], 95, 120, 140, 160,
               max(60, int(np.percentile(orange[:, 1], 12)) - 10)}
        val = {current[3], 50, 75, 95, 120,
               max(35, int(np.percentile(orange[:, 2], 12)) - 10)}

    def measure(rng):
        lo_h, hi_h, lo_s, lo_v = rng
        selected = ((hsv[:, :, 0] >= lo_h) & (hsv[:, :, 0] <= hi_h) &
                    (hsv[:, :, 1] >= lo_s) & (hsv[:, :, 2] >= lo_v))
        fill = float(np.mean(selected[inside]))
        background = float(np.mean(selected[outside]))
        halo = float(np.mean(selected[ring]))
        return fill - 8.0 * background - .6 * halo, fill, background

    old_score, old_fill, old_bg = measure(current)
    best, best_score = current, old_score
    for hm in hue_mins:
        for hx in hue_maxes:
            if hm >= hx:
                continue
            for sm in sat:
                for vm in val:
                    option = (hm, hx, sm, vm)
                    score, fill, bg = measure(option)
                    # Never trade clean background for a brighter mask.
                    if bg > max(.018, old_bg + .004) or fill < .52:
                        continue
                    if score > best_score + .015:
                        best, best_score = option, score
    if best == current and old_fill < .45:
        raise ValueError('Could not improve the ball mask without adding background')
    return tuple(int(v) for v in best)


def find_ball_circle(frame, x, y, known=None):
    """Use an existing detection or a clicked circle for initial calibration."""
    if known and np.hypot(known['x'] - x, known['y'] - y) < known['radius'] * 1.25:
        return (known['x'], known['y']), known['radius']
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (7, 7), 1.5)
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.4, minDist=30,
                               param1=100, param2=20, minRadius=8, maxRadius=140)
    if circles is not None:
        candidates = sorted(circles[0], key=lambda c: np.hypot(c[0] - x, c[1] - y))
        if candidates and np.hypot(candidates[0][0] - x, candidates[0][1] - y) < max(28, candidates[0][2]):
            c = candidates[0]
            return (int(c[0]), int(c[1])), float(c[2])
    raise ValueError('Ball circle not found. Move it closer or select its center in the video')
