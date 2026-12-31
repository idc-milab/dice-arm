"""Find the red die in a camera picture."""
import cv2, numpy as np


def find_red(bgr, min_area=0.0002, max_area=0.35, ok=None):
    """Return dict(center, angle, area, box) of the best red blob, or None. angle: 0 = sides square to the picture.
    ok(u, v) can rule out places, such as red chairs behind the table."""
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (0, 110, 50), (9, 255, 255)) | cv2.inRange(hsv, (170, 110, 50), (180, 255, 255))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (max(3, w // 128) | 1,) * 2)
    m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2), cv2.MORPH_OPEN, k)
    best = None
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        a = cv2.contourArea(c)
        if not min_area * w * h < a < max_area * w * h:
            continue
        rect = cv2.minAreaRect(c)
        (cx, cy), (rw, rh), ang = rect
        fill, asp = a / max(rw * rh, 1), min(rw, rh) / max(rw, rh, 1)
        x, y, bw, bh = cv2.boundingRect(c)
        cut = x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1
        if fill < 0.65 or asp < 0.5:
            continue
        mu = cv2.moments(c)
        if ok and not ok(mu["m10"] / mu["m00"], mu["m01"] / mu["m00"]):
            continue
        s = a * fill * asp * (0.3 if cut else 1)
        if best is None or s > best["score"]:
            best = dict(center=(mu["m10"] / mu["m00"], mu["m01"] / mu["m00"]), angle=(ang + 45) % 90 - 45, area=a,
                        box=cv2.boxPoints(rect), cut=cut, score=s)
    return best


def draw(bgr, d):
    out = bgr.copy()
    if d:
        cv2.polylines(out, [d["box"].astype(int)], True, (0, 255, 0), 2)
        cv2.circle(out, tuple(int(v) for v in d["center"]), 4, (255, 255, 255), -1)
    return out


if __name__ == "__main__":
    import sys
    im = cv2.imread(sys.argv[1]); d = find_red(im)
    print({k: v for k, v in d.items() if k != "box"} if d else "no die found")
    if len(sys.argv) > 2: cv2.imwrite(sys.argv[2], draw(im, d))
