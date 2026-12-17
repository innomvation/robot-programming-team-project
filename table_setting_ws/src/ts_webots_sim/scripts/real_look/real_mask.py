"""실물 프레임에서 잡을 컵(흰색, 화면 아래 가운데에 닿는 덩어리) 마스크."""
import cv2
import numpy as np


def cup_mask(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = ((hsv[..., 2] > 175) & (hsv[..., 1] < 60)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    # 아래 가장자리 가운데 띠(x 160~480)에 닿는 가장 큰 덩어리
    band = lab[470:, 160:480]
    ids = [i for i in np.unique(band) if i > 0]
    if not ids:
        return None
    k = max(ids, key=lambda i: st[i, cv2.CC_STAT_AREA])
    return (lab == k).astype(np.uint8)
