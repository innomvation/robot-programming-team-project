#!/usr/bin/env python3
"""실물 손목 영상에서 잘라 낸 사진 질감 -> worlds/textures/real_look/*.jpg (SCEN_LOOK=real 월드가 쓴다).
잘라 낸 곳 (640x480 프레임, x0 y0 x1 y1):
  board  = 컵 시험 시범(x1116/cupb_held) 프레임 180 (16,0,128,112)    검정 우드락 판 (조명 아래 짙은 회색 얼룩)
  floor  = 같은 데이터 프레임 994 (440,110,630,190)                   LIMO 앞 바닥 (밝은 베이지)
  wall   = 프레임 994 (120,0,600,70)                                   LIMO 앞 벽 쪽 라디에이터 (흰 주름판)
  paper  = 프레임 1176 (150,130,370,330)                               흰 종이컵 몸통
  plate  = 접시 시험 시범(x1117/platb_held) 프레임 100 (200,150,460,330) 종이 접시 안쪽
줄무늬 컵(수저통)·젓가락 포장지는 영상에서 판판한 조각을 얻기 어려워 실물 프레임에서 뽑은 색으로 그린다
(빨강 줄무늬 = 컵 시범 892 오른쪽 수저통, 주황 = 유하민 11/17 영상 숟가락통, 포장지 빨강 = 같은 영상 젓가락).
usage: make_textures.py CUP_FRAMES_DIR PLATE_FRAMES_DIR OUT_DIR"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

cup, plate, out = sys.argv[1:4]
os.makedirs(out, exist_ok=True)


def crop(path, box, size=256, mirror=True):
    im = Image.open(path).convert('RGB').crop(box)
    a = np.asarray(im)
    if mirror:   # 이음매 없이 반복되게 좌우·위아래 거울 붙이기
        a = np.concatenate([a, a[:, ::-1]], 1)
        a = np.concatenate([a, a[::-1]], 0)
    return Image.fromarray(a).resize((size, size), Image.BICUBIC)


def flatten(im, strength=0.85):
    """조명 기울기(큰 밝기 변화)를 빼고 결만 남김: 크게 흐린 것과의 비 + 평균."""
    a = np.asarray(im).astype(np.float32)
    from PIL import ImageFilter
    blur = np.asarray(im.filter(ImageFilter.GaussianBlur(40))).astype(np.float32) + 1
    m = a.reshape(-1, 3).mean(0)
    b = a / blur * m
    return Image.fromarray(np.clip(strength * b + (1 - strength) * a, 0, 255).astype(np.uint8))


C = {}
for name, src, box in (('board', '%s/0180.jpg' % cup, (16, 0, 128, 112)), ('floor', '%s/0994.jpg' % cup, (440, 110, 630, 190)), ('wall', '%s/0994.jpg' % cup, (120, 0, 600, 70)),
                       ('paper', '%s/1176.jpg' % cup, (150, 130, 370, 330)), ('plate', '%s/0100.jpg' % plate, (200, 150, 460, 330))):
    im = flatten(crop(src, box))
    im.save('%s/%s.jpg' % (out, name), quality=92)
    C[name] = np.asarray(im).reshape(-1, 3).mean(0).round(1).tolist()


# 바닥: 잘라 낸 조각에 얼룩(그림자·자국)이 있어 반복하면 무늬처럼 보임 -> 그 조각의 평균색·결 세기만 따서 고른 잡음 질감으로
a = np.asarray(Image.open('%s/floor.jpg' % out)).astype(np.float32)
rng = np.random.RandomState(0)
from PIL import ImageFilter
n = Image.fromarray(np.clip(rng.normal(128, 40, (256, 256)), 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(1.2))
n = (np.asarray(n).astype(np.float32) - 128) / 128 * min(6.0, a.reshape(-1, 3).std(0).mean())
Image.fromarray(np.clip(a.reshape(-1, 3).mean(0) + n[..., None], 0, 255).astype(np.uint8)).save('%s/floor.jpg' % out, quality=92)


def stripes(c1, c2, path, n=8, slant=0.35):
    im = Image.new('RGB', (256, 256), c2)
    d = ImageDraw.Draw(im)
    w = 256 / n
    for i in range(-n, 2 * n):
        x = i * w
        d.polygon([(x, 0), (x + w / 2, 0), (x + w / 2 + slant * 256, 256), (x + slant * 256, 256)], fill=c1)
    im.save(path, quality=92)


stripes((214, 74, 62), (238, 236, 232), '%s/stripe_red.jpg' % out)
stripes((236, 120, 52), (240, 236, 228), '%s/stripe_orange.jpg' % out, n=6)
im = Image.new('RGB', (64, 256), (236, 232, 228))     # 젓가락 포장지: 흰 바탕 빨강 글씨 띠
d = ImageDraw.Draw(im)
for y in range(8, 256, 36):
    d.rectangle((14, y, 50, y + 14), fill=(206, 52, 48))
im.save('%s/wrap.jpg' % out, quality=92)
print(C)
