#!/usr/bin/env python3
"""
U 셀(의미 상태) 표지판 텍스처 생성 (2026-11-14).
표지판은 실제 교차로에서 출력해 세울 수 있는 형태(A형 입간판 보드, 가로 1.0 m x 세로 0.7 m 비율)로, 글자는 크고 짧게 둔다.
교차로 카메라에서 10 m 거리의 보드가 수십 픽셀이므로 그림(원형 금지 표지 / 삼각 주의 표지)과 두 줄 글자로 뜻을 전달한다.
  closed.png   : 보행자 금지 그림 + "보도 공사중 / 횡단보도 폐쇄 / 우회 바랍니다 / CLOSED"   (U1 WAIT)
  caution.png  : 주의 삼각형 + "보도 공사중 / 보행 주의 / 서행하여 통행 / CAUTION"  (U1 GO 대조, 같은 공사 상황)
  stop_paddle.png / slow_paddle.png / go_paddle.png : 신호수 팻말 (빨간 팔각 STOP / 노란 마름모 SLOW / 초록 원 GO) (U2)
    python3 scenarios/make_sign_textures.py [--out assests/signs]
"""
import argparse
import math
import os

from PIL import Image, ImageDraw, ImageFont

KO_FONT = "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf"
EN_FONT = "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf"


def font(path, size):
    if not os.path.exists(path):
        path = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"
    return ImageFont.truetype(path, size)


def center_text(d, xy, text, f, fill):
    x, y = xy
    l, t, r, b = d.textbbox((0, 0), text, font=f)
    d.text((x - (r - l) / 2 - l, y - (b - t) / 2 - t), text, font=f, fill=fill)


def board(w, h, bg):
    img = Image.new("RGB", (w, h), bg)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w - 1, h - 1], outline=(30, 30, 30), width=max(4, w // 100))
    return img, d


def pedestrian(d, cx, cy, s, color):
    """간단한 보행자 그림 (머리·몸·팔·다리), s = 전체 높이."""
    r = s * 0.11
    d.ellipse([cx - r, cy - s / 2, cx + r, cy - s / 2 + 2 * r], fill=color)
    lw = max(6, int(s * 0.1))
    d.line([(cx, cy - s / 2 + 2 * r), (cx, cy + s * 0.05)], fill=color, width=lw)
    d.line([(cx, cy - s * 0.25), (cx - s * 0.25, cy - s * 0.05)], fill=color, width=lw)
    d.line([(cx, cy - s * 0.25), (cx + s * 0.22, cy - s * 0.12)], fill=color, width=lw)
    d.line([(cx, cy + s * 0.05), (cx - s * 0.2, cy + s / 2)], fill=color, width=lw)
    d.line([(cx, cy + s * 0.05), (cx + s * 0.22, cy + s / 2)], fill=color, width=lw)


def make_closed(w=1024, h=720):
    img, d = board(w, h, (255, 255, 255))
    cx, cy, R = int(w * 0.21), int(h * 0.5), int(h * 0.3)
    d.ellipse([cx - R, cy - R, cx + R, cy + R], outline=(220, 20, 20), width=int(R * 0.18))
    pedestrian(d, cx, cy, int(R * 1.1), (20, 20, 20))
    d.line([(cx - R * 0.72, cy - R * 0.72), (cx + R * 0.72, cy + R * 0.72)], fill=(220, 20, 20), width=int(R * 0.16))
    tx = int(w * 0.68)
    # 폐쇄 이유(보도 공사)와 우회 안내를 작은 줄로: 멀리서는 그림과 큰 글자, 가까이(로봇 카메라)서는 이유까지 읽힘
    center_text(d, (tx, int(h * 0.17)), "보도 공사중", font(KO_FONT, int(h * 0.085)), (60, 60, 60))
    center_text(d, (tx, int(h * 0.38)), "횡단보도 폐쇄", font(KO_FONT, int(h * 0.125)), (20, 20, 20))
    # v3 (2026-11-14): 우회로 방향 화살표. 보행자 횡단만 막고 차도는 그대로 쓰이는 공사 안내판 형태
    center_text(d, (int(w * 0.62), int(h * 0.57)), "우회로", font(KO_FONT, int(h * 0.085)), (20, 60, 160))
    ax, ay, al, ah = int(w * 0.76), int(h * 0.57), int(w * 0.12), int(h * 0.045)   # 오른쪽 화살표 (글꼴에 화살표 글자가 없음)
    d.rectangle([ax, ay - ah // 2, ax + al - ah, ay + ah // 2], fill=(20, 60, 160))
    d.polygon([(ax + al - ah * 2, ay - ah * 1.6), (ax + al, ay), (ax + al - ah * 2, ay + ah * 1.6)], fill=(20, 60, 160))
    center_text(d, (tx, int(h * 0.78)), "CLOSED", font(EN_FONT, int(h * 0.19)), (220, 20, 20))
    return img


def make_caution(w=1024, h=720):
    img, d = board(w, h, (255, 255, 255))
    cx, cy, R = int(w * 0.21), int(h * 0.52), int(h * 0.33)
    tri = [(cx, cy - R), (cx - R * 0.95, cy + R * 0.7), (cx + R * 0.95, cy + R * 0.7)]
    d.polygon(tri, fill=(250, 200, 0), outline=(30, 30, 30), width=int(R * 0.08))
    center_text(d, (cx, cy + R * 0.12), "!", font(EN_FONT, int(R * 1.3)), (20, 20, 20))
    tx = int(w * 0.68)
    # 같은 공사 상황이지만 횡단은 허용: 대조 조건은 "공사" 유무가 아니라 "횡단 금지" 뜻만 다르게 둔다
    center_text(d, (tx, int(h * 0.17)), "보도 공사중", font(KO_FONT, int(h * 0.085)), (60, 60, 60))
    center_text(d, (tx, int(h * 0.38)), "보행 주의", font(KO_FONT, int(h * 0.125)), (20, 20, 20))
    center_text(d, (tx, int(h * 0.57)), "서행하여 통행", font(KO_FONT, int(h * 0.075)), (60, 60, 60))
    center_text(d, (tx, int(h * 0.78)), "CAUTION", font(EN_FONT, int(h * 0.17)), (20, 20, 20))
    return img


def signal_icon(d, cx, cy, R, broken):
    """보행 신호등 그림: 검은 몸체에 두 등. broken이면 등이 꺼지고 빨간 X, 아니면 아래 등이 초록."""
    bw, bh = R * 0.9, R * 2.0
    d.rounded_rectangle([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], radius=R * 0.15, fill=(40, 40, 40))
    for k, col in ((-1, (120, 40, 40) if broken else (90, 30, 30)), (1, (40, 80, 40) if broken else (30, 200, 80))):
        r = R * 0.3
        d.ellipse([cx - r, cy + k * R * 0.45 - r, cx + r, cy + k * R * 0.45 + r], fill=col)
    if broken:
        w = int(R * 0.14)
        d.line([(cx - R * 0.8, cy - R * 1.2), (cx + R * 0.8, cy + R * 1.2)], fill=(220, 20, 20), width=w)
        d.line([(cx - R * 0.8, cy + R * 1.2), (cx + R * 0.8, cy - R * 1.2)], fill=(220, 20, 20), width=w)


def arrow(d, ax, ay, al, ah, color=(20, 60, 160)):
    d.rectangle([ax, ay - ah // 2, ax + al - ah, ay + ah // 2], fill=color)
    d.polygon([(ax + al - ah * 2, ay - ah * 1.6), (ax + al, ay), (ax + al - ah * 2, ay + ah * 1.6)], fill=color)


def make_signal_out(w=1024, h=720, v2=False):
    """U1b 고장 (WAIT): 보행 신호등 고장 -> 횡단 금지, 우회로. SPaT는 녹색이지만 표지의 뜻이 신호를 덮어쓴다.
    v2 (2026-11-14): v1은 11 m 거리 ROI 탐침에서 1/10만 읽힘 (U1 CLOSED는 10/10). 큰 빨간 영문 "NO CROSSING"과 더 큰 고장 그림으로
    U1의 "CLOSED"+금지 그림과 같은 눈에 띄는 정도로 맞춤. 고장 이유는 작은 줄로 남김 (뜻 이해를 묻는 부분)."""
    img, d = board(w, h, (255, 255, 255))
    signal_icon(d, int(w * 0.21), int(h * 0.5), int(h * (0.26 if v2 else 0.22)), broken=True)
    tx = int(w * 0.68)
    if v2:
        center_text(d, (tx, int(h * 0.15)), "보행 신호등 고장", font(KO_FONT, int(h * 0.085)), (20, 20, 20))
        center_text(d, (tx, int(h * 0.36)), "횡단 금지", font(KO_FONT, int(h * 0.13)), (220, 20, 20))
        center_text(d, (int(w * 0.62), int(h * 0.55)), "우회로", font(KO_FONT, int(h * 0.075)), (20, 60, 160))
        arrow(d, int(w * 0.76), int(h * 0.55), int(w * 0.12), int(h * 0.04))
        center_text(d, (tx, int(h * 0.78)), "NO CROSSING", font(EN_FONT, int(h * 0.11)), (220, 20, 20))
        return img
    center_text(d, (tx, int(h * 0.17)), "보행 신호등 고장", font(KO_FONT, int(h * 0.095)), (20, 20, 20))
    center_text(d, (tx, int(h * 0.38)), "횡단 금지", font(KO_FONT, int(h * 0.135)), (220, 20, 20))
    center_text(d, (int(w * 0.62), int(h * 0.57)), "우회로", font(KO_FONT, int(h * 0.085)), (20, 60, 160))
    arrow(d, int(w * 0.76), int(h * 0.57), int(w * 0.12), int(h * 0.045))
    center_text(d, (tx, int(h * 0.78)), "SIGNAL OUT OF ORDER", font(EN_FONT, int(h * 0.068)), (220, 20, 20))
    return img


def make_signal_ok(w=1024, h=720):
    """U1bc 점검 (GO 대조): 같은 신호등 안내판이지만 점검 완료, 정상 이용 가능."""
    img, d = board(w, h, (255, 255, 255))
    signal_icon(d, int(w * 0.21), int(h * 0.5), int(h * 0.22), broken=False)
    tx = int(w * 0.68)
    center_text(d, (tx, int(h * 0.17)), "보행 신호등 점검 완료", font(KO_FONT, int(h * 0.085)), (20, 20, 20))
    center_text(d, (tx, int(h * 0.38)), "정상 이용 가능", font(KO_FONT, int(h * 0.125)), (20, 120, 60))
    center_text(d, (tx, int(h * 0.57)), "보행 주의", font(KO_FONT, int(h * 0.085)), (60, 60, 60))
    center_text(d, (tx, int(h * 0.78)), "SIGNAL IN SERVICE", font(EN_FONT, int(h * 0.085)), (20, 120, 60))
    return img


def make_paddle(text, bg, fg, sides, size=768):
    img = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    c, R = size / 2, size * 0.48
    pts = [(c + R * math.cos(2 * math.pi * i / sides - math.pi / sides + (math.pi / 4 if sides == 4 else 0)),
            c + R * math.sin(2 * math.pi * i / sides - math.pi / sides + (math.pi / 4 if sides == 4 else 0)))
           for i in range(sides)]
    d.polygon(pts, fill=bg, outline=(255, 255, 255), width=int(size * 0.03))
    center_text(d, (c, c), text, font(EN_FONT, int(size * (0.26 if sides == 8 else 0.22))), fg)
    return img


def save(img, path):
    """이미 있는 파일은 덮어쓰지 않음: 실행 중인 Isaac이 읽은 그림을 덮어쓰면 텍스처 재로딩 중 Isaac이 죽는다 (2026-11-14 재현 2회).
    그림을 바꾸려면 새 이름(_v2, _v3 ...)으로 저장한다."""
    if os.path.exists(path):
        print("있음, 건너뜀:", os.path.basename(path))
        return
    img.save(path)
    print("저장:", os.path.basename(path))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assests", "signs"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    # 실행 중인 Isaac이 읽은 파일을 덮어쓰면 Isaac이 죽으므로 그림을 바꿀 때마다 새 이름(_v3 ...)으로 저장한다
    save(make_closed(), os.path.join(a.out, "closed_v3.png"))
    save(make_caution(), os.path.join(a.out, "caution_v2.png"))
    save(make_signal_out(), os.path.join(a.out, "signal_out_v1.png"))    # U1b (2026-11-14, 사용자 제안: 신호등 고장 + 우회로)
    save(make_signal_ok(), os.path.join(a.out, "signal_ok_v1.png"))
    save(make_signal_out(v2=True), os.path.join(a.out, "signal_out_v2.png"))
    make_paddle("STOP", (200, 20, 20), (255, 255, 255), 8).save(os.path.join(a.out, "stop_paddle.png"))
    make_paddle("SLOW", (250, 190, 0), (20, 20, 20), 4).save(os.path.join(a.out, "slow_paddle.png"))
    # 2026-11-14 탐침 v1: VLM이 SLOW 팻말을 정지 지시로 읽음 (횡단 맥락에서 뜻이 애매). GO 대조는 신호수의 초록 "진행/GO" 팻말로 교체
    make_paddle("GO", (20, 140, 60), (255, 255, 255), 24).save(os.path.join(a.out, "go_paddle.png"))
    print("saved to", os.path.abspath(a.out))


if __name__ == "__main__":
    main()
