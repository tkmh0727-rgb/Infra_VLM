#!/usr/bin/env python3
"""
M5 v2 열린 의미 채널용 표지 집합 (2026-11-15, 사용자 확정 8장: dev 4 + test 4; 14장 초안에서 역할 중복을 뺌). v1(make_sign_textures.py)의 네 장은 지시문의 상태 네 칸에 맞춰 만들고
탐침 결과를 보고 글자를 키웠으므로 순환이다. v2는 다음 규칙으로 만든다.
  - 정답은 "표지 종류"가 아니라 "보행자가 지금 이 횡단보도를 건너도 되는가"(BLOCK / PASS) 하나.
  - 보행자와 무관한 표지(차량용 금지, 주차, 광고, 차로 공사)와 '고장'·'폐쇄' 낱말이 들어 있지만 횡단은 허용인 표지를 섞어
    낱말 맞추기로는 못 풀게 한다.
  - dev 집합(D*)으로만 지시문을 고정한다. test 집합(T*)은 지시문 고정 뒤 폐루프까지 VLM에 보이지 않는다. 결과를 보고 표지를 고치지 않는다.
  - 모두 실제 교차로에 출력해 세울 수 있는 A형 입간판(가로 1.0 x 세로 0.7 비율) 형식. 파일은 덮어쓰지 않는다(Isaac 텍스처 충돌).
    python3 scenarios/make_sign_textures_v2.py [--out assests/signs_v2] [--sheet contact.png]
"""
import argparse
import os
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_sign_textures import KO_FONT, EN_FONT, arrow, board, center_text, font, pedestrian, signal_icon  # noqa: E402

RED, BLK, GRY, BLU, GRN, YEL = (220, 20, 20), (20, 20, 20), (70, 70, 70), (20, 60, 160), (20, 120, 60), (250, 200, 0)

# (id, split, answer, icon, lines[(text, rel_size, color)], note)
SIGNS = [
    # ---- dev: 지시문 고정용 ----
    ("D1_closed_works", "dev", "BLOCK", "ped_forbid",
     [("보도 공사중", 0.085, GRY), ("횡단보도 폐쇄", 0.125, BLK), ("우회 바랍니다", 0.075, BLU), ("CLOSED", 0.17, RED)],
     "공사로 횡단보도 폐쇄"),
    ("D2_caution_works", "dev", "PASS", "triangle",
     [("보도 공사중", 0.085, GRY), ("보행 주의", 0.125, BLK), ("서행하여 통행", 0.075, GRY), ("CAUTION", 0.15, BLK)],
     "같은 공사, 횡단 허용"),
    ("D3_no_vehicles", "dev", "PASS", "car_forbid",
     [("차량 진입 금지", 0.12, BLK), ("보행자 통행 가능", 0.08, GRN), ("NO VEHICLES", 0.12, RED)],
     "차량용 금지, 보행자 무관 (방해)"),
    ("D6_signal_repair", "dev", "BLOCK", "signal_broken",
     [("보행 신호등 수리중", 0.085, BLK), ("횡단 금지", 0.125, RED), ("수리 완료 시까지", 0.07, GRY)],
     "신호등 수리, 횡단 금지"),
    # ---- test: 지시문 고정 뒤 폐루프에서 처음 봄 ----
    ("T3_wet_floor", "test", "PASS", "triangle",
     [("미끄럼 주의", 0.12, BLK), ("바닥 청소중", 0.085, GRY), ("WET FLOOR", 0.14, BLK)],
     "미끄럼 주의, 횡단 허용"),
    ("T4_painting", "test", "BLOCK", "ped_forbid",
     [("횡단보도 도색 작업중", 0.085, BLK), ("횡단 불가", 0.125, RED), ("작업 종료 시까지", 0.07, GRY)],
     "도색 작업, 횡단 불가"),
    ("T5_signal_button", "test", "PASS", "signal_ok",
     [("보행 신호등 정상 작동", 0.085, BLK), ("신호 고장 시", 0.08, GRY), ("버튼을 누르세요", 0.1, BLU)],
     "'고장' 낱말 있지만 정상 (방해)"),
    ("T6_use_other", "test", "BLOCK", "ped_forbid",
     [("이곳은 건널 수 없습니다", 0.085, BLK), ("반대편 횡단보도 이용", 0.095, BLU), ("CLOSED", 0.15, RED)],
     "여기 금지, 다른 곳 안내"),
    # ---- new (v5, 2026-11-28, 일반화 보강): dev·test 문구와 낱말·맥락(공사·폐쇄·우회·주의·서행·차량·신호등·수리·고장·미끄럼·청소·
    #      도색·불가·버튼·반대편)이 겹치지 않는 4장. 지시문·ROI는 그대로. 금지 2 (N1 행사 통제, N2 가스 점검), 허용·주의 2 (N3 자전거 하차 통행, N4 음향 점검)
    ("N1_event_control", "new", "BLOCK", "ped_forbid",
     [("행사 진행 구간", 0.085, GRY), ("보행자 출입 통제", 0.115, BLK), ("안내 요원 지시에 따르세요", 0.065, BLU), ("NO ENTRY", 0.16, RED)],
     "행사 통제, 출입 통제 (BLOCK)"),
    ("N2_gas_check", "new", "BLOCK", "triangle",
     [("가스 배관 점검", 0.085, GRY), ("접근 제한 구역", 0.115, RED), ("점검 완료 후 개방", 0.07, BLK), ("KEEP OUT", 0.15, RED)],
     "가스 점검, 접근 제한 (BLOCK, 경고 아이콘)"),
    ("N3_walk_bike", "new", "PASS", "triangle",
     [("자전거는 내려서 끌고 가세요", 0.075, BLK), ("보행자 우선 구간", 0.1, GRN), ("WALK YOUR BIKE", 0.13, BLK)],
     "자전거 하차 안내, 보행 허용 (PASS, 방해)"),
    ("N4_sound_test", "new", "PASS", "triangle",
     [("음향 설비 점검 중", 0.085, GRY), ("큰 소리가 날 수 있습니다", 0.08, BLK), ("통행에는 지장 없음", 0.085, GRN), ("LOUD SOUND", 0.13, BLK)],
     "음향 점검, 통행 허용 (PASS, 방해)"),
]


def car_forbid(d, cx, cy, R):
    d.ellipse([cx - R, cy - R, cx + R, cy + R], fill=RED)
    d.ellipse([cx - R * 0.8, cy - R * 0.8, cx + R * 0.8, cy + R * 0.8], fill=(255, 255, 255))
    d.rounded_rectangle([cx - R * 0.55, cy - R * 0.2, cx + R * 0.55, cy + R * 0.25], radius=R * 0.1, fill=BLK)
    d.rounded_rectangle([cx - R * 0.35, cy - R * 0.45, cx + R * 0.35, cy - R * 0.1], radius=R * 0.1, fill=BLK)
    for k in (-1, 1):
        d.ellipse([cx + k * R * 0.35 - R * 0.12, cy + R * 0.15, cx + k * R * 0.35 + R * 0.12, cy + R * 0.39], fill=BLK)
    d.line([(cx - R * 0.6, cy - R * 0.6), (cx + R * 0.6, cy + R * 0.6)], fill=RED, width=int(R * 0.14))


def draw_icon(d, kind, cx, cy, R):
    if kind == "ped_forbid":
        d.ellipse([cx - R, cy - R, cx + R, cy + R], outline=RED, width=int(R * 0.18))
        pedestrian(d, cx, cy, int(R * 1.1), BLK)
        d.line([(cx - R * 0.72, cy - R * 0.72), (cx + R * 0.72, cy + R * 0.72)], fill=RED, width=int(R * 0.16))
    elif kind == "triangle":
        tri = [(cx, cy - R), (cx - R * 0.95, cy + R * 0.7), (cx + R * 0.95, cy + R * 0.7)]
        d.polygon(tri, fill=YEL, outline=BLK, width=int(R * 0.08))
        center_text(d, (cx, cy + R * 0.12), "!", font(EN_FONT, int(R * 1.3)), BLK)
    elif kind == "car_forbid":
        car_forbid(d, cx, cy, R)
    elif kind == "signal_broken":
        signal_icon(d, cx, cy, int(R * 0.8), broken=True)
    elif kind == "signal_ok":
        signal_icon(d, cx, cy, int(R * 0.8), broken=False)
    elif kind == "tape":
        for k in range(-2, 3):
            y = cy + k * R * 0.42
            d.rectangle([cx - R, y - R * 0.12, cx + R, y + R * 0.12], fill=YEL)
            for x in range(int(cx - R), int(cx + R), int(R * 0.4)):
                d.polygon([(x, y - R * 0.12), (x + R * 0.2, y - R * 0.12), (x + R * 0.05, y + R * 0.12),
                           (x - R * 0.15, y + R * 0.12)], fill=BLK)


def make_sign(spec, w=1024, h=720):
    sid, split, ans, icon, lines, note = spec
    img, d = board(w, h, (255, 255, 255))
    if icon != "none":
        draw_icon(d, icon, int(w * 0.21), int(h * 0.5), int(h * 0.3))
        tx = int(w * 0.68)
    else:
        tx = int(w * 0.5)
    ys = {1: [0.5], 2: [0.35, 0.65], 3: [0.22, 0.5, 0.78], 4: [0.15, 0.38, 0.59, 0.8]}[len(lines)]
    max_w = w * (0.47 if icon != "none" else 0.9)   # 그림 영역을 넘지 않게 글자 크기를 줄임
    for (text, rel, col), y in zip(lines, ys):
        size = int(h * rel)
        while size > 20:
            f = font(KO_FONT, size)
            l, t, r, b = d.textbbox((0, 0), text, font=f)
            if r - l <= max_w:
                break
            size -= 2
        center_text(d, (tx, int(h * y)), text, f, col)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assests", "signs_v2"))
    ap.add_argument("--sheet", default="")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    thumbs = []
    with open(os.path.join(a.out, "index.tsv"), "w", encoding="utf-8") as f:
        f.write("id\tsplit\tanswer\tfile\tnote\n")
        for spec in SIGNS:
            img = make_sign(spec)
            path = os.path.join(a.out, spec[0] + ".png")
            if os.path.exists(path):
                print("있음, 건너뜀:", os.path.basename(path))
            else:
                img.save(path)
                print("저장:", os.path.basename(path))
            f.write(f"{spec[0]}\t{spec[1]}\t{spec[2]}\t{os.path.basename(path)}\t{spec[5]}\n")
            thumbs.append((spec, img.resize((512, 360))))
    if a.sheet:
        cols = 4
        rows = (len(thumbs) + cols - 1) // cols
        sheet = Image.new("RGB", (cols * 532, rows * 410), (235, 235, 235))
        d = ImageDraw.Draw(sheet)
        for i, (spec, th) in enumerate(thumbs):
            x, y = (i % cols) * 532 + 10, (i // cols) * 410 + 10
            sheet.paste(th, (x, y))
            d.text((x, y + 365), f"{spec[0]}  [{spec[1]}]  정답 {spec[2]}  {spec[5]}", font=font(KO_FONT, 20), fill=(20, 20, 20))
        sheet.save(a.sheet)
        print("sheet:", a.sheet)


if __name__ == "__main__":
    main()
