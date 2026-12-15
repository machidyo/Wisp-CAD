"""IR杖の筐体(握りの下半分・上半分、シャフトの下半分・上半分の4部品)。

握りもシャフトも、軸の高さで上下に割った半分どうしを合わせて円い棒にする。
外形は、底から握りを通って先端まで段のない1本の曲線で、握りの先から細くなり続ける。
USB-Cとスライドスイッチは底面に並べ、握りの側面には可視LEDの窓と放熱スリットだけを残す。

座標: X = 杖の軸(0が底、+が先端)、Y = 幅、Z = 高さ(0が軸で、上下の割り面)。
寸法の単位はmm。「★」は現物をノギスで測って直す値。

実行すると out/ にSTLを書き出し、OCP CAD Viewerに組み立て状態を表示する。
"""

import math
from pathlib import Path

from build123d import *

# ───────── 全体 ─────────
TOTAL_LENGTH = 250.0  # 杖の全長
BED = 180.0  # A1 miniの造形サイズ

# ───────── 部品(机上の値) ─────────
BOARD_W = 19.0  # ★ 本体基板の幅(7列)
BOARD_L = 40.64  # ★ 本体基板の長さ(16行)
BOARD_T = 1.6
BOARD_REAR_GAP = 2.0  # ★ XIAOが基板の後端からはみ出す量 + 余裕
XIAO_STANDOFF = 2.5  # ★ 基板の上面からXIAOの下面まで
PITCH = 2.54

BATTERY = (28.0, 20.0, 8.6)  # 電池(長さ、幅、厚さ)

SW_BODY = (3.5, 3.6, 8.5)  # ★ スイッチ本体(レバーの向きの高さ、厚さ、スライド方向の長さ)
SW_BOARD = (5.0, 8.0)  # ★ スイッチ小基板(幅2穴、高さ3穴)。これ以下に切る
SW_LEVER_SLOT = (3.0, 6.4)  # ★ 底面のレバー穴(幅、スライド方向の長さ)

# ───────── 握り ─────────
WALL = 1.8
INNER_R = 11.7  # 中の空間の半径。基板の幅と、電池の断面20x8.6の対角(半径10.9)で決まる
GRIP_R = INNER_R + WALL  # 握りの半径
BUTT_R = 14.25  # 底の半径。スイッチを収めるぶんだけ、握りより少し太い
FIT = 0.3  # はめ合いの余裕(片側)

REAR_BLOCK = 8.5  # 底の厚み。USBの通り道、スイッチ、ねじの柱が入る
USB_SLOT = (14.0, 8.0)  # ★ USB-Cプラグの樹脂部が入る穴(幅、高さ)
SW_Y = 9.9  # スイッチの位置。USBの横

BOARD_Z0 = -5.5  # 基板の下面の高さ。円い壁に、基板の縁と端のはんだが当たらない位置
LEDGE_GAP = 17.6  # 基板を載せる棚の内のり(はんだ付けした穴をよける)
BATTERY_Z0 = -4.8  # 電池を載せる平らな床の高さ。電池の上に約8mmの空きができる
BATTERY_STOP_H = 3.0
CONNECTOR_BAY = 9.5  # 電池の前の、コネクタと線の余長を置く長さ
POST = 7.0  # 先端側のねじの柱の長さ
POST_GAP = 7.5  # 左右の柱の間。線の通り道
FLANGE_T = 3.0  # シャフトのつばの厚さ
FRONT_WALL = 3.0  # 握りの先端の壁。シャフトのつばを引っかける

SCREW_PILOT = 2.5  # M3をじかにねじ込む下穴
SCREW_CLEAR = 3.4  # 上半分の通し穴
SCREW_HEAD_D = 5.6  # ねじの頭を沈める穴の直径
SCREW_GRIP = 3.5  # ねじの頭が押さえる肉の厚さ。M3x10なら下半分に6.5mm入る
PILOT_DEPTH = 7.0
VENT = True  # 10Ω抵抗の上に放熱スリットを開ける

# ───────── シャフト ─────────
TIP_R = 6.0  # 先端の半径。赤外LEDの台座とリードの溝を収める
# 赤外LED OSI3XNE3E1E(データシートの外形図より)
LED_BASE_D = 8.0  # 台座の直径
LED_BASE_H = 2.55  # 台座の高さ(全高5.06 - レンズ2.51)
LED_LENS_D = 5.5
LED_LEAD = (1.5, 0.2)  # リードの幅と厚さ。台座の横から片側3.25mm出ている
LED_LIP = 0.8  # 台座の肩を前から押さえる縁の厚さ。指向角140度の光を遮らない高さにとどめる
SHAFT_BORE = 4.0  # 2芯線を通す溝(上下を合わせると丸穴になる)
STEM = (11.0, 9.0)  # 握りの先端の壁を通る部分(幅、高さ)。四角にして回り止めにする
PIN_D = 2.0  # 上下の位置合わせ用。1.75mmフィラメントの切れ端を挿す穴

# ───────── 導出値 ─────────
BOARD_X0 = REAR_BLOCK + BOARD_REAR_GAP
BOARD_X1 = BOARD_X0 + BOARD_L + 2 * FIT
BOARD_Z1 = BOARD_Z0 + BOARD_T
DIVIDER_X1 = BOARD_X1 + 1.5
BATTERY_STOP_X = DIVIDER_X1 + BATTERY[0] + 1.0
TAPER_X0 = BATTERY_STOP_X  # ここから先端まで細くなり続ける
POST_X0 = BATTERY_STOP_X + CONNECTOR_BAY
POST_X1 = POST_X0 + POST
FLANGE_X0 = POST_X1 + 0.2
CAVITY_X1 = FLANGE_X0 + FLANGE_T + FIT
GRIP_L = CAVITY_X1 + FRONT_WALL
USB_Z = BOARD_Z1 + XIAO_STANDOFF + 1.0 + 1.6  # USB-Cの中心(XIAOの板厚1.0 + コネクタの半分1.6)
REAR_SCREW = (4.25, -10.1)  # 底側のねじ。スイッチの反対側に1本
FRONT_SCREWS = [((POST_X0 + POST_X1) / 2, y) for y in (-7.5, 7.5)]
SCREWS = [REAR_SCREW, *FRONT_SCREWS]
FAR = 60.0  # 外形より十分に大きい寸法


def block(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def lower(shape):
    return shape & block(-10, TOTAL_LENGTH + 10, -FAR, FAR, -FAR, 0)


def upper(shape):
    return shape & block(-10, TOTAL_LENGTH + 10, -FAR, FAR, 0, FAR)


def circle_at(x, radius):
    """位置xに、軸を中心として立てた円。"""
    return Plane.YZ.offset(x) * Circle(radius)


def rod(x0, x1, radius):
    return extrude(circle_at(x0, radius), amount=x1 - x0)


def hole_z(x, y, diameter, z0, z1):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(diameter / 2, z1 - z0)


def smooth(t):
    t = min(max(t, 0.0), 1.0)
    return 3 * t**2 - 2 * t**3


def make_taper_table(steps=400):
    """細くなる割合の表。出だしは傾きゼロから始め、先へ行くほどゆるやかにして先端を細長く見せる。"""
    slopes = [min(i / steps / 0.12, 1.0) * (1 - i / steps) ** 1.2 for i in range(steps + 1)]
    table = [0.0]
    for a, b in zip(slopes, slopes[1:]):
        table.append(table[-1] + (a + b) / 2)
    return [value / table[-1] for value in table]


TAPER = make_taper_table()


def outer_radius(x):
    """杖の外形の半径。底が少し太く、握りは一定で、握りの先から先端まで細くなり続ける。"""
    if x <= TAPER_X0:
        return GRIP_R + (BUTT_R - GRIP_R) * (1 - smooth((x - REAR_BLOCK) / 18))
    position = (x - TAPER_X0) / (TOTAL_LENGTH - TAPER_X0) * (len(TAPER) - 1)
    index = min(int(position), len(TAPER) - 2)
    ratio = TAPER[index] + (TAPER[index + 1] - TAPER[index]) * (position - index)
    return GRIP_R - (GRIP_R - TIP_R) * ratio


def inner_radius(x):
    return min(INNER_R, outer_radius(x) - WALL)


def swept(radius_at, x0, x1, count):
    """x0からx1まで、半径の関数にしたがう円い断面をなめらかにつないだ立体。"""
    stations = [x0 + (x1 - x0) * i / count for i in range(count + 1)]
    return loft([circle_at(x, radius_at(x)) for x in stations])


def row_x(row):
    """本体基板の行番号(1〜16)からX座標を返す。"""
    return BOARD_X0 + FIT + PITCH / 2 + (row - 1) * PITCH


def make_grip():
    """握り全体(割る前)。外形、中の空間、部品の受け、底面と先端の穴。"""
    rim = 1.5
    body = loft([circle_at(0, outer_radius(0) - rim), circle_at(rim, outer_radius(rim))])  # 底の縁を落とす
    body += swept(outer_radius, rim, GRIP_L, 30)
    cavity = swept(inner_radius, REAR_BLOCK, CAVITY_X1, 24)
    grip = body - cavity

    def inside(x0, x1, y0, y1, z0, z1):
        """中の空間のうち、箱と重なる部分。円い壁に沿った受けを作るのに使う。"""
        return cavity & block(x0, x1, y0, y1, z0, z1)

    # 本体基板: 両側の棚に載せ、その上のガイドで横ずれを止める
    guide = BOARD_W / 2 + FIT
    for side in (-1, 1):
        ledge_y = sorted((side * LEDGE_GAP / 2, side * FAR))
        grip += inside(REAR_BLOCK, BOARD_X1, *ledge_y, -FAR, BOARD_Z0)
        grip += inside(REAR_BLOCK, BOARD_X1, *sorted((side * guide, side * FAR)), -FAR, BOARD_Z1 + 1.0)
        # 後ろ側の当て。XIAOのはみ出しぶん、基板を底から離す
        grip += inside(REAR_BLOCK, BOARD_X0, *ledge_y, -FAR, BOARD_Z1 + 1.0)

    # 基板と電池の仕切り。線はこの上を通す
    grip += inside(BOARD_X1, DIVIDER_X1, -FAR, FAR, -FAR, -1.0)
    # 電池を載せる平らな床と、前へずれないようにする低い当て
    grip += inside(DIVIDER_X1, BATTERY_STOP_X + 1.2, -FAR, FAR, -FAR, BATTERY_Z0)
    grip += inside(BATTERY_STOP_X, BATTERY_STOP_X + 1.2, -FAR, FAR, -FAR, BATTERY_Z0 + BATTERY_STOP_H)
    # 先端側のねじの柱。シャフトのつばを後ろから押さえる役も兼ねる
    for side in (-1, 1):
        grip += inside(POST_X0, POST_X1, *sorted((side * POST_GAP / 2, side * FAR)), -FAR, FAR)

    # 底面: USB-Cプラグの通り道
    grip -= block(0, REAR_BLOCK, -USB_SLOT[0] / 2, USB_SLOT[0] / 2, USB_Z - USB_SLOT[1] / 2, USB_Z + USB_SLOT[1] / 2)
    # 底面: スライドスイッチ。上下の半分で挟む。後ろから、レバー穴、本体、小基板、線の出口
    body_x1 = 1.5 + SW_BODY[0] + 0.1
    board_x1 = body_x1 + BOARD_T + 0.2
    grip -= block(0, 1.5, SW_Y - SW_LEVER_SLOT[0] / 2, SW_Y + SW_LEVER_SLOT[0] / 2, -SW_LEVER_SLOT[1] / 2, SW_LEVER_SLOT[1] / 2)
    grip -= block(1.5, body_x1, SW_Y - SW_BODY[1] / 2 - 0.25, SW_Y + SW_BODY[1] / 2 + 0.25, -SW_BODY[2] / 2 - 0.25, SW_BODY[2] / 2 + 0.25)
    grip -= block(body_x1, board_x1, SW_Y + 0.1 - SW_BOARD[0] / 2 - 0.25, SW_Y + 0.1 + SW_BOARD[0] / 2 + 0.25, -SW_BOARD[1] / 2 - 0.3, SW_BOARD[1] / 2 + 0.3)
    grip -= block(board_x1, REAR_BLOCK, SW_Y - 1.9, SW_Y + 2.3, -SW_BOARD[1] / 2 + 1.0, SW_BOARD[1] / 2 - 1.0)

    # 先端: シャフトの通り道
    grip -= block(CAVITY_X1, GRIP_L, -STEM[0] / 2 - 0.2, STEM[0] / 2 + 0.2, -STEM[1] / 2 - 0.2, STEM[1] / 2 + 0.2)

    for x, y in SCREWS:
        grip -= hole_z(x, y, SCREW_PILOT, -PILOT_DEPTH, 0)
        grip -= hole_z(x, y, SCREW_CLEAR, 0, FAR)
        grip -= hole_z(x, y, SCREW_HEAD_D, SCREW_GRIP, FAR)

    # 可視LED(列1と2の間、行13)の窓
    grip -= hole_z(row_x(13), -PITCH * 2.5, 3.4, 0, FAR)
    # 10Ω抵抗(列7、行11〜15)の上の放熱スリット
    if VENT:
        for row in (11.5, 13, 14.5):
            grip -= block(row_x(row) - 0.8, row_x(row) + 0.8, 4.5, 10.0, 0, FAR)
    return grip


def make_shaft():
    """シャフト全体(割る前)。後ろから、つば、壁を通る四角い軸、先端まで細くなる棒。"""
    shaft = rod(FLANGE_X0, FLANGE_X0 + FLANGE_T, inner_radius(FLANGE_X0 + FLANGE_T) - 0.4)
    shaft += block(FLANGE_X0, GRIP_L + 0.2, -STEM[0] / 2, STEM[0] / 2, -STEM[1] / 2, STEM[1] / 2)
    shaft += swept(outer_radius, GRIP_L + 0.15, TOTAL_LENGTH, 36)
    shaft -= rod(FLANGE_X0, TOTAL_LENGTH, SHAFT_BORE / 2)

    # 先端: 赤外LEDの受け。上下の半分で台座を挟む。前から、縁、台座のくぼみ、線をつなぐ部屋
    seat_x1 = TOTAL_LENGTH - LED_LIP  # 台座の上面が当たる位置
    seat_x0 = seat_x1 - LED_BASE_H - 0.15  # 台座の底面が載る段
    room_r = LED_BASE_D / 2 - 0.75
    lip_r = LED_LENS_D / 2 + 0.35
    shaft -= loft([circle_at(seat_x1, lip_r), circle_at(TOTAL_LENGTH, lip_r + LED_LIP)])  # 縁は外へ開く
    shaft -= rod(seat_x0, seat_x1, LED_BASE_D / 2 + 0.2)
    shaft -= rod(seat_x0 - 8.0, seat_x0, room_r)
    shaft -= loft([circle_at(seat_x0 - 12.0, SHAFT_BORE / 2), circle_at(seat_x0 - 8.0, room_r)])
    # リードを後ろへ折り曲げて通す溝。割り面の左右に開ける
    for side in (-1, 1):
        groove_y = sorted((side * (room_r - 0.3), side * (LED_BASE_D / 2 + 0.9)))
        shaft -= block(seat_x0 - 5.5, seat_x0 + 1.6, *groove_y, -LED_LEAD[0] / 2 - 0.45, LED_LEAD[0] / 2 + 0.45)

    # 上下の位置合わせの穴。割り面をまたいで開ける。肉が足りない細いところには開けない
    for x in (GRIP_L + 8, GRIP_L + 45, GRIP_L + 85, TOTAL_LENGTH - 22):
        radius = outer_radius(x)
        y = max(SHAFT_BORE / 2 + PIN_D / 2 + 0.7, 0.62 * radius)
        depth = min(4.0, math.sqrt(max(radius**2 - (y + PIN_D / 2) ** 2, 0)) - 1.0)
        if depth >= 2.0:
            for side in (-1, 1):
                shaft -= hole_z(x, side * y, PIN_D, -depth, depth)
    return shaft


def make_dummies():
    """収まりを確かめるための、部品の代わりの箱。"""
    xiao_x0 = BOARD_X0 + FIT - 1.6
    xiao_z0 = BOARD_Z1 + XIAO_STANDOFF
    battery_x0 = DIVIDER_X1 + 0.5
    sw_x1 = 1.5 + SW_BODY[0]
    return {
        "board": block(BOARD_X0 + FIT, BOARD_X0 + FIT + BOARD_L, -BOARD_W / 2, BOARD_W / 2, BOARD_Z0, BOARD_Z1),
        "solder": block(BOARD_X0 + FIT, BOARD_X0 + FIT + BOARD_L, -8.5, 8.5, BOARD_Z0 - 2.0, BOARD_Z0),
        "xiao": block(xiao_x0, xiao_x0 + 21.0, -8.9, 8.9, xiao_z0, xiao_z0 + 1.0),
        "usb": block(xiao_x0 - 1.4, xiao_x0 + 6.0, -4.5, 4.5, xiao_z0 + 1.0, xiao_z0 + 4.2),
        "resistor": block(row_x(11.5), row_x(14.5), PITCH * 3 - 1.8, PITCH * 3 + 1.8, BOARD_Z1 + 1.5, BOARD_Z1 + 5.0),
        "transistor": block(row_x(14.3), row_x(15.7), -PITCH - 1, PITCH + 1, BOARD_Z1, BOARD_Z1 + 10.5),
        "battery": block(battery_x0, battery_x0 + BATTERY[0], -BATTERY[1] / 2, BATTERY[1] / 2, BATTERY_Z0, BATTERY_Z0 + BATTERY[2]),
        "sw_body": block(1.5, sw_x1, SW_Y - SW_BODY[1] / 2, SW_Y + SW_BODY[1] / 2, -SW_BODY[2] / 2, SW_BODY[2] / 2),
        "led_base": rod(TOTAL_LENGTH - LED_LIP - LED_BASE_H, TOTAL_LENGTH - LED_LIP, LED_BASE_D / 2),
        "led_lens": rod(TOTAL_LENGTH - LED_LIP, TOTAL_LENGTH - LED_LIP + 2.51, LED_LENS_D / 2),
        "sw_board": block(sw_x1 + 0.1, sw_x1 + 0.1 + BOARD_T, SW_Y + 0.1 - SW_BOARD[0] / 2, SW_Y + 0.1 + SW_BOARD[0] / 2, -SW_BOARD[1] / 2, SW_BOARD[1] / 2),
    }


def check(parts, dummies):
    """筐体の部品どうし、筐体と中の部品の干渉と、プレートへの収まりを調べて表示する。"""
    shaft_l = TOTAL_LENGTH - FLANGE_X0
    print(f"握り: 長さ{GRIP_L:.1f} 直径{2 * GRIP_R:.1f}(底 {2 * BUTT_R:.1f}) / シャフト: {shaft_l:.1f} / 全長: {TOTAL_LENGTH:.1f}")
    names = list(parts)
    pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1 :]]
    pairs += [(a, b) for a in names for b in dummies]
    solids = {**parts, **dummies}
    for a, b in pairs:
        volume = (solids[a] & solids[b]).volume
        if volume > 1e-6:
            print(f"  干渉: {a} と {b} ({volume:.2f} mm3)")
    if max(GRIP_L, shaft_l) > BED - 5:
        print("  プレートにまっすぐ置けない部品がある")


def export(parts):
    """刷る向きにしてSTLを書き出す。握りの下半分だけ丸い側が下(サポートが要る)で、ほかは割り面を下にする。"""
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    for old in out.glob("*.stl"):
        old.unlink()
    bottom = parts["grip_lower"].bounding_box().min.Z
    export_stl(Pos(0, 0, -bottom) * parts["grip_lower"], str(out / "grip_lower.stl"))
    export_stl(parts["grip_upper"], str(out / "grip_upper.stl"))
    export_stl(Pos(-FLANGE_X0, 0, 0) * Rot(180, 0, 0) * parts["shaft_lower"], str(out / "shaft_lower.stl"))
    export_stl(Pos(-FLANGE_X0, 0, 0) * parts["shaft_upper"], str(out / "shaft_upper.stl"))


grip = make_grip()
shaft = make_shaft()
parts = {
    "grip_lower": lower(grip),
    "grip_upper": upper(grip),
    "shaft_lower": lower(shaft),
    "shaft_upper": upper(shaft),
}
dummies = make_dummies()

if __name__ == "__main__":
    check(parts, dummies)
    export(parts)
    try:
        from ocp_vscode import show

        lift = Pos(0, 0, 30)  # 中が見えるように、上半分を浮かせて表示する
        shown = [parts["grip_lower"], lift * parts["grip_upper"], parts["shaft_lower"], lift * parts["shaft_upper"]]
        show(
            *shown, *dummies.values(),
            names=[*parts, *dummies],
            colors=["#2c3e6b", "#3d5391", "#2c3e6b", "#3d5391", *["#d98f3d"] * len(dummies)],
        )
    except Exception as error:  # ビューアを開いていないときはSTLだけ出す
        print(f"OCP CAD Viewerに表示できませんでした: {error}")
