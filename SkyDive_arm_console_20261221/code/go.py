"""一条命令完成复现（包装现有的 draw_prompt / drawing / rest，不改它们）。

重新粘笔后的标定（4 步，然后画一张方框+圆检查）：
  python go.py free                   放松关节 1-5（先扶住！），夹爪锁在当前位置，笔角度不变
  python go.py teach                  把笔摆成垂直、笔尖轻触纸面、扶住，按回车锁定 -> 自动算笔尖和姿态
  python go.py ladder                 画 10 条测试短线，每条深 1.5 mm（第 1 条离机械臂最近、最浅）
  python go.py setz 8 --first 6       第 8 条开始清晰连续；第 6 条开始有墨 -> 落笔取第 8 条再轻 1 mm
  python go.py draw square            翻页后画方框+圆：边直、角方、和纸边平行就可以画正式的图
只要笔没重新粘、机械臂底座没挪，第二天直接 check 然后 draw。
纸：每页四角用胶带贴牢，纸边对齐桌边。
整幅图的倾斜（rot）跟绑笔方式有关（12-21：昨天绑法量出的 -12° 换了绑法后图向右歪），
所以 teach 会把 rot 归零；画方框检查时如果整体歪了，用 rot 校正。

日常：
  python go.py check                  只读自检：串口、6 个舵机、电压、温度、标定（不动臂）
  python go.py draw "一只猫"           规划 -> 预览 -> 终端里确认 -> 画 -> 回休息位
  python go.py draw smiley            内置图：smiley（笑脸基准）/ square（方+圆）/ house（手工小房子）/ house2（带烟囱、阁楼圆窗、门把手、十字窗）/ house3（house2 + 地面、树、太阳）
  python go.py draw "小房子" --icon tabler:home   固定用某个图标（比赛时结果不随联网搜索变）
  python go.py draw --image a.png     任意图片；--svg a.svg 任意 SVG
  python go.py press +0.5             落笔再深 0.5 mm（负数 = 更轻）；只改 pen_cal.json
  python go.py rot -12                设整幅图旋转角：图相对纸逆时针歪了 12° -> 设 -12（顺时针转回来）
  python go.py rot --by 3             在现有角度上再转 3°（图向右/顺时针歪了 3° -> --by 3；向左歪 -> 负数）
  python go.py rest                   抬笔、回休息位、放松关节 1-5（夹爪保持夹笔）
  python go.py web                    网页控制台：左边相机画面，右边按键（前后左右、抬笔/落笔、急停），
                                      给 SkyDive/人一步步控制；--sim 不连机械臂试界面。接口见 web_control.py

draw 的选项：--yes 不问直接画；--pick N 用第 N 个候选图标；--no-open 不弹出预览图；
--w/--h 图标最大宽/高 mm（默认 110x85）；--scale 放大倍数（内置房子默认 1.5）；
--dip 落笔后先多压 1.5 mm 再回来（左右方向的线才不会淡，0 = 关）。确认时输入数字可直接换候选重新预览。
画的过程中出任何错误或按 Ctrl+C，都会自动抬笔并回休息位。
"""
import argparse
import json
import os
import shutil
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = "COM3"
MIN_VOLT, MAX_TEMP = 11.0, 55


# ----------------------------------------------------------------------------- check
def check(verbose=True):
    """read-only bus check; returns True when it is fine to move the arm"""
    import serial.tools.list_ports
    from sts import STSBus
    from ik import load_cal, LIMITS

    say = print if verbose else (lambda *a, **k: None)
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if PORT not in ports:
        print(f"[X] 找不到 {PORT}（当前串口：{ports or '无'}）。检查 USB 线和舵机电源。")
        return False
    try:
        bus = STSBus(PORT)
    except Exception as e:
        print(f"[X] 打不开 {PORT}：{e}。是不是另一个程序/终端还占着串口？")
        return False
    ok = True
    try:
        miss = [i for i in range(1, 7) if not bus.ping(i)]
        if miss:
            print(f"[X] 舵机 {miss} 没有应答：检查 12 V 电源和舵机线。")
            return False
        st = {i: bus.status(i) for i in range(1, 7)}
    finally:
        bus.close()
    cal = load_cal()
    volts = [st[i]["volt"] for i in st]
    temps = {i: st[i]["temp"] for i in st}
    say(f"[OK] {PORT}，6 个舵机都在线，电压 {min(volts):.1f}-{max(volts):.1f} V，温度 {min(temps.values())}-{max(temps.values())} C")
    if min(volts) < MIN_VOLT:
        print(f"[X] 电压过低（{min(volts):.1f} V）：检查电源适配器。"); ok = False
    hot = {i: t for i, t in temps.items() if t > MAX_TEMP}
    if hot:
        print(f"[X] 舵机过热 {hot}：先 rest 放松几分钟再画。"); ok = False
    out = {i: st[i]["pos"] for i in range(1, 7)
           if not (LIMITS[i][0] <= st[i]["pos"] <= LIMITS[i][1])}
    if out:
        say(f"[!] 关节超出限位 {out}（限位 { {i: LIMITS[i] for i in out} }）：上电时会被拉回限位内，"
            f"会有一个小幅跳动，属正常。")
    grip = st[6]["pos"]
    if abs(grip - cal["grip_goal"]) > 30:
        say(f"[!] 夹爪现在 {grip}，标定值 {cal['grip_goal']}：上电后夹爪会转回 {cal['grip_goal']}。"
            f"笔粘在活动夹片上，只要笔没重新粘过就没问题；重新粘过要重新标定。")
    torque = [i for i in st if st[i]["torque"]]
    say(f"     扭矩开着的关节：{torque or '无（机械臂是放松的）'}")
    if cal.get("needs_ladder"):
        say("[!] 刚示教过、还没定纸面高度：先 python go.py ladder，再 python go.py setz")
    zd = cal["plane"]["a"] - cal["press"]
    say(f"     标定：落笔 z={zd * 1000:+.1f} mm，抬笔 z={(cal['plane']['a'] + cal['lift']) * 1000:+.1f} mm，"
        f"绘图中心 x={cal['center'][0] * 1000:.0f} mm，pitch_sum {cal['pitch_sum']}，夹爪 {cal['grip_goal']}")
    n_icons = len(os.listdir(os.path.join(HERE, "icon_cache"))) if os.path.isdir(os.path.join(HERE, "icon_cache")) else 0
    say(f"     离线图标缓存：{n_icons} 个")
    say("     提醒：纸四角要用胶带贴牢（纸被笔拖动会让图形整体变形）")
    say("[OK] 可以开始" if ok else "[X] 先解决上面的问题")
    return ok


# ----------------------------------------------------------------------------- plan
DEMOS = ("smiley", "square", "house", "house2", "house3")


def demo_paths(name):
    from drawing import circle
    if name == "smiley":
        from smiley import smiley_paths            # module level = function only
        return smiley_paths()
    if name == "house":
        from house import house_paths              # module level = function only
        return house_paths()
    if name in ("house2", "house3"):
        import house_detail                        # module level = functions only
        return getattr(house_detail, f"{name}_paths")()
    sq = [(-20, -20), (20, -20), (20, 20), (-20, 20), (-20, -20)]
    return [np.array(sq, float), circle(15)]


def offset(a):
    if not getattr(a, "at", None):
        return np.zeros(2)
    return np.array([float(v) for v in a.at.split(",")] + [0.0])[:2]


def rotate(paths):
    """cal rot_deg: turn the whole drawing so it sits square on the paper. Depends on the pen
    binding (a pen axis off to the side of the modelled one rotates the drawing about the base),
    so teach resets it to 0; measure it with the square check after each re-teach."""
    from ik import load_cal
    r = np.radians(load_cal().get("rot_deg", 0.0))
    if not r:
        return paths
    R = np.array([[np.cos(r), -np.sin(r)], [np.sin(r), np.cos(r)]])
    return [np.asarray(p, float) @ R.T for p in paths]


def plan(a, pick):
    """-> (paths_mm, label, info string, candidates per keyword)"""
    import text2pic
    import pic2strokes as ps
    from draw_prompt import layout, reach_ok

    cands = []
    if a.prompt in DEMOS and not (a.image or a.svg):
        s = a.scale if a.scale else DEMO_SCALE.get(a.prompt, 1.0)
        base = [np.asarray(p, float) for p in demo_paths(a.prompt)]
        for _ in range(12):
            paths = rotate([p * s + offset(a) for p in base])
            if reach_ok(paths):
                break
            s *= 0.95
        else:
            raise SystemExit("测试图超出可达范围：检查 pen_cal.json")
        return paths, a.prompt, f"内置图 x{s:.2f}", cands
    if a.image:
        groups = [ps.image_to_polylines(a.image)]
        label = os.path.splitext(os.path.basename(a.image))[0]
    elif a.svg:
        groups = [ps.svg_to_polylines(open(a.svg, encoding="utf-8").read())]
        label = os.path.splitext(os.path.basename(a.svg))[0]
    elif a.icon:
        groups = [ps.svg_to_polylines(text2pic.fetch_svg(a.icon))]
        label = a.icon.split(":")[1]
    else:
        kws = text2pic.keywords(a.prompt or "")
        if not kws:
            raise SystemExit(f"“{a.prompt}”里没有认识的词：在 text2pic.ZH2EN 里加一个，或者直接给英文词")
        ids = []
        for kw in kws:
            c = text2pic.candidates(kw)
            if not c:
                raise SystemExit(f"'{kw}' 找不到图标（离线时只能用 icon_cache 里有的）")
            cands.append((kw, c[:8]))
            ids.append(c[min(pick, len(c) - 1)])
        groups = [ps.svg_to_polylines(text2pic.fetch_svg(i)) for i in ids]
        label = "+".join(i.split(":")[1] for i in ids)
    w, h = a.w * (a.scale or 1.0), a.h * (a.scale or 1.0)
    for _ in range(12):
        paths = rotate([p + offset(a) for p in ps.cleanup(layout(groups, w, h))])
        if a.image:
            paths = [p for p in paths if ps.length(p) >= 3.0] or paths
        if reach_ok(paths):
            break
        w, h = w * 0.9, h * 0.9
    else:
        raise SystemExit("图缩到很小也放不进可达区域")
    return paths, label, f"{w:.0f}x{h:.0f} mm 以内", cands


# Pen-flex compensation (12-20): paper friction bends the taped pen 3-6 mm (drag test; joints
# incl. jaw/roll stay put, so the FK loop cannot see it). Findings on paper, same pen:
#   * 1 mm lighter press (go.py press -1) = the big win: straight sides, square corners nearly;
#   * cutting every line into 4-10 mm pieces (--seg) fixes the drift but leaves jagged lines;
#   * remaining with plain strokes: rounded sharp corners and a kink where a circle starts.
# Default now: plain strokes, cut only at sharp corners (--corner, each side starts exactly on
# its corner), closed smooth loops run --loopov past their start. Independent of the taping.
SEG_MM, OV_MM, HOP_MM = 0.0, 4.0, 6.0
DIP_MM = 1.5                      # see plotter.Plotter.down_dip
DEMO_SCALE = {"house": 1.5, "house2": 1.5, "house3": 1.5}   # 12-21: user "尺寸偏小"
CORNER_DEG, EXT_MM, LOOPOV_MM = 60.0, 0.0, 5.0


def _opt(a, name, default):
    v = getattr(a, name, None)
    return default if v is None else v


def comp_kwargs(a):
    kw = {}
    seg = _opt(a, "seg", SEG_MM)
    if seg:
        kw.update(seg_len=seg / 1000, seg_overlap=_opt(a, "ov", OV_MM) / 1000, lift=_opt(a, "hop", HOP_MM) / 1000)
    corner = _opt(a, "corner", CORNER_DEG)
    if corner:
        kw.update(corner_deg=corner, corner_ext=_opt(a, "ext", EXT_MM) / 1000, loop_ov=_opt(a, "loopov", LOOPOV_MM) / 1000)
    return kw


def comp_text(comp, n):
    parts = []
    if comp.get("corner_deg"):
        parts.append(f"转角>{comp['corner_deg']:g}°处断笔" + (f"、收笔多走 {comp['corner_ext'] * 1000:g} mm" if comp["corner_ext"] else "")
                     + f"、封闭曲线收尾重叠 {comp['loop_ov'] * 1000:g} mm")
    if comp.get("seg_len"):
        parts.append(f"切段 {comp['seg_len'] * 1000:g} mm/重叠 {comp['seg_overlap'] * 1000:g} mm/抬笔 {comp['lift'] * 1000:g} mm")
    return f"，共 {n} 笔（" + "；".join(parts) + "）" if parts else "，无补偿"


def estimate_s(paths, comp=None):
    from ik import load_cal
    from drawing import split_corners, segment_paths
    comp = comp or {}
    pieces = [np.asarray(p, float) for p in paths]
    if comp.get("corner_deg"):
        pieces = [q for p in pieces for q in split_corners(p, comp["corner_deg"], comp["corner_ext"] * 1000,
                                                             comp["loop_ov"] * 1000)]
    if comp.get("seg_len"):
        pieces = segment_paths(pieces, comp["seg_len"] * 1000, comp["seg_overlap"] * 1000)
    L = sum(float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) for p in pieces)
    n = len(pieces)
    per = 1.6 if comp.get("seg_len") else 2.3
    return L, n, L / 1000 / load_cal()["draw_speed"] + per * n + 15   # + start/rest moves


def ask(msg):
    try:
        return input(msg).strip().lower()
    except EOFError:
        return "n"


# ----------------------------------------------------------------------------- run
def run_and_rest(paths, log_file, comp=None, dwell=None, dip=None):
    """draw, then ALWAYS lift and go to rest (error, safety stop or Ctrl+C included)"""
    from drawing import draw_paths_mm
    from plotter import Plotter
    from rest import go_rest
    t0 = time.time()
    failed = None
    import plotter
    if dwell is not None:
        plotter.Plotter.end_dwell = dwell
    plotter.Plotter.down_dip = (DIP_MM if dip is None else dip) / 1000
    try:
        draw_paths_mm(paths, log_file=log_file, **(comp or {}))
    except KeyboardInterrupt:
        failed = "Ctrl+C"
    except Exception as e:                 # unreachable point, serial glitch, ...
        failed = repr(e)
    if failed:
        print(f"\n[!] 绘制中断：{failed}。正在抬笔回休息位……")
    pl = None
    try:
        pl = Plotter()
        pl.start()
        go_rest(pl)
    except Exception as e:
        print(f"[X] 回休息位失败：{e!r}\n    请手扶机械臂，再运行 python go.py rest；不行就断开舵机电源。")
        failed = failed or repr(e)
    finally:
        if pl is not None:
            pl.close()
    print(f"{'[X] 未完成' if failed else '[OK] 画完'}，用时 {time.time() - t0:.0f} s")
    return not failed


def cmd_draw(a):
    from ik import load_cal
    if load_cal().get("needs_ladder"):
        raise SystemExit("刚示教过、纸面高度还没定：先 python go.py ladder，再 python go.py setz")
    from drawing import CENTER, XMIN, XMAX, YMIN, YMAX
    import pic2strokes as ps
    pick = a.pick
    while True:
        paths, label, info, cands = plan(a, pick)
        tag = time.strftime("%m%d_%H%M%S")
        run_dir = os.path.join(HERE, "runs", f"{tag}_{label}")
        os.makedirs(run_dir, exist_ok=True)
        comp = comp_kwargs(a)
        L0 = sum(float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) for p in paths)
        _, npieces, est = estimate_s(paths, comp)
        L = L0
        box_uv = (-(YMAX - CENTER[1]) * 1000, -(YMIN - CENTER[1]) * 1000,
                  (XMIN - CENTER[0]) * 1000, (XMAX - CENTER[0]) * 1000)
        pv = ps.render_preview(paths, os.path.join(run_dir, "preview.png"), box=box_uv,
                               title=f"{a.prompt or label}: {len(paths)} 笔, {L:.0f} mm")
        json.dump([np.asarray(p).tolist() for p in paths], open(os.path.join(run_dir, "paths_mm.json"), "w"))
        for kw, c in cands:
            print(f"  {kw} 的候选：" + "  ".join(f"[{k}] {i}" for k, i in enumerate(c)))
        segtxt = comp_text(comp, npieces)
        print(f"{label}: {len(paths)} 笔，墨线 {L:.0f} mm，{info}{segtxt}，预计 {est:.0f} s")
        print(f"预览：{pv}")
        if not a.no_open and not a.yes:
            try:
                os.startfile(pv)
            except Exception:
                pass
        if a.yes:
            ans = "y"
        else:
            ans = ask("确认已翻到新的一页、纸四角已用胶带贴牢、笔帽已拔。开始画？[y 画 / n 取消 / 数字 换候选]：")
        if ans.isdigit() and cands:
            pick = int(ans)
            continue
        break
    if ans not in ("y", "yes", "是"):
        print("已取消，机械臂没动。")
        return
    if not check(verbose=False):
        raise SystemExit(1)
    run_and_rest(paths, os.path.join(run_dir, "log.npy"), comp, a.dwell, a.dip)
    print(f"请拍照和预览对比：{pv}")


def cmd_press(mm):
    from ik import load_cal, save_cal, CAL_FILE
    if abs(mm) > 2.0:
        raise SystemExit("一次最多调 2 mm（防止手误压坏笔头）")
    cal = load_cal()
    old = cal["plane"]["a"] - cal["press"]
    shutil.copy(CAL_FILE, CAL_FILE.replace(".json", ".bak.json"))
    cal["press"] = round(cal["press"] + mm / 1000.0, 5)
    save_cal(cal)
    new = cal["plane"]["a"] - cal["press"]
    print(f"落笔高度 {old * 1000:+.1f} -> {new * 1000:+.1f} mm（{'更深/更用力' if mm > 0 else '更浅/更轻'} {abs(mm)} mm）。"
          f"旧值备份在 pen_cal.bak.json")


def cmd_rest():
    from sts import STSBus, ADDR_TORQUE
    from plotter import Plotter
    from rest import go_rest
    bus = STSBus(PORT)
    try:
        on = [i for i in (1, 2, 3, 4, 5) if bus.read_u8(i, ADDR_TORQUE)]
    finally:
        bus.close()
    if not on:
        print("关节 1-5 已经是放松状态，不用动。")
        return
    pl = Plotter()
    try:
        pl.start()
        go_rest(pl)
    finally:
        pl.close()


# ----------------------------------------------------------------------------- re-calibration
TAUGHT_TIP_Z = -0.0574            # FK height of the pen tip in every past teach (same table)
PEN_AXIS_C = np.array([-0.01, 0.0, 0.0])   # point on the pen axis in the gripper frame (past cals)
EST_PLANE = -0.049                # commanded paper height before a ladder (past ladders: -0.0465..-0.05)
LADDER_FILE = os.path.join(HERE, "ladder_last.json")
LIGHTER_MM = 1.0                  # setz: pen-down this much above the first solid dash


def stamp():
    return time.strftime("%m%d_%H%M%S")


def torque_on_ids(ids=(1, 2, 3, 4, 5)):
    from sts import STSBus, ADDR_TORQUE
    bus = STSBus(PORT)
    try:
        return [i for i in ids if bus.read_u8(i, ADDR_TORQUE)]
    finally:
        bus.close()


def cmd_free(now):
    """release joints 1-5, hold the gripper where it is (the pen is taped to the moving jaw)"""
    from arm import Arm
    on = torque_on_ids()
    if on and not now:
        if ask(f"关节 {on} 正在出力，放松后机械臂会掉下来。先用手扶住，再按回车（n 取消）：") == "n":
            raise SystemExit("已取消，没有放松。")
    arm = Arm(log=lambda *a: None)
    try:
        arm.enable([6])
        arm.disable([1, 2, 3, 4, 5])
        print(f"关节 1-5 已放松，夹爪锁在 {arm.goal[6]}（笔的角度不会变）。")
        print("现在把笔摆成垂直于纸面、笔尖轻轻碰到纸（不要压），位置在纸中间，扶住，然后 python go.py teach")
    finally:
        arm.close()


def reach_stats(cal, plane_a, press, lift, ps, dx=0.006):
    """worst IK error (mm) and smallest joint margin (ticks) over the drawing box"""
    from ik import PenIK, LIMITS
    c = dict(cal, pitch_sum=ps)
    ik = PenIK(c)
    cx, cy = c["center"]
    bx, by = c["box_half"]
    err, marg, mj = 0.0, 1e9, None
    pts = [(x, y, z) for x in np.linspace(cx - bx, cx + bx + dx, 6) for y in np.linspace(cy - by, cy + by, 5)
           for z in (plane_a - press, plane_a + lift)] + [(cx, cy, plane_a + c.get("hover_h", 0.018))]
    for p in pts:
        t, e = ik.ticks(p)
        err = max(err, e)
        for i in (1, 2, 3, 4):
            m = min(t[i] - LIMITS[i][0], LIMITS[i][1] - t[i])
            if m < marg:
                marg, mj = m, i
    return err, marg, mj


def choose_pitch(cal, taught_ps, plane_a, press, lift, need=15):
    """largest pitch_sum <= taught (pen as vertical as possible) that reaches the whole box"""
    for k in range(0, 13):
        ps = taught_ps - 10 * k
        err, marg, mj = reach_stats(cal, plane_a, press, lift, ps)
        if err < 0.3 and marg >= need:
            return ps, err, marg, mj
    return None, err, marg, mj


def cmd_teach(now):
    from arm import Arm
    from kin import fk_frames, PAN_ORIGIN, TICK2RAD
    from ik import load_cal, save_cal, CAL_FILE, LIMITS
    if not now:
        ask("笔垂直、笔尖轻触纸面、手扶好之后，按回车锁定：")
    arm = Arm(log=lambda *a: None)
    try:
        samples = []
        for _ in range(5):
            samples.append(arm.read_pos())
            time.sleep(0.03)
        pos = {i: int(round(np.median([s[i] for s in samples]))) for i in range(1, 7)}
        out = {i: pos[i] for i in pos if not LIMITS[i][0] <= pos[i] <= LIMITS[i][1]}
        if out:
            raise SystemExit(f"关节超出限位 {out}，锁定会跳一下。换个姿势再摆（笔尖放近一点/低一点）。")
        arm.enable()
    finally:
        arm.close()
    print(f"已锁定，可以松手。关节：{pos}")

    q = np.array([pos[i] for i in range(1, 6)]) * TICK2RAD
    f = fk_frames(q)
    G = f["gripper"]
    R = G[:3, :3]
    d_g = R.T @ np.array([0.0, 0.0, -1.0])           # pen axis (world down) in the gripper frame
    g_w = G[:3, 3] - PAN_ORIGIN
    L = g_w[2] + (R @ PEN_AXIS_C)[2] - TAUGHT_TIP_Z   # pen length that puts the tip on the table
    off = PEN_AXIS_C + L * d_g
    tip = g_w + R @ off
    taught_ps = pos[2] + pos[3] + pos[4]
    print(f"笔尖距夹爪原点 {L * 1000:.0f} mm（以前 123-150），笔尖位置 x={tip[0] * 1000:.0f} y={tip[1] * 1000:+.0f} mm")
    if not 0.09 < L < 0.18:
        print("[!] 笔长不正常：笔可能没碰到纸，或者没垂直。可以重新 free + teach。")

    cal = load_cal()
    bak = CAL_FILE.replace(".json", f"_{stamp()}.json")
    shutil.copy(CAL_FILE, bak)
    tp = os.path.join(HERE, "taught_pose.json")
    if os.path.exists(tp):
        shutil.copy(tp, tp.replace(".json", f"_{stamp()}.json"))
    json.dump({"ticks": pos, "pitch_sum": taught_ps, "roll_ticks": pos[5], "down_in_gripper": d_g.tolist(),
               "gripper_origin_w": g_w.tolist(), "pen_len": L}, open(tp, "w"), indent=2)
    cal.update(pen_offset_g=[round(v, 5) for v in off], roll_ticks=pos[5], grip_goal=pos[6],
               plane={"a": EST_PLANE, "b": 0.0, "c": 0.0}, press=0.003, lift=0.012, needs_ladder=True,
               rot_deg=0.0,
               mount=f"re-taped {time.strftime('%Y-%m-%d')}: pen {L * 1000:.0f} mm, vertical at pitch_sum "
                     f"{taught_ps}, gripper {pos[6]}")
    ps, err, marg, mj = choose_pitch(cal, taught_ps, EST_PLANE, 0.003, 0.012)
    if ps is None:
        save_cal(dict(cal, pitch_sum=taught_ps))
        raise SystemExit(f"[X] 即使把笔前倾 10°，纸的远端还是够不着（关节 {mj} 余量 {marg:.0f}）。"
                         f"请把笔再往夹爪里收一点或把纸往机械臂这边挪，再 free + teach。旧标定在 {os.path.basename(bak)}")
    cal["pitch_sum"] = ps
    save_cal(cal)
    tilt = (taught_ps - ps) * 360 / 4096
    print(f"姿态：pitch_sum {ps}（笔前倾 {tilt:.1f}°；示教垂直 {taught_ps}），手腕转角 {pos[5]}，夹爪 {pos[6]}；"
          f"全画面可达，最小关节余量 {marg:.0f}（ID{mj}）")
    print(f"旧标定备份：{os.path.basename(bak)}。整幅图旋转已归零（跟绑笔有关，画方框检查时再定）。"
          f"下一步：python go.py ladder（笔会先竖直抬起）")


def lift_off(h=0.012):
    """pen still on the paper in the taught pose: lift straight up keeping the current tilt
    (the taught point can be near the wrist limit: 20 mm is out of reach there), then a
    joint-space move to hover above the drawing centre with the calibrated tilt"""
    from arm import Arm
    from ik import load_cal, PenIK
    from kin import TICK2RAD
    cal = load_cal()
    arm = Arm(log=lambda *a: None)
    try:
        cur = arm.read_pos()
        c = dict(cal, pitch_sum=cur[2] + cur[3] + cur[4], roll_ticks=cur[5])
        ik = PenIK(c)
        q = np.array([cur[i] for i in (1, 2, 3, 4)]) * TICK2RAD
        p, _ = ik.fk(q)
        ik.q_last = q
        t, err = ik.ticks(p + [0, 0, h])
        if err > 1.0:
            print("[!] 竖直抬笔算不出来，跳过")
            return
        arm.enable()
        arm.move({i: t[i] for i in (1, 2, 3, 4)}, duration=1.5)
        time.sleep(0.3)
        ik2 = PenIK(cal)
        cx, cy = cal["center"]
        t2, e2 = ik2.ticks([cx, cy, cal["plane"]["a"] + cal.get("hover_h", 0.018)])
        if e2 < 0.5:
            arm.move({i: t2[i] for i in (1, 2, 3, 4, 5)}, max_speed=250)
            time.sleep(0.5)
    finally:
        arm.close()


def cmd_ladder(x0, y0, z_first, n, dz):
    import subprocess
    from ik import load_cal
    cal = load_cal()
    if z_first is None:
        z_first = cal["plane"]["a"] + 0.007
    on = torque_on_ids()
    if on and cal.get("needs_ladder"):
        lift_off()
    zs = [round(z_first - k * dz, 5) for k in range(n)]
    print(f"测试短线：{n} 条，沿 y 方向长 8 mm，从 x={x0 * 1000:.0f} mm（离机械臂最近）往外每条间隔 4 mm；", flush=True)
    print("  " + "  ".join(f"#{k + 1}:{z * 1000:+.1f}" for k, z in enumerate(zs)) + "  (落笔高度 mm)", flush=True)
    json.dump({"x0": x0, "y0": y0, "z_first": z_first, "dz": dz, "n": n, "z": zs, "time": stamp()},
              open(LADDER_FILE, "w"), indent=1)
    r = subprocess.run([sys.executable, os.path.join(HERE, "depth_ladder.py"),
                        str(x0), str(y0), str(z_first), str(n), str(dz)], cwd=HERE)
    if r.returncode != 0:
        print("[!] 阶梯没跑完，正在回休息位……")
        cmd_rest()
        raise SystemExit(1)
    print("看纸：第几条开始有墨？第几条开始清晰、连续？然后 python go.py setz <清晰那条> --first <有墨那条>")


def cmd_setz(solid, first):
    from ik import load_cal, save_cal, CAL_FILE
    if not os.path.exists(LADDER_FILE):
        raise SystemExit("没有 ladder_last.json：先 python go.py ladder")
    lad = json.load(open(LADDER_FILE))
    zs = lad["z"]
    if not 1 <= solid <= len(zs) or (first is not None and not 1 <= first <= solid):
        raise SystemExit(f"条号要在 1..{len(zs)} 之间，且 --first 不大于清晰那条")
    zs_solid = zs[solid - 1]
    a = zs[first - 1] if first else zs_solid + lad["dz"]
    # 12-20: pen-down at the first solid dash pressed too hard (friction bends the taped pen);
    # 1 mm lighter (still >= 1.5 mm past the first ink) gave straight sides and clean lines
    zd = round(min(zs_solid + LIGHTER_MM / 1000, a - 0.0015), 5)
    cal = load_cal()
    shutil.copy(CAL_FILE, CAL_FILE.replace(".json", ".bak.json"))
    cal["plane"] = {"a": round(a, 5), "b": 0.0, "c": 0.0}
    cal["press"] = round(a - zd, 5)
    cal.pop("needs_ladder", None)
    lift = cal.get("lift", 0.012)
    err, marg, mj = reach_stats(cal, a, cal["press"], lift, cal["pitch_sum"])
    if err > 0.3 or marg < 5:
        for lift in (0.011, 0.010, 0.009, 0.008):
            err, marg, mj = reach_stats(cal, a, cal["press"], lift, cal["pitch_sum"])
            if err < 0.3 and marg >= 5:
                break
        else:
            raise SystemExit(f"[X] 这个高度下纸的远端够不着（关节 {mj}）。可能是纸面比预想的高很多，告诉 Claude。")
    cal["lift"] = lift
    save_cal(cal)
    print(f"纸面 z={a * 1000:+.1f} mm，落笔 z={zd * 1000:+.1f} mm（第 {solid} 条 {zs_solid * 1000:+.1f} {'再轻' if zd >= zs_solid else '再深'} {abs(zd - zs_solid) * 1000:.1f} mm{'' if zd >= zs_solid else '，保证比开始有墨那条深 1.5 mm'}），抬笔 {lift * 1000:.0f} mm；"
          f"最小关节余量 {marg:.0f}（ID{mj}）。")
    if solid == len(zs):
        print("[!] 最后一条才清晰：纸面可能还要更低，画出来淡就 python go.py press +1")
    if solid <= 2:
        print("[!] 第 1-2 条就清晰：纸面可能更高，压力偏大就 python go.py press -1")
    print("下一步：翻页，python go.py draw square（边直、角方、和纸边平行就可以画正式的图）")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check")
    sub.add_parser("rest")
    sub.add_parser("free").add_argument("--now", action="store_true")
    sub.add_parser("teach").add_argument("--now", action="store_true")
    lp = sub.add_parser("ladder")
    lp.add_argument("--x0", type=float, default=0.172)
    lp.add_argument("--y0", type=float, default=0.0)
    lp.add_argument("--z0", type=float, default=None, help="第 1 条的落笔高度 (m)，默认 纸面估计+7 mm")
    lp.add_argument("--n", type=int, default=10)
    lp.add_argument("--dz", type=float, default=0.0015)
    rp = sub.add_parser("rot")
    rp.add_argument("deg", type=float, nargs="?", default=None, help="整幅图旋转角（度，正 = 逆时针）")
    rp.add_argument("--by", type=float, default=None, help="在现有角度上再转（度，正 = 逆时针）")
    sp = sub.add_parser("setz")
    sp.add_argument("solid", type=int, help="第几条开始清晰、连续")
    sp.add_argument("--first", type=int, default=None, help="第几条开始有墨")
    p = sub.add_parser("press")
    p.add_argument("mm", type=float)
    wp = sub.add_parser("web")
    wp.add_argument("--sim", action="store_true", help="模拟模式：不连机械臂")
    wp.add_argument("--host", default="127.0.0.1")
    wp.add_argument("--port", type=int, default=8765)
    wp.add_argument("--idle", type=float, default=10.0, help="空闲多少分钟自动回休息位（0 = 不自动）")
    wp.add_argument("--no-open", action="store_true", help="不自动打开浏览器")
    d = sub.add_parser("draw")
    d.add_argument("prompt", nargs="?", default=None)
    d.add_argument("--image")
    d.add_argument("--svg")
    d.add_argument("--pick", type=int, default=0)
    d.add_argument("--icon", default=None, help="固定图标，例如 tabler:home（离线也能用缓存）")
    d.add_argument("--w", type=float, default=110.0, help="图标最大宽 mm（默认 110）")
    d.add_argument("--h", type=float, default=85.0, help="图标最大高 mm（默认 85）")
    d.add_argument("--scale", type=float, default=None, help="放大倍数（内置房子默认 1.5，其他 1；图标乘在 --w/--h 上）")
    d.add_argument("--dip", type=float, default=None, help=f"落笔后先多压再回到落笔高度 mm（默认 {DIP_MM:g}，0 = 不用）")
    d.add_argument("--yes", action="store_true")
    d.add_argument("--no-open", action="store_true")
    d.add_argument("--seg", type=float, default=None, help=f"补偿：每段长 mm（默认 {SEG_MM:g}，0 = 不切段）")
    d.add_argument("--corner", type=float, default=None, help=f"补偿：转角大于这个角度就断笔（默认 {CORNER_DEG:g}，0 = 不断）")
    d.add_argument("--ext", type=float, default=None, help=f"补偿：断笔处收笔多走 mm（默认 {EXT_MM:g}）")
    d.add_argument("--loopov", type=float, default=None, help=f"补偿：封闭曲线收尾重叠 mm（默认 {LOOPOV_MM:g}）")
    d.add_argument("--ov", type=float, default=None, help=f"补偿：段间重叠 mm（默认 {OV_MM:g}）")
    d.add_argument("--hop", type=float, default=None, help=f"补偿：段间抬笔高度 mm（默认 {HOP_MM:g}）")
    d.add_argument("--dwell", type=float, default=None, help="收笔停顿 s（默认 0.25）")
    d.add_argument("--at", default=None, help="整幅图平移 u,v mm（右,远离机械臂），例如 --at -25,0")
    a = ap.parse_args()
    if a.cmd == "check":
        sys.exit(0 if check() else 1)
    elif a.cmd == "draw":
        if not (a.prompt or a.image or a.svg or a.icon):
            ap.error("draw 需要提示词、smiley/square、--image 或 --svg")
        cmd_draw(a)
    elif a.cmd == "press":
        cmd_press(a.mm)
    elif a.cmd == "rest":
        cmd_rest()
    elif a.cmd == "web":
        import web_control
        web_control.serve(a.sim, a.host, a.port, a.idle, not a.no_open)
    elif a.cmd == "free":
        cmd_free(a.now)
    elif a.cmd == "teach":
        cmd_teach(a.now)
    elif a.cmd == "ladder":
        cmd_ladder(a.x0, a.y0, a.z0, a.n, a.dz)
    elif a.cmd == "rot":
        from ik import load_cal, save_cal
        cal = load_cal()
        old = cal.get("rot_deg", 0.0)
        if a.deg is None and a.by is None:
            raise SystemExit(f"现在整幅图旋转 {old:+.1f}°（正 = 逆时针）。设：rot <度>；微调：rot --by <度>")
        new = round((old if a.deg is None else a.deg) + (a.by or 0.0), 2)
        cal["rot_deg"] = new
        save_cal(cal)
        print(f"整幅图旋转 {old:+.1f}° -> {new:+.1f}°（正 = 逆时针）。跟绑笔有关，重新 teach 会归零。")
    elif a.cmd == "setz":
        cmd_setz(a.solid, a.first)


if __name__ == "__main__":
    main()
