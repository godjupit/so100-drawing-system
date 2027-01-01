"""Step 1 of the pipeline: text prompt -> picture (SVG line icon).

Route chosen from the course recipe ("用一个脚本搜索到合适的图片"): search the open-source
Iconify icon index for *stroke* (line-art) icon sets, whose 2-unit strokes on a 24-unit
grid match a ~4.5 mm marker at ~60 mm size. Chinese prompts are mapped to English
keywords with a built-in dictionary (Iconify search is English-only). Downloaded SVGs are
cached in icon_cache/ so a prompt that worked once also works offline.

CLI:  python text2pic.py "一只猫"            -> lists candidates, saves the best SVG
"""
import json
import os
import re
import sys

import requests

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, "icon_cache")
API = "https://api.iconify.design"
# line-art sets only (filled sets would become double outlines)
PREFIXES = ["tabler", "lucide", "iconoir", "mynaui", "streamline", "carbon"]

ZH2EN = {
    # animals
    "猫": "cat", "小猫": "cat", "猫咪": "cat", "狗": "dog", "小狗": "dog", "鱼": "fish", "小鱼": "fish",
    "鸟": "bird", "小鸟": "bird", "兔子": "rabbit", "兔": "rabbit", "熊": "bear", "猪": "pig", "牛": "cow",
    "马": "horse", "羊": "sheep", "鸡": "chicken", "鸭": "duck", "蛇": "snake", "乌龟": "turtle", "龟": "turtle",
    "蝴蝶": "butterfly", "蜜蜂": "bee", "蜘蛛": "spider", "蚂蚁": "ant", "蜗牛": "snail", "猴子": "monkey",
    "老鼠": "mouse", "大象": "elephant", "长颈鹿": "giraffe", "狮子": "lion", "老虎": "tiger", "熊猫": "panda",
    "企鹅": "penguin", "猫头鹰": "owl", "鲸鱼": "whale", "鲸": "whale", "海豚": "dolphin", "螃蟹": "crab",
    "章鱼": "octopus", "恐龙": "dinosaur", "青蛙": "frog", "狐狸": "fox", "鹿": "deer", "松鼠": "squirrel",
    "虫子": "bug", "骨头": "bone", "爪子": "paw", "脚印": "paw",
    # nature / weather
    "树": "tree", "大树": "tree", "松树": "christmas-tree", "圣诞树": "christmas-tree", "花": "flower",
    "花朵": "flower", "玫瑰": "rose", "叶子": "leaf", "树叶": "leaf", "草": "grass", "仙人掌": "cactus",
    "蘑菇": "mushroom", "太阳": "sun", "月亮": "moon", "星星": "star", "星": "star", "云": "cloud",
    "云朵": "cloud", "雨": "cloud-rain", "下雨": "cloud-rain", "雪": "snowflake", "雪花": "snowflake",
    "闪电": "bolt", "彩虹": "rainbow", "山": "mountain", "高山": "mountain", "火": "flame", "火焰": "flame",
    "水滴": "droplet", "波浪": "ripple", "海浪": "ripple", "地球": "world", "星球": "planet", "雪人": "snowman",
    # food
    "苹果": "apple", "香蕉": "banana", "梨": "pear", "樱桃": "cherry", "葡萄": "grapes", "西瓜": "melon",
    "柠檬": "lemon", "胡萝卜": "carrot", "蛋糕": "cake", "生日蛋糕": "cake", "冰淇淋": "ice-cream",
    "披萨": "pizza", "汉堡": "burger", "面包": "bread", "鸡蛋": "egg", "蛋": "egg", "咖啡": "coffee",
    "茶": "tea", "杯子": "cup", "奶酪": "cheese", "糖果": "candy", "棒棒糖": "lollipop", "饼干": "cookie",
    "甜甜圈": "donut", "寿司": "sushi", "瓶子": "bottle", "酒杯": "glass",
    # vehicles / places
    "汽车": "car", "车": "car", "小汽车": "car", "公交车": "bus", "公共汽车": "bus", "卡车": "truck",
    "自行车": "bike", "单车": "bike", "摩托车": "motorbike", "飞机": "plane", "火车": "train", "船": "ship",
    "帆船": "sailboat", "小船": "sailboat", "火箭": "rocket", "直升机": "helicopter", "热气球": "air-balloon",
    "房子": "home", "房屋": "home", "家": "home", "小房子": "home", "城堡": "castle", "帐篷": "tent",
    "小屋": "home", "屋子": "home", "木屋": "home", "小木屋": "home", "平房": "home", "住宅": "home", "屋": "home",
    "教堂": "building-church", "桥": "bridge", "灯塔": "lighthouse", "风车": "windmill", "工厂": "building-factory",
    # objects
    "心": "heart", "爱心": "heart", "钥匙": "key", "锁": "lock", "雨伞": "umbrella", "伞": "umbrella",
    "眼镜": "eyeglass", "帽子": "hat", "鞋": "shoe", "衣服": "shirt", "T恤": "shirt", "书": "book",
    "铅笔": "pencil", "笔": "pencil", "剪刀": "scissors", "灯泡": "bulb", "电灯泡": "bulb", "台灯": "lamp",
    "电话": "phone", "手机": "device-mobile", "电脑": "device-laptop", "笔记本电脑": "device-laptop",
    "相机": "camera", "照相机": "camera", "时钟": "clock", "钟": "clock", "手表": "watch", "闹钟": "alarm",
    "铃铛": "bell", "铃": "bell", "礼物": "gift", "礼物盒": "gift", "气球": "balloon", "风筝": "kite",
    "球": "ball-football", "足球": "ball-football", "篮球": "ball-basketball", "吉他": "guitar",
    "音符": "music", "音乐": "music", "耳机": "headphones", "椅子": "armchair", "桌子": "table",
    "杯": "cup", "锤子": "hammer", "扳手": "tool", "皇冠": "crown", "王冠": "crown", "钻石": "diamond",
    "旗帜": "flag", "旗子": "flag", "信封": "mail", "邮件": "mail", "剑": "sword", "盾牌": "shield",
    "机器人": "robot", "锚": "anchor", "放大镜": "search", "地图": "map", "指南针": "compass",
    "蜡烛": "candle", "沙漏": "hourglass", "奖杯": "trophy", "魔法棒": "wand", "画笔": "brush",
    "笑脸": "mood-smile", "笑": "mood-smile", "哭脸": "mood-sad", "幽灵": "ghost", "鬼": "ghost",
    "骷髅": "skull", "外星人": "alien", "人": "user", "小人": "user", "手": "hand-stop", "眼睛": "eye",
}

FILLER = ["请画", "请你画", "帮我画", "画一个", "画一只", "画一棵", "画一朵", "画一辆", "画一座", "画一架",
          "画", "一个", "一只", "一棵", "一朵", "一辆", "一座", "一架", "一艘", "一条", "一头", "一匹",
          "一幅", "一张", "一把", "一顶", "一本", "一块", "一颗", "一片", "一盏", "一双", "可爱的", "可爱",
          "简单的", "简单", "小小的", "大大的", "漂亮的", "的", "吧", "。", "！", "!"]


def keywords(prompt):
    """prompt -> list of English keywords (one per object, max 2)."""
    p = prompt.strip()
    if re.fullmatch(r"[A-Za-z0-9 ,\-]+", p):          # already English
        parts = [w.strip().lower() for w in re.split(r",| and ", p) if w.strip()]
        return [re.sub(r"^(a|an|the)\s+", "", w).replace(" ", "-") for w in parts][:2]
    for f in sorted(FILLER, key=len, reverse=True):
        p = p.replace(f, " ")
    parts = [s.strip() for s in re.split(r"[和与跟及、，,\s]+", p) if s.strip()]
    out = []
    for s in parts:
        if s in ZH2EN:
            out.append(ZH2EN[s]); continue
        # longest dictionary word contained in the fragment
        hits = sorted((w for w in ZH2EN if w in s), key=len, reverse=True)
        if hits:
            out.append(ZH2EN[hits[0]])
    return out[:2]


def search_icons(keyword, limit=48):
    """Ranked candidate icon ids (prefix:name) for one English keyword."""
    r = requests.get(f"{API}/search", params={"query": keyword, "limit": limit,
                                               "prefixes": ",".join(PREFIXES)}, timeout=10)
    r.raise_for_status()
    icons = r.json().get("icons", [])
    kw = keyword.lower()

    def rank(icon):
        pre, name = icon.split(":", 1)
        bad = any(t in name for t in ("filled", "-off", "-solid", "-fill", "-bold"))
        if name == kw:
            score = 0
        elif name.startswith(kw + "-") or name.endswith("-" + kw):
            score = 1
        elif kw in name.split("-"):
            score = 2
        else:
            score = 3
        return (bad, score, PREFIXES.index(pre) if pre in PREFIXES else 99, len(name))

    return sorted(icons, key=rank)


def fetch_svg(icon_id):
    os.makedirs(CACHE, exist_ok=True)
    fn = os.path.join(CACHE, icon_id.replace(":", "__") + ".svg")
    if os.path.exists(fn):
        return open(fn, encoding="utf-8").read()
    pre, name = icon_id.split(":", 1)
    r = requests.get(f"{API}/{pre}/{name}.svg", timeout=10)
    r.raise_for_status()
    open(fn, "w", encoding="utf-8").write(r.text)
    return r.text


def cached_candidates(keyword):
    """offline fallback: icons already in the cache whose name matches the keyword"""
    if not os.path.isdir(CACHE):
        return []
    out = []
    for f in os.listdir(CACHE):
        pre, name = f[:-4].split("__", 1)
        if name == keyword or keyword in name.split("-"):
            out.append(f"{pre}:{name}")
    return sorted(out, key=lambda i: (i.split(":")[1] != keyword, i))


def candidates(keyword):
    try:
        return search_icons(keyword)
    except Exception as e:                      # offline at the exam -> use the cache
        print(f"  (online search failed: {e.__class__.__name__}; using cache)")
        return cached_candidates(keyword)


if __name__ == "__main__":
    prompt = sys.argv[1] if len(sys.argv) > 1 else "一只猫"
    kws = keywords(prompt)
    print("keywords:", kws)
    for kw in kws:
        c = candidates(kw)
        print(f"  {kw}: {c[:8]}")
        if c:
            fetch_svg(c[0])
            print("  saved", c[0])
