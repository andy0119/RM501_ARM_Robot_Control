"""中英文切換。設定存在 language.txt，切換後程式會重新開啟。
   Language switch. The choice is saved in language.txt and the program restarts to apply it."""
import json
import os

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FILE = os.path.join(_HERE, "language.txt")
NAMES = {"zh": "中文", "en": "English"}


def _read():
    v = os.environ.get("RM501_LANG", "")        # 測試用
    if not v:
        try:
            with open(FILE, encoding="utf-8") as f:
                v = f.read().strip()
        except OSError:
            v = "zh"
    return v if v in NAMES else "zh"


LANG = _read()
_EN = {}
if LANG == "en":
    with open(os.path.join(os.path.dirname(__file__), "lang_en.json"), encoding="utf-8") as f:
        _EN = json.load(f)


def tr(s):
    """把中文字串換成目前語言。沒有翻譯的就原樣顯示。"""
    return _EN.get(s, s) if _EN else s


def save(lang):
    with open(FILE, "w", encoding="utf-8") as f:
        f.write(lang)


def readme():
    return os.path.join(_HERE, "README_EN.md" if LANG == "en" else "README.md")
