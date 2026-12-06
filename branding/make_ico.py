"""Packs export/vlp_icon_*.png into vlp_icon.ico and copies the icon into the
PC app package. Re-run after make_png.js. Needs Pillow (pip install pillow)."""
import os
import shutil

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.join(HERE, "export")
SIZES = [16, 24, 32, 48, 64, 128, 256]
imgs = [Image.open(os.path.join(EXP, f"vlp_icon_{s}.png")).convert("RGBA") for s in SIZES]
ico = os.path.join(HERE, "vlp_icon.ico")
imgs[-1].save(ico, format="ICO", sizes=[(s, s) for s in SIZES], append_images=imgs[:-1])
gui = os.path.join(HERE, "..", "pc_tool", "vlp_process", "gui")
shutil.copy(ico, os.path.join(gui, "vlp_icon.ico"))
shutil.copy(os.path.join(EXP, "vlp_icon_256.png"), os.path.join(gui, "vlp_icon.png"))
print("wrote", ico, "and copied icon into pc_tool/vlp_process/gui/")
