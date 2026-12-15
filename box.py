from build123d import *
from ocp_vscode import show

with BuildPart() as part:
    Box(40, 30, 10)                                     # 土台の直方体
    fillet(part.edges().filter_by(Axis.Z), radius=3)    # 縦のエッジ4本を丸める
    Cylinder(radius=5, height=10, mode=Mode.SUBTRACT)   # 中央に貫通穴

show(part)
