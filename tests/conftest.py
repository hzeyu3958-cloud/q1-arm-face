# -*- coding: utf-8 -*-
"""pytest 公共夹具：把仓库 arm_look/ 加进 sys.path。

测试只 import 本次修改的仓库文件（不依赖 DDC 工作区、不依赖板子）。
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARM = os.path.join(ROOT, 'arm_look')
for p in (ROOT, ARM):
    if p not in sys.path:
        sys.path.insert(0, p)
