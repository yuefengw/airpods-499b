# AirPods in 499 bytes

**499 字节的 Python 控制策略，512 组 MuJoCo 仿真中成功归仓 499 组。** 两个 499 纯属巧合。

[看 24 秒原速回放](https://raw.githubusercontent.com/yuefengw/airpods-499b/main/docklab/characters/AirPods-499B.mp4) · [完整策略](docklab/characters/policy499.py) · [可读版](docklab/characters/explained.py) · [逐局记录](docklab/characters/results) · [实验说明](docklab/characters/README.md)

[![第 13 秒，机械臂正在给左耳找孔。右侧显示当前执行的字符和第 7 次换位的方向。](docklab/characters/panel.jpg)](https://raw.githubusercontent.com/yuefengw/airpods-499b/main/docklab/characters/AirPods-499B.mp4)

视频里，左耳第一次探孔时偏了约 9.2 毫米。机械臂抬起一点，挪一下，再往下试。换了 9 个位置才放进去。右耳只偏了 1.3 毫米，一次就进了。

## 机械臂怎么知道自己卡住了？

开局只给一次带噪声的位置和朝向，左右耳身份已知。之后，策略每 10 毫秒输出一组六个电机的位置目标，能读到的反馈只有升降轴高度。

```python
b'|((||XXXAA|'
b'O=*Am$!-D#p'
```

每一列是一个动作阶段。上面一行编码目标高度，下面一行编码持续时间。比如第 3 列的 `(` 和 `*` 表示在约 69 毫米处夹紧，持续 420 毫秒。左右耳共用这 11 列，夹取位置和仓孔位置互为镜像。

第 8 列是例外。夹爪每次只向实测高度下方 0.3 毫米探一步。450 毫秒后，如果升降轴还高于 146 毫米，就抬起夹爪，按下面这一行算下一个落点，再试一次。

```python
w=r**.5/390*exp(-2.4j*r)
```

复数的实部和虚部分别是桌面上两个方向的偏移量，单位为米。第 `r` 次换位时，半径随 √r 增长，方向每次转约 137.5°。视频右侧逐个亮起的点就是这些目标位置。最多换位 23 次。

## 缩短代码的代价

| 测试 | 499 B 双耳成功 | V8 双耳成功 | 499 B 平均用时 | V8 平均用时 |
|---|---:|---:|---:|---:|
| 标准 | 499/512 (97.46%) | 500/512 (97.66%) | 20.45 s | 14.57 s |
| 加重、减摩擦、缩小孔径 | 112/128 (87.50%) | 128/128 (100%) | 24.21 s | 15.86 s |

两只耳机都要被夹起、放入各自的孔中，夹爪撤离后稳定 0.5 秒才算成功。短策略在标准测试中比 V8 少成功一组，速度更慢，压力测试中多失败了 16 组。短策略有 40 秒时限，超时计失败。详见[评分条件与对照](docklab/characters/README.md#实验)。

499 字节计入 [policy499.py](docklab/characters/policy499.py) 的全部内容，包括导入、常量和末尾换行。Python、NumPy、仿真场景、初始观测、评测器和渲染器另计。回放使用保存的轨迹，策略运行时无法读取轨迹。

**这是仿真任务。** 夹具约为实物的三倍，耳机直立在浅托座上，充电盒固定开启，仓孔简化为直孔。外观网格只用于回放。没有在真机上测试。

## 复现

使用 Python 3.11。从仓库根目录执行，无需显卡或外观模型。

```sh
python3.11 -m venv .venv
. .venv/bin/activate
python -m pip install -r docklab/requirements.txt
cd docklab/characters
wc -c policy499.py
python explained.py
python score.py demo
```

`explained.py` 会逐一核对演示中的 2,396 组控制指令。`score.py demo` 从种子 3 重新运行物理仿真，输出到 `rerun/demo/499/`。完整测试和视频渲染命令见[复现步骤](docklab/characters/README.md#复现)。

灵感来自翁家翌的 [Learning Beyond Gradients](https://trinkle23897.github.io/learning-beyond-gradients/) 和 [Unitree 灵巧手转笔](https://github.com/Trinkle23897/beating-neural-nets/tree/e474aa969ba603e232554e2f2ac97b1f5824fb5d/unitree)。外观基于 bashoot 发布的 [Air Pods Pro](https://sketchfab.com/3d-models/air-pods-pro-40b434f607e24f52925dc27877751f1a)（CC BY 4.0），做了分件、缩放、材质与仓内结构修改。见[来源与署名](docklab/CREDITS.md)。
