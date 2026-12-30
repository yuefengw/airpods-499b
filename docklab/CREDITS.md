# 来源和使用说明

## 外观模型

[Air Pods Pro](https://sketchfab.com/3d-models/air-pods-pro-40b434f607e24f52925dc27877751f1a) 由 [bashoot](https://sketchfab.com/bashoot) 发布，模型页与 GLB 元数据标注 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。发布者说明几何来自 Apple 的 [2019 年 AR 展示资源](https://www.apple.com/105/media/us/airpods-pro/2019/1299e2f5_9206_4470_b28e_08307a42f19b/quicklook/airpods_pro_ios13.usdz)。本项目采用 [Objaverse 收录的 GLB](https://huggingface.co/datasets/allenai/objaverse/resolve/main/glbs/000-000/40b434f607e24f52925dc27877751f1a.glb)，仅在首次重新渲染时按需下载并校验，仓库不附带原始网格。该条目并非 Apple 提供的仿真模型或开源授权声明。

修改包括拆分两耳、外壳和仓盖，重设局部坐标和比例，改变盖子张角，重做表面材质，将内部斜槽改为模拟直孔内衬。机械臂、托座、工作台、控制代码和碰撞场景另行制作。Apple 和 AirPods 名称仅用于说明外形。

## 方法与参考实验

- 翁家翌的 [Learning Beyond Gradients](https://trinkle23897.github.io/learning-beyond-gradients/) 说明怎样从失败轨迹和测试反馈更新策略程序。
- [Beating Neural Nets with Code](https://trinkle23897.github.io/beating-neural-nets/) 与 [Unitree 参考实现](https://github.com/Trinkle23897/beating-neural-nets/tree/e474aa969ba603e232554e2f2ac97b1f5824fb5d/unitree) 提供转笔任务。本仓库仅包含耳机归仓实验。
- 仿真回放的中文说明使用 [Noto Sans CJK SC Medium](https://github.com/notofonts/noto-cjk/tree/main/Sans/OTF/SimplifiedChinese)。字体未打包。
