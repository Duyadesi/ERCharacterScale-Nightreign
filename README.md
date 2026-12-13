# ERCharacterScale · 黑夜君临移植版

用于《艾尔登法环 黑夜君临》（ELDEN RING NIGHTREIGN）角色模型制作的**离线骨骼比例工具**。调整肩宽、手臂和手指比例后，可用同一段动作对比调整前后的骨骼矩阵、手腕位移和握持点偏移。

**法环原作者：[KamiyamaShiki0704](https://github.com/KamiyamaShiki0704) · [ERCharacterScale 原项目](https://github.com/KamiyamaShiki0704/ERCharacterScale) · [原版重定向说明](https://github.com/KamiyamaShiki0704/ERCharacterScale/blob/v2.55.1/docs/EQUIPMENT_RETARGET.md)**

[下载 Windows x64 版](https://github.com/Duyadesi/ERCharacterScale-Nightreign/releases/latest) · [比例示例](examples/proportions.json)

## 怎么用

这是面向 MOD 制作者的命令行工具。请先将自己的 HKX、FLVER 和动画数据导出为下面的 JSON 格式。工具不直接读写游戏二进制文件，不会自动把结果应用到游戏中。

解压下载包，在该目录打开 PowerShell，准备好输入文件后执行：

```powershell
.\ercs-nightreign-fit.exe clips HKX.json FLVER.json clips.json examples/proportions.json poses.json
```

- `HKX.json`、`FLVER.json`：分别是源角色与目标模型的骨骼数组。每项包含 `name`、`parent`（父骨索引，根为 -1）和 `matrix`（局部绑定矩阵，按列排列的 16 个数字）。需要匹配的双手及手臂骨骼命名。
- `clips.json`：动作数组，每项包含 `clip`、`duration`、`tracks`（源骨骼索引数组）和 `frames`。每帧包含 `frame` 和与轨道一一对应的 `trs` 数组。每条 TRS 依次为位移 XYZ、旋转四元数 XYZW、缩放 XYZ。
- `examples/proportions.json`：左右成对指定倍率，范围 0.5–1.5。支持 `Clavicle`、`UpperArm`、`Forearm`、`Hand` 以及存在的 `Finger01` 至 `Finger42` 指节（末位为 1 或 2）。示例将锁骨与手部骨骼的局部位移分别乘以 1.05 和 1.10。
- `poses.json`：输出文件，包含原始与调整后的绑定矩阵、逐帧蒙皮矩阵、平移补偿和握持点数据。请选择新的输出路径，避免覆盖已有文件。

## 编译与来源

使用支持 Rust 2024 edition 的稳定工具链，运行 `cargo build --release --locked`，测试用 `cargo test --locked`。

本项目是非官方移植，使用 [ERCharacterScale v2.55.1 的求解器](https://github.com/KamiyamaShiki0704/ERCharacterScale/tree/dfd141104fac17eb6e133b8918ef992d7224e508/src)，增加黑夜君临离线数据适配、比例配置和动作对比输出。保留上游 MIT 版权声明，移除依赖私有样本的测试。感谢原作者及贡献者。

[MIT 许可](LICENSE) · [第三方依赖声明](THIRD_PARTY_NOTICES.md)
