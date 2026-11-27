# TsenseIRetarget

TsenseIRetarget 是为 **A3.2 with ID** 灵巧手提供的 C++ 动态库，通过 C 接口接收单手 21 个三维关键点（米），输出 20 个 URDF 关节角（弧度）。左右手分别加载各自的 YAML 标定，可以独立开启或关闭对指吸引。

## 运行左右手示例

仓库包含 Linux x86_64 预编译库和示例，已在 Ubuntu 22.04 x86_64 验证。运行时无需安装 Python 或编译 SDK。

```sh
git clone https://github.com/AGIMani/TsenseIRetarget.git
cd TsenseIRetarget
./bin/retarget_example left  models/robot_keypoints_21.yaml       wrist examples/left_fist.xyz
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_fist.xyz
```

两条示例命令各输出一行 `joint_name,angle_rad` 表头和 20 个关节角。要测试自己的数据，可将示例文件替换为腕坐标系下的 21 行 `x y z`，单位为米，点序采用 MediaPipe Hands。

## 切换对指吸引

默认开启对指吸引。下面两条命令对同一帧右手输入分别使用默认配置和完全关闭吸引的配置。

```sh
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_pinch.xyz default
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_pinch.xyz off
```

C 或 C++ 程序可调用 `tsr_set_pinch_enabled(hand, 0)` 关闭该手的吸引，传入 `1` 恢复默认。切换模式时，该手从下一帧重新开始跟踪。重新标定后，可用 `tsr_reload_calibration` 加载新的 YAML。调用顺序、坐标约定和链接命令见[中文接入说明](README.zh-CN.md)。[C 接口头文件](include/tsensei_retarget.h) · [完整 C 示例](examples/retarget.c)

## 验证安装

在仓库根目录运行自检，分别对照原版 Python 在默认和关闭模式下的参考结果。

```sh
OPENBLAS_NUM_THREADS=1 ./bin/verify_retarget validation/reference.bin \
    models/robot_keypoints_21.yaml models/robot_keypoints_21_right.yaml
OPENBLAS_NUM_THREADS=1 ./bin/verify_retarget validation/reference-pinch-off.bin \
    models/robot_keypoints_21.yaml models/robot_keypoints_21_right.yaml off
```

使用随包标定时，两次自检的预期输出均为 `23040 joint values checked; 0 bitwise differences`。[逐帧对比与验证报告](validation/验证报告.md)
