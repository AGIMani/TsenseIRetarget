# A3.2 with ID 关节重定向 SDK

这个 Linux x86_64 动态库接收一只手的 21 个三维关键点，输出 20 个 URDF 关节角。输入单位为米，输出单位为弧度。SDK 提供 C ABI，C 和 C++ 应用共用同一份头文件。客户侧只需提供关键点，SDK 的工作到关节角为止。

## 先运行左右手示例

在 Ubuntu 22.04 x86_64 验证。将压缩包解压后执行以下命令。示例已编译，会从包内的 lib 目录加载动态库。运行机器需要标准 Linux 运行库、zlib 和 libstdc++.so.6（支持 GLIBCXX_3.4.29）。OpenBLAS 等原生数值依赖已放在 lib 目录，部署时请复制整个 lib 目录。运行示例无需编译器、Python、ROS、相机或 GPU。

```sh
tar -xzf tsensei-retarget-1.1.0-linux-x86_64.tar.gz
cd tsensei-retarget-1.1.0-linux-x86_64
./bin/retarget_example left models/robot_keypoints_21.yaml wrist examples/left_fist.xyz
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_fist.xyz
```

示例每次输出表头 `joint_name,angle_rad` 和 20 个关节角。可用自己的 .xyz 文件替换示例输入，每行依次为一个关键点的 x、y、z。

## 选择对指吸引模式

新建左右手句柄都使用 A3.2 with ID 的原版默认配置。当拇指接近其他指尖时，求解器会增加对指吸引。SDK 1.1.0 支持在运行时关闭吸引。两种模式共用同一动态库和标定文件。下列命令对同一帧右手拇指与食指靠近的输入分别求解。

```sh
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_pinch.xyz default
./bin/retarget_example right models/robot_keypoints_21_right.yaml wrist examples/right_pinch.xyz off
```

使用随包右手标定时，输出中的 `index_mcp_flexion_joint` 在默认模式为 0.25 rad，关闭后约为 1.070729 rad。

| 客户要使用的模式 | C / C++ 调用 | 示例最后一个参数 |
|---|---|---|
| 原版默认配置 | 创建句柄后可直接求解。关闭后，调用 `tsr_set_pinch_enabled(hand, 1)` 可恢复 | `default` 或省略 |
| 完全关闭对指吸引 | 创建句柄后调用 `tsr_set_pinch_enabled(hand, 0)` | `off` |

关闭时，拇指与食指、中指、无名指、小指之间的四组吸引权重均为零。五个指尖仍按标定权重跟踪输入位置。左右手可以各选一种模式，调用返回 `TSR_OK` 表示成功。切换模式会清空该句柄的上一帧状态，下一帧按新模式起算。重复设置相同模式会保留连续帧历史。`tsr_reset` 和重新加载标定均会保留所选模式。请在同一句柄的两次求解之间串行调用开关。

使用随包发布的两份标定，可在客户机器上分别验证两种模式：

```sh
OPENBLAS_NUM_THREADS=1 ./bin/verify_retarget validation/reference.bin \
    models/robot_keypoints_21.yaml models/robot_keypoints_21_right.yaml
OPENBLAS_NUM_THREADS=1 ./bin/verify_retarget validation/reference-pinch-off.bin \
    models/robot_keypoints_21.yaml models/robot_keypoints_21_right.yaml off
```

两条命令的预期结果均为 `23040 joint values checked; 0 bitwise differences`，退出码为 0。基准保存了原版在对应模式和发布标定下的输出，客户更新标定后应为新标定重新生成参考数据。

| 包中位置 | 用途 |
|---|---|
| lib/libtsensei_retarget.so | 供 C/C++ 链接的动态库，部署时一并复制 lib 目录内的版本文件与符号链接 |
| include/tsensei_retarget.h | 公共函数、状态码、手侧和坐标系常量 |
| bin/retarget_example、examples/retarget.c | 可执行示例及对应的完整 C 源码 |
| models/robot_keypoints_21.yaml、models/robot_keypoints_21_right.yaml | 左、右手独立的运行时标定文件 |
| models/left.urdf、models/right.urdf | 与库内运动学对应的 URDF，可用来核对关节轴、限位及标定连杆 |
| validation/ | 与上游 Python 求解器逐帧对比的中文报告和逐关节数据 |

## 接入一个已有项目

包含 `tsensei_retarget.h` 并链接 `tsensei_retarget`。例如，从解压目录用系统的 C 编译器重新构建示例：

```sh
cc -std=c11 examples/retarget.c -Iinclude -Llib -ltsensei_retarget \
   -Wl,-rpath-link,lib -Wl,-rpath,'$ORIGIN/../lib' -o bin/retarget_local
./bin/retarget_local left models/robot_keypoints_21.yaml wrist examples/left_fist.xyz
```

C++ 工程可以直接包含同一头文件。下例展示一只手的调用顺序，`xyz` 由客户输入模块填好 63 个 double，每个点的 x、y、z 相邻存放。生产应用可从配置中传入标定文件的绝对路径。相对路径从进程的当前工作目录解析。

```c
#include "tsensei_retarget.h"
#include <stdio.h>

int process_sequence(const double *frames, size_t frame_count, const char *yaml_path) {
    tsr_handle *hand = NULL;
    int rc = tsr_create(TSR_LEFT, yaml_path, &hand);
    for (size_t f = 0; rc == TSR_OK && f < frame_count; ++f) {
        const double *xyz = frames + f * TSR_XYZ_COUNT;
        double q[TSR_JOINT_COUNT];
        rc = tsr_solve(hand, TSR_WRIST, xyz, TSR_XYZ_COUNT, q, TSR_JOINT_COUNT);
        if (rc != TSR_OK) break;
        for (size_t j = 0; j < TSR_JOINT_COUNT; ++j)
            printf("%zu,%s,%.9f\n", f, tsr_joint_name(hand, j), q[j]);
    }
    if (rc != TSR_OK) fprintf(stderr, "%s\n", tsr_last_error());
    tsr_destroy(hand);
    return rc;
}
```

- **左右手与连续帧**　每只手创建一个句柄。连续输入复用同一句柄，保留上一帧的求解状态。不同句柄可以并行使用，同一句柄上的求解、重置、重载和销毁需由调用方串行执行。开始一段独立动作时调用 `tsr_reset(hand)`。
- **关键点顺序**　0 为腕点，1–4 为拇指，5–8 为食指，9–12 为中指，13–16 为无名指，17–20 为小指。每根手指从近端排到指尖。
- **输入坐标系**　已对齐对应机器人腕坐标的米制点使用 `TSR_WRIST`，命令行参数为 `wrist`。MediaPipe 顺序的米制世界坐标使用 `TSR_MEDIAPIPE_WORLD`，命令行参数为 `world`，库会按手侧完成腕部对齐。摄像头像素或归一化图像坐标需要上游先重建为三维米制坐标。
- **输出顺序**　20 个值按新版 URDF 排列，依次是食指、中指、无名指、小指、拇指，每指 4 个。以 `tsr_joint_name(hand, j)` 查询第 j 个输出对应哪个关节。左右手使用相同的关节名称，由句柄区分手侧。
- **错误处理**　成功返回 `TSR_OK`（0）。1 表示参数、尺寸或输入错误，2 表示数值求解失败，3 表示内部错误，4 表示标定加载失败。失败后立即在同一线程读取 `tsr_last_error()`。求解失败时，输出缓冲区和上一帧状态保留。

## 重新标定和在线重载

库文件固定 20261116 型号的关节运动学。**21 个点的绑定连杆、连杆局部坐标和权重全部从调用方给出的 YAML 读取**。同一版本库可供不同标定的手使用。部署只需动态库和对应 YAML；URDF 与 hand_profile.yaml 供核对及参考端重算。

1. 复制对应手侧的 YAML 为新文件，保留 `hand_side`、`source_skeleton: mediapipe_hands_21`、`base_link: hand_base_link`、`unit: meter` 和 0–20 的点 ID。
2. 更新每个点的 `link`、`local_xyz` 或 `weight`。`local_xyz` 为该连杆局部坐标系中的三维米制偏移。合法连杆名可查同手 URDF。保留示例的模型版本标识 `model_id`。
3. 保存完整文件后，调用 `tsr_reload_calibration(hand, new_yaml_path)`。成功时新标定立即生效，下一帧以新初态求解。加载失败时，原标定和历史状态继续有效。也可在下次 `tsr_create` 时传入新文件。进程不会自动监视磁盘文件变化。

## 模型与标定来源

左手来自客户提供的 TsenseI_hand_left_20261116.zip。右手由同一左手运动链沿共享基坐标系的 y≈5.5 mm 平面镜像生成，关节转轴按镜像变换以保留相同角度的运动语义。两份运行时 YAML 分别从既有的左、右手 21 点标定迁移，按新连杆名称和基座坐标表达，保留两侧各自的局部点值。

随包左手标定已按确认的销轴位置修正中指 11 号点（DIP）。新版 CAD 在末节连杆坐标系中的销孔沿局部 z 轴，两侧孔环关于原点对称，第 11 点取销孔中心 `[0, 0, 0]` 米。左手其余点和右手继续使用各自迁移的标定。已有客户也可直接传入自己的外部标定文件。

## 从仓库重建动态库

在仓库根目录执行。开发机需要 CMake 3.22+、Eigen 3.4 开发头文件和 C/C++ 编译器。逐位复现要求 DAQP 使用参考版本的 C 编译器，本次使用 GCC 14.2.1 20250110（Red Hat 14.2.1-11），C++ 使用 Ubuntu GCC 11.4.0。首次配置会按 SHA-256 校验下载 DAQP、Qhull、LibYAML、向量数学内核和对应版本的原生 BLAS。仅编译或链接原生计算代码。关节运动学表已随仓库提供，配置、编译和运行均可在无 Python 环境中完成。

```sh
# 先设置 CC 与 CXX 为上述编译器，再执行
cmake -S native -B build/retarget -DCMAKE_BUILD_TYPE=Release
cmake --build build/retarget --parallel
cmake --install build/retarget --prefix "$PWD/build/sdk"
```

发布包带有对比报告。开发者可在仓库的 Python 参考环境运行 `native/validation/compare.py` 重新生成逐帧结果。具体命令见 validation/验证报告.md。随附第三方原生组件的许可文本见 licenses 目录。
