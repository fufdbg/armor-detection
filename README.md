# 第三讲（下）作业：实时装甲板识别

二维目标检测是一个受场景与资源约束的逆问题。本作业把"如何自主设计检测流程"落到一套可构建、
可复现、可验证的工程实现上：无状态检测核心库 + 独立接口包 + ROS 2 检测节点 + 离线复跑工具。

- 离线帧：**检出近处红色「4」与远处蓝色「2」两块装甲板，颜色正确、0～3 编号正确、无漏检无误检**
  （见 `docs/result_offline.png`）。
- 实机链路：相机节点 / 序列源 → 检测节点 → `ArmorArray` 话题 + 结果图 + 同屏面板；
  四种输入状态的发布行为按第 6.3 节状态表逐条验证（21 项端到端检查全部通过）。
- 核心库只依赖 OpenCV，离线程序与 ROS 节点共享同一份库、同一份参数文件。

![offline result](docs/result_offline.png)

---

## 0. 作业要求对照

| 要求 | 实现 | 证据 |
|---|---|---|
| 核心库解耦（6.1） | `armor_detector` 为纯 OpenCV 静态库，不含 rclcpp / cv_bridge / ROS 消息头；无状态、不写文件、不在输入图上绘图 | `src/armor_detector/`；`detector.hpp` 仅 include OpenCV |
| 双入口复用同一份库 | 离线程序与 ROS 节点都链接 `armor_detector_core` | `src/*/CMakeLists.txt` |
| 独立接口包 + 三条消息契约（6.2） | `armor_interfaces/msg/Armor.msg`、`ArmorArray.msg`；一帧一条、透传 header、四点定长有序、空数组 | 见第 6 节 |
| 原图订阅 QoS `keep_last(1)` | `rclcpp::SensorDataQoS().keep_last(1)`，显式写在节点里 | `detector_node.cpp` |
| 绘图在独立副本 | `drawDetections()` 内部 `clone()`；原图 `toCvShare` 只读 | `result_io.cpp` |
| 异常帧 / 空图记录日志并跳过 | 宽高为 0、数据长度不匹配、转码异常均 `RCLCPP_ERROR` 并 return，不发布 | 第 5.2 节状态表 C |
| 四类输入状态（6.3） | 有目标→非空数组；无目标→空数组；无新帧→不发布；坏帧→不发布 | `tools/e2e_test.py` C/D/F |
| 设计记录（7.2.1） | 目标与干扰、成像与曝光、特征分布、逐级通过表、失效边界 | 第 3 节 |
| 离线检测（7.2.2） | 原图坐标、颜色正确、0～3 标注、无漏检误检 | `docs/result_offline.png` |
| 参数管理 | 离线与相机各一份参数文件，README 说明差异 | `src/armor_detector/config/{offline,camera}.yaml` |
| 实机检测（7.2.3） | MVS 工业相机节点 + 检测节点 launch；无相机时用同契约的序列源完成全链路演示 | 第 5 节 |
| 同帧留样 + 离线复跑 | `~/snapshot` 服务，同一回调内成对写出原图/结果图/JSON/header；离线复跑逐点一致 | `docs/snapshot_example/` |
| 提交无构建产物 | 不含 `build/ install/ log/` | 交付目录 |

---

## 1. 目录结构

```
.
├── src/
│   ├── armor_interfaces/          # 独立接口包（Armor / ArmorArray）
│   ├── armor_detector/            # 无状态核心库 + 离线程序 + 单元测试 + 参数
│   │   ├── include/armor_detector/
│   │   ├── src/{detector,params,result_io,offline_main}.cpp
│   │   ├── test/test_detector.cpp
│   │   └── config/{offline,camera}.yaml
│   ├── armor_detector_ros/        # ROS 2 检测节点 + launch
│   └── armor_camera/              # V4L2 相机节点 + MVS 工业相机节点 + 图像序列播放器
├── start_demo.sh                  # 一键实机演示（相机 + 检测 + 面板）
├── assets/                        # 离线帧（720×432）与演示序列
├── tools/                         # 端到端测试 / 特征与边界分析 / 曝光测量
└── docs/                          # 结果图、测量数据、留样
```

## 2. 构建与运行

环境：Ubuntu + ROS 2 Humble + OpenCV 4.5.4 + C++17。

> ⚠️ **工作区路径必须是纯 ASCII**。ROS 2 的 `rosidl` 生成器在含中文的路径下会报
> `list index: 1 out of range` 并失败（本机工作区路径含"文档"，已实测复现）。
> 把整个目录复制到 ASCII 路径再构建即可：
>
> ```bash
> cp -r <this_dir> ~/armor_ws && cd ~/armor_ws
> ```

```bash
source /opt/ros/humble/setup.bash

# 构建（含单元测试）
colcon build --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select armor_detector && colcon test-result --verbose

# 离线检测（作业图）
./install/armor_detector/lib/armor_detector/armor_detector_offline \
  --input assets/offline_frame.jpg \
  --params src/armor_detector/config/offline.yaml \
  --out-marked docs/result_offline.png \
  --out-json   docs/result_offline.json \
  --out-panel  docs/panel_offline.png \
  --repeat 200
```

离线程序输出：

```
stats: contours=40 bars=7 pairs=3 verified=2 final=2
armor[0] RED  score=0.984 corners=[(291.50,126.40),(353.50,127.17),(353.50,152.40),(291.50,151.30)]
armor[1] BLUE score=0.984 corners=[(596.50,96.00),(622.00,96.00),(622.00,107.00),(596.50,107.00)]
mean detect time: 0.439 ms (200 runs)
```

### 2.1 相机 + 检测节点

```bash
# 真实相机（V4L2），检测参数用 src/armor_detector/config/camera.yaml
ros2 launch armor_detector_ros camera.launch.py device:=0 width:=1280 height:=1024 fps:=60.0
```

### 2.1.1 工业相机：Hikrobot MV-CA013-21UC（USB3 Vision）

这台相机走 USB3 Vision，不是 UVC，**不会出现 `/dev/video*`**，所以用
`mvs_camera_node`（MVS SDK，`/opt/MVS`）而不是 `camera_node`。原生 1280×1024、BGR8，
实测约 46 fps（`ros2 topic hz /image_raw`）。

最省事的方式（构建后一条命令，自动开面板，q 退出）：

```bash
EXPOSURE_US=15000 ./start_demo.sh
```

手动分步：

```bash
# 终端 1：只看相机画面（先调曝光与对焦）
ros2 run armor_camera mvs_camera_node --ros-args -p exposure_us:=15000.0 -p gain_db:=0.0

# 终端 2：看图（best effort，rqt_image_view 黑屏时用它）
python3 tools/view_topic.py --topic /image_raw

# 终端 3：相机 + 检测（检测参数用 camera.yaml）
ros2 launch armor_detector_ros mvs.launch.py exposure_us:=15000.0 gain_db:=0.0
python3 tools/view_topic.py --topic /armor_detection/panel
ros2 topic echo /armor_detection --once
```

参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `serial` | 空 | 空=第一台；本机为 `00DA5179506` |
| `width` / `height` | 0 / 0 | 0=原生 1280×1024，可设 ROI 降带宽 |
| `exposure_us` | -1 | 手动曝光（µs）；-1 保持相机当前值 |
| `gain_db` | -1 | 手动增益（dB）；-1 保持 |
| `fps` | -1 | 采集帧率；-1 不限制 |
| `grab_timeout_ms` | 1000 | 取流超时 |

曝光经验值：**室内反射光目标 8～20 ms；自发光灯条 1～5 ms**。先把背景压暗、灯条不过曝，
再谈阈值。相机是独占访问，MVS Viewer 开着时节点会报 `MV_CC_OpenDevice failed`。

现场样件的两个常见坑：

- **灯条必须接近竖直**（单灯条倾角上限 30°）。横放/倒放的板会在单灯条筛选级被直接拒掉，
  表现为 `contours` 很多但 `bars=0` 或 `pairs=0`。
- **数字比灯条暗太多**时（例如数字灰度 ~40、灯条已接近饱和），末级数字证据要求数字达到
  灯条亮度的 45%，会失败。这种样件用 `camera_dim.yaml`（关闭数字证据，只靠几何 + 颜色）：

  ```bash
  CONFIG=src/armor_detector/config/camera_dim.yaml ./start_demo.sh
  ```

  数字正常明亮（反光/背光）的样件仍应使用 `camera.yaml`，保留末级证据。

### 2.2 无相机时的等价演示链路

本环境没有 `/dev/video*`，因此用**同一话题契约**的图像序列源代替相机：三帧依次为
"目标入镜 → 移出只剩背景 → 平移后重新入镜"（`assets/demo_sequence/`，720×432）。

```bash
# 终端 1：序列源 + 检测节点（含同屏面板）
ros2 launch armor_detector_ros demo.launch.py image_dir:=assets/demo_sequence

# 终端 2：看检测消息
ros2 topic echo /armor_detection

# 终端 3：同屏看原图 | 结果图 | 检测消息内容
ros2 run rqt_image_view rqt_image_view /armor_detection/panel
```

### 2.3 同帧留样与离线复跑

```bash
# 触发下一帧留样（原图 / 结果图 / 检测 JSON 一起写出，header 一并记录）
ros2 service call /armor_detector/snapshot std_srvs/srv/Trigger "{}"

# 用离线程序复跑留样原图，输出必须与现场 JSON 逐点一致
./install/armor_detector/lib/armor_detector/armor_detector_offline \
  --input  docs/snapshot_example/1797054244_954008952_original.png \
  --params src/armor_detector/config/offline.yaml \
  --out-json /tmp/replay.json
diff <(python3 -c "import json;d=json.load(open('docs/snapshot_example/1797054244_954008952_result.json'));print(d['armors'])") \
     <(python3 -c "import json;d=json.load(open('/tmp/replay.json'));print(d['armors'])")
```

`docs/snapshot_example/` 中现场 JSON 与离线复跑 JSON 的四点坐标完全相同（误差 0，阈值 1e-3）。

### 2.4 自动化验证

```bash
# 7 项核心库单元测试
colcon test --packages-select armor_detector

# 21 项端到端检查 + 延迟测量（会自行拉起检测节点）
python3 tools/e2e_test.py \
  --node      ./install/armor_detector_ros/lib/armor_detector_ros/armor_detector_node \
  --config    src/armor_detector/config/offline.yaml \
  --image-dir assets/demo_sequence \
  --offline-bin ./install/armor_detector/lib/armor_detector/armor_detector_offline \
  --publish-panel --summary-json docs/e2e_summary.json

# 队列深度对照实验（T_cam=20 ms, t_proc=45 ms）
python3 tools/e2e_test.py ... --mode latency --publish-fps 50 --slowdown-ms 45 --qos-depth 4
```

---

## 3. 设计记录

### 3.1 问题定义：下游到底要什么

输出契约沿用第 1.2 节：

```
D(I) = [(c1, K1), (c2, K2), ..., (cn, Kn)]
Ki = (p0, p1, p2, p3)   # 0 左灯条上端, 1 右灯条上端, 2 右灯条下端, 3 左灯条下端
```

- `n` 未知，**且 `n = 0` 是合法正确输出**：有效画面无目标时发布空数组；读图失败/空图属于输入异常，
  不能混作 `n = 0`（节点里分开处理，见 5.2）。
- 实例之间无序、实例内部四点有序；坐标一律还原到**原图像素坐标系**、保留浮点精度。
- 下游 PnP 对点序极敏感（错一位 2 m 可解成 0.91 m），因此"点序契约"在本实现里是一等公民，
  有专门的单测（水平翻转后点序仍正确）。

自瞄场景的四条硬约束（第 1.3 节）在本实现中的落点：

| 约束 | 本实现的落点 |
|---|---|
| 像素级关键点 | 先粗后精：`minAreaRect` 粗定位 + 沿灯条主轴 50% 亮度过零点亚像素细化（近处灯条） |
| 点序语义 | 每根灯条内部按"上端/下端"排序，而不是"四点按 y 分上下再按 x 排序" |
| 错报比漏报贵 | 末级数字证据 + 部件独占去重，宁可在末级收紧 |
| 实时预算 | 单帧 0.44 ms（720×432，纯检测），节点 proc 中位数 4.55 ms（含绘图与面板发布） |

### 3.2 目标与干扰分析

![offline frame](assets/offline_frame.jpg)

**装甲板可利用的物理与几何性质**

| 维度 | 本帧观察 |
|---|---|
| 光源属性 | 两侧灯条自发光；数字贴纸与板面反射环境光 |
| 颜色 | 灯条红/蓝；数字白；**红灯条芯部过曝接近白**（实测 `(B,G,R)=(242,247,255)`） |
| 局部形状 | 灯条细长矩形；近处约 6×25 px，远处约 5×12 px |
| 拓扑结构 | 两灯条近似等长、平行、同高；间距/灯条长 ≈ 2.3～2.5 |
| 实物尺度 | 小装甲板灯条间距 135 mm、灯条长 55 mm（26 赛季） |
| 不变量 | 长度比值、夹角、拓扑连接、灯条相对紧邻背景的亮度 |

**本帧实际存在的干扰物**（都能在结果图上看到）

| 干扰物 | 与目标共同点 | 本实现如何排除 | 在哪一级 |
|---|---|---|---|
| 左侧红色场地灯柱（x≈150、190） | 红色、细长、近似竖直、成对 | 间距/长度比 3.9～6.6，超出 [1.1,3.6] | 几何配对 |
| 右侧第三根红色灯条（x≈440） | 红色、细长 | 与真实右灯条间距/长度比 4.1，超界；且中间无数字 | 几何配对 |
| 右上蓝色指示光（x≈646） | 蓝色、自发光、细长 | 与相邻蓝灯条配成对后，**中间无数字**，数字证据淘汰 | 末级判别 |
| 白色数字「4」本体 | 高亮、竖直尺寸大 | 长宽比 1.34 < 1.6，不是灯条 | 单灯条筛选 |
| 蓝色场地环境光/反光 | 偏蓝 | 亮度不足或形状不符 | 阈值/形状 |

### 3.3 成像策略与曝光对照

自发光目标的第一手段是**缩短曝光**：背景反射光随曝光线性下降，灯条仍保持高亮度，
同时缩短拖影、保留颜色。原则是"能在成像端拉开信噪比的，不留给软件硬修"。

本环境没有相机，无法现场录制不同曝光挡位。作为替代，对提供的离线帧做**线性曝光缩放 + 截断**
（物理上对应曝光时间的比例变化），用同一套测量口径统计灯条区域与背景区域读数：

| 曝光缩放 | 全图平均灰度（背景） | 灯条区域中位数 | 灯条区域最大值 | 数字区域平均 | 检测结果 |
|---|---|---|---|---|---|
| 0.5× | 11.98 | 98 | 127 | 49.6 | 0（灯条整体低于阈值 150） |
| **1.0×（离线帧）** | **24.42** | **197** | **254** | **99.7** | **2（RED+BLUE）** |
| 1.6× | 38.07 | 255 | 255 | 134.4 | 2（RED+BLUE） |

完整扫描（0.2×～2.0×）见 `docs/exposure_table.csv` 与 `docs/exposure_sweep.png`：

- 灯条中位数在 **0.75× 附近穿过阈值 150**；0.5× 时灯条中位数仅 98，整条链路在分割级就失效。
- **可用区间约 0.7×～2.0×**；1.3× 时出现 1 个误报（过曝让左上角蓝色反光凑出"成对灯条 + 数字"的
  伪证据），2.0× 时远处蓝板丢失（灯条与数字过曝粘连）。这正是"阈值与曝光强耦合"的直接体现。
- 表头读数说明：`bar_median` 是两根灯条矩形内像素中位数，`bar_max` 是最大值，`background_mean`
  是全图平均（画面大部分为背景）。0.5× 的灯条最大值 127 < 150，与"一根也检不出"一致。

> 实机标定方法：用 `tools/measure_exposure.py` 对同一场景不同曝光挡位的录像帧重复上表测量，
> 选择"背景平均灰度 < 30、灯条中位数 > 170、数字区域平均 > 40"的挡位。
> 相机节点 `camera_node` 暴露 `auto_exposure`、`exposure`、`gain` 三个参数，先自动曝光看读数，
> 再切手动锁定。本机无相机，`src/armor_detector/config/camera.yaml` 中的阈值是**待现场标定的初值**。

### 3.4 分割依据与分布测量

不使用"转灰度→模糊→二值化"的固定套路，而是先测目标/背景分布再定特征。以离线帧为例
（目标像素=灯条矩形内亮度>40 的像素；背景=两块装甲板区域以外的全部像素）：

![feature distribution](docs/feature_distribution.png)

| 像素条件 | 保留的红色灯条像素 | 误放进的背景像素 | 保留的蓝色灯条像素 | 误放进的背景像素 |
|---|---|---|---|---|
| 灰度 > 60 | 357（93%） | 5744 | 128（97%） | 5744 |
| 灰度 > 100 | 321（84%） | 3099 | 119（90%） | 3099 |
| **灰度 > 150** | **260（68%）** | **196** | **94（71%）** | **196** |
| 灰度 > 200 | 207（54%） | 111 | 73（55%） | 111 |
| R−B > 60 | 152（40%） | 2209 | — | — |
| R−B > 100 | 33（9%） | 861 | — | — |
| B−R > 60 | — | — | 93（71%） | 2668 |
| B−R > 100 | — | — | 49（37%） | 116 |

由此得到三个直接结论：

1. **灰度 > 150 是主分割特征**：保留约 7 成灯条像素，同时把背景从 5744 压到 196 个像素。
   剩下的 196 个亮背景像素（灯管/反光）留给形状与末级判别处理，不在像素级死磕。
2. **颜色差单独做像素分割在本帧不划算**：红灯条芯部过曝发白，(R−B) 很小，按颜色差分割会出现
   空心轮廓（保留率仅 40%）。因此颜色**不下放到像素级**，而是在基元级用整根灯条的
   `mean(R−B)` 判色——既利用了颜色，又避开了过曝芯部。`|mean(R−B)| < 12` 判为"无稳定颜色"
   的白灯管并直接丢弃。
3. **自动阈值在此不成立**：灯条只占全图约 0.17%（515/311040 像素），Otsu 不存在双峰；
   自适应阈值适合"光照缓变 + 反光目标"，不适合已压暗背景的自发光目标。因此用固定阈值，
   并用第 3.3 节的曝光表说明它成立的成像条件。

预处理：**默认不加模糊、不加形态学**。理由是本帧短曝光下背景已经干净，而 7×7 均值会使细线中心
偏移约 1 px（远处目标约 9% 测距误差）；5×5 闭运算会直接填平 2～3 px 的远处灯条。
只有一处例外：若后续实机噪声实测超标，再按"核尺寸 < 最小目标尺度"的原则加 3×3 中值。

### 3.5 检测流程与逐级通过表

```
原图 I
 └─(1) 灰度阈值 150 → 外轮廓
     └─(2) 单灯条筛选：面积/长度/长宽比/倾角/颜色
         └─(3) 几何配对：同色、平行、长度比、间距比、垂直偏移、内部无第三根灯条
             └─(4) 末级判别：两灯条中间必须有"数字"独立证据
                 └─(5) 冲突消解：部件独占 + NMS
                     └─(6) 关键点：每根灯条取上下端点，必要时沿主轴亚像素细化
                         └─ D(I)
```

**逐级通过表（离线帧，灰度阈值 150）**

| 处理阶段 | 剩余候选总数 | 其中真目标 | 说明 |
|---|---|---|---|
| 阈值分割后的轮廓 | 40 | 灯条 4 根 | 含白色「4」大块、第三根红条、蓝色指示光等 |
| 单灯条筛选后 | 7 | 灯条 4 根 | 长宽比/倾角/颜色各去掉一批；假灯条 3 根 |
| 几何配对后 | 3 | 装甲板 2 块 | 2 真 + 1 假（蓝指示光与真蓝灯条配对） |
| 末级判别后 | 2 | 装甲板 2 块 | 假对被"中间无数字"淘汰 |

这张表同时用于诊断：

- **看右列（召回流失）**：真目标若在某一级减少，说明该级误杀。本帧四级均未丢真目标。
- **看左列（过滤效率）**：40 → 7 在最便宜的轮廓/形状级完成，高开销的末级只处理 3 个候选。

**逐级设计要点**

1. **单灯条（基元）**：`minAreaRect` 的 `width/height/angle` 会随姿态互换（图 5），所以从四个顶点
   直接算两条相邻边欧氏长度，长者为主轴；倾角由主轴与竖直方向夹角得到（本实现上限 30°）。
   优先用无量纲量（长宽比、倾角），带像素单位的长度下限 6 px 对应约 15 m 的最远工作距离。
2. **几何配对**：除了长度比、平行度、间距/长度比，还要求两灯条中心的连线**垂直于灯条主轴**
   （而不是简单的 `|dy|` 小）。这一点很关键：装甲板滚转时两灯条的 `|dy|` 会随滚转角增大，
   用 `|dy|` 会把滚转目标误杀。改成"垂直偏移"后，滚转 20° 仍能稳定检出（见 3.8）。
3. **独立新证据**：几何筛到边界仍有假候选时，不再收紧同维度阈值，而是引入"两灯条中间有白色数字"。
   实现为：取四点四边形中间 40% 的条带，统计灰度 > 0.45×较暗灯条亮度的像素比例，
   要求比例 ≥ 5% 且像素数 ≥ 6。假对（第三根蓝光）该比例 0.8%，真对为 42%（蓝）/75%（红）。
4. **关键点**：每根灯条取主轴两端为候选端点；近处灯条（≥14 px）沿主轴在原图灰度剖面上找
   50% 峰值过零点并线性插值到亚像素；远处 5×12 px 灯条不细化（辉光会让端点漂移 > 1 px）。
5. **点序**：每根灯条内部按"y 小者在上"取上/下端，再按左右分配 0/1/3/2。这比"四点按 y 分
   上下再按 x 排序"稳，因为后者在滚转约 22° 就会把 0/3 判反（讲义第 3.4 节实测）。本实现的上限是
   灯条倾角 30° + 滚转先验 45°。

**参数（`src/armor_detector/config/offline.yaml` 与 `camera.yaml` 的差异）**

| 参数 | offline | camera | 理由 |
|---|---|---|---|
| `gray_threshold` | 150 | 170 | 相机曝光/增益不同，按 3.3 节方法重标 |
| `min_bar_length_px` | 6 | 5 | 相机分辨率更高，最远工作距离按实际画幅重算 |
| `max_bar_width_px` | 24 | 30 | 近距离灯条更宽 |
| `min_color_chroma` | 12 | 15 | 相机白平衡更稳，可适当收紧 |
| 其余几何/数字/去重参数 | 相同 | 相同 | 都是无量纲比例，跨分辨率可直接复用 |

相机文件是**初值**，README 与注释里都写明了需要现场用 `tools/measure_exposure.py` 重标。
离线与现场的差异只允许出现在这份参数文件里，代码路径完全一致。

### 3.6 冲突消解

两类冲突分别处理，依据都是"同一物理对象/部件在输出里只能出现一次"：

1. **部件独占**：任一候选与已保留候选共享同一根灯条 → 抑制。这能解决"三根相邻灯条组成
   P(L1+L2)、Q(L2+L3)，外框几乎不重叠、NMS 放行两者"的问题（图 6 右）。
2. **NMS**：四边形外接框 IoU > 0.4 抑制，处理同一目标周围的多重候选（图 6 左）。

两条工程要求：

- **确定性**：候选按 `score` 降序、再按灯条索引升序排序，取舍只依赖可计算量（得分、几何误差、
  间距比），不依赖轮廓遍历顺序。
- **可审计**：`--out-json` 与节点日志都输出 `contours/bars/pairs/verified/final` 五级计数；
  被抑制的候选共享同一根灯条时可从计数变化定位。

### 3.7 失效模式与边界分析

用同一套离线参数在合成扰动上扫描（脚本 `tools/analyze_offline.py`，原始数据
`docs/boundary_results.json`）：

**边界 1：距离/分辨率极限**

| 图像缩放 | 等效距离倍数 | 检出 |
|---|---|---|
| 0.9× | 1.11 | RED + BLUE |
| 0.7× | 1.43 | RED + BLUE |
| **0.6×** | **1.67** | **RED + BLUE** |
| 0.55× | 1.82 | 仅 RED |
| 0.5×～0.4× | 2.0～2.5 | 仅 RED |

远处蓝板灯条约 11.5 px（按讲义 2.1.2 的尺度表对应约 8 m）。缩到 0.55× 时只剩约 6.3 px，低于 `min_bar_length_px = 6`，
在**单灯条筛选级**被误杀——这正是"带像素单位的阈值隐含了有效工作距离"的实例。按
`h ≈ f·H/Z`（f≈1667 px，灯条 55 mm），6 px 对应约 **15.3 m**。近处红板在 0.4× 仍可检出，
因为它缩后仍有约 10 px，说明**失效边界随目标距离而非整幅图统一变化**。

**边界 2：滚转角**

| 整图滚转 | 检出 |
|---|---|
| 0°/10°/20° | RED + BLUE |
| 25° | 仅 RED |
| 30° | 仅 RED |
| 35°/40°/45°/60° | 无 |

20° 仍稳定，25° 起远处蓝板先丢（灯条倾角接近 30° 上限 + 有效长度变短），35° 起灯条倾角超界，
在**单灯条筛选级**全部丢失。若把配对判据写成 `|dy|`，20° 就会失败——这是 3.5 节改为"垂直偏移"
的直接原因。翻滚超过约 45° 时"上端= y 更小"的先验失效，属于已知边界。

**边界 3：曝光**

| 曝光缩放 | 现象 | 失效层级 |
|---|---|---|
| ≤0.5× | 灯条整体低于阈值 | 分割 |
| 0.7× | 检出 2 块 | — |
| 1.0× | 检出 2 块 | — |
| 1.3× | 检出 3 块，**1 个误报**（左上蓝色反光凑出伪灯条对 + 伪数字） | 末级判别 |
| 1.6× | 检出 2 块 | — |
| 2.0× | 仅近处红板（远处过曝粘连） | 单灯条筛选 |

**边界 4：强干扰负例**

把两块装甲板用 inpaint 去掉、只留场地灯柱/地面反光/蓝色指示光（`assets/demo_sequence/02_out.png`），
流程输出 `n=0`：27 个轮廓、3 根"灯条"、0 个配对。说明"颜色 + 形状"仍会产生基元级假候选，
但**几何配对 + 数字证据**把它们挡住了；也说明末级判别不能省。

### 3.8 规则与学习方法的分工

本作业选择规则实现，理由是本帧的物理机理明确（自发光、稳定颜色、固定拓扑），且对算力与
局部边缘精度要求高；规则链路每一级都可打印中间量，便于按 3.7 节定位失效层级。

规则方法的失效边界是"先验假设越界"（3.7 节的三个边界）；学习方法的失效边界是"数据分布偏移"。
若后续换 YOLO 类模型，接口不变：`Detector::detect(I) -> D(I)`，只需把 (1)～(5) 换成网络推理，
并保持同一套输出契约、点序规范、NMS 与坐标还原。混合架构（网络定位 + 传统精定点）可以直接
在现有 `detector.cpp` 的 (6) 步插入，因为关键点细化只依赖灯条几何，不依赖候选来源。

---

## 4. 离线检测结果

![offline result](docs/result_offline.png)

| 实例 | 颜色 | score | 0 左上 | 1 右上 | 2 右下 | 3 左下 |
|---|---|---|---|---|---|---|
| 近处「4」 | RED | 0.984 | (291.50, 126.40) | (353.50, 127.17) | (353.50, 152.40) | (291.50, 151.30) |
| 远处「2」 | BLUE | 0.984 | (596.50, 96.00) | (622.00, 96.00) | (622.00, 107.00) | (596.50, 107.00) |

- 灯条长/间距：红 25.0 px / 62.0 px（比值 2.48），蓝 11.0 px / 25.5 px（比值 2.32），
  与实物 135/55=2.45 一致。
- 单帧检测 0.44 ms（720×432，200 次均值），结果图与 JSON 分别见
  `docs/result_offline.png`、`docs/result_offline.json`。
- 同屏面板（原图 + 结果图 + 消息内容）见 `docs/panel_offline.png`。

---

## 5. 实机检测

### 5.0 自己操作：实机检测步骤

> 关键前提：工作区路径必须是纯 ASCII（`rosidl` 在中文路径下会失败）。先复制一份：

```bash
mkdir -p ~/armor_ws
cp -r /home/fufdbg/文档/deepseek-harness/default-workspace/. ~/armor_ws/
cd ~/armor_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

1. **确认相机在**：`lsusb | grep 2bdf` 能看到 `MV-CA013-21UC`；MVS Viewer 先关掉（独占）。
2. **只看画面**：`ros2 run armor_camera mvs_camera_node --ros-args -p exposure_us:=15000.0`，
   另一个终端 `python3 tools/view_topic.py --topic /image_raw`。调曝光/增益/对焦，直到
   目标清楚、背景不惨白。
3. **对准目标**：真的装甲板样件最好；没有的话，把 `assets/offline_frame.jpg` 全屏显示在
   显示器上，相机对着屏幕拍也能跑通（曝光 8～15 ms）。
4. **启动检测**：`ros2 launch armor_detector_ros mvs.launch.py exposure_us:=15000.0`，
   看 `/armor_detection/panel` 与 `ros2 topic echo /armor_detection --once`。
5. **按逐级计数调参**：看节点日志的 `contours/bars/pairs/verified/final`。
   - `bars=0`：`gray_threshold` 太高，往 120～150 降；
   - `pairs>0` 但 `final=0`：数字证据没过，检查曝光（数字太暗/过曝会失败）；
   - `final` 有误报：把阈值收回，或收紧 `max_gap_length_ratio`。
   改 `src/armor_detector/config/camera.yaml`，重新 `colcon build` 或直接给节点传 `config_file`。
6. **留样复核**：`ros2 service call /armor_detector/snapshot std_srvs/srv/Trigger "{}"`，
   拿 `/tmp/armor_snapshots/*_original.png` 用离线程序复跑、看标注图、再调参。
7. **演示**：目标入镜→移出→换位再入镜；开关环境灯、拉远、倾斜，观察面板与消息变化；
   最后留一帧同帧样本，离线复跑必须一致。

### 5.1 启动链路

```bash
ros2 launch armor_detector_ros camera.launch.py device:=0
```

`camera_node`：`cv::VideoCapture(CAP_V4L2)`，发布 `sensor_msgs/Image`（`bgr8`）到 `/image_raw`，
`header.stamp = now()`、`header.frame_id` 可配；支持 `exposure`/`gain`/`auto_exposure`。
检测节点订阅 `/image_raw`，发布 `/armor_detection`、`/armor_detection/image`。

> 本机无 `/dev/video*`，真实相机链路未在本环境点亮；上面的命令与参数是交付的运行入口。
> 为验证同一条链路，`demo.launch.py` 用 `image_player` 以相同话题/QoS/消息类型供图，
> 下面的状态表与延迟数据都来自这条真实 ROS 链路（不是离线调用）。

### 5.2 四类输入状态（第 6.3 节状态表）

`tools/e2e_test.py` 用"发布一帧 → 等待对应 header.stamp 的一条消息"的握手方式逐帧验证
（图像订阅是 `keep_last(1)`，天然允许丢帧，因此不能用"发布帧数 = 消息数"来断言）：

| 运行状态 | 检测消息话题 | 结果图话题 | 验证结果 |
|---|---|---|---|
| 有效新帧，检出 n≥1 | ≥1，含 n 个实例 | 发布，含颜色与 0～3 | A 阶段 10/10 帧 n=2 |
| 有效新帧，未检出（n=0） | 发布，`armors` 为空数组 | 发布无标注新图 | B 阶段 10/10 帧 n=0 |
| 未收到新帧 | 不发布 | 不发布（不复发旧帧） | D 阶段 1.2 s 内 0 条 |
| 空图/损坏/转码失败 | 不发布，记错误日志 | 不发布 | C 阶段 5 个空帧 0 条，日志 5 条 ERROR |

动态演示（入镜 → 移出 → 换位重新入镜，重复 3 轮）的消息序列：

```
2,2,2,2, 0,0,0,0, 2,2,2,2,  2,2,2,2, 0,0,0,0, 2,2,2,2,  2,2,2,2, 0,0,0,0, 2,2,2,2
```

换位后 0 号点从 (291.5,126.4) 移到 (331.5,144.4)，与整帧平移 (+40,+18) 完全一致，
说明标注紧跟新位置、坐标还原正确。

### 5.3 同帧留样与离线复跑

`~/snapshot` 服务被调用后，**下一次有效回调内**成对写出：

```
1797054244_954008952_original.png   # 原图（不画框）
1797054244_954008952_marked.png     # 同帧结果图
1797054244_954008952_result.json    # 消息内容 + header + proc_ms + 五级计数
```

离线复跑该原图得到的 `armors` 与现场 JSON **逐点完全一致**
（`docs/snapshot_example/`、`docs/snapshot_replay.json`）。留样只在触发时写盘，不逐帧写。

### 5.4 条件扰动

现场可做的扰动与预期原理对应（本环境用合成扰动等价验证，见 3.7）：

- 关环境灯：背景变暗，灰度阈值 150 仍成立，灯条相对亮度更高 → 更稳。
- 拉远：灯条像素长度按 1/Z 缩小，低于约 6 px 时在单灯条筛选级失效（≈15 m）。
- 倾斜/滚转：两灯条垂直偏移不变，20° 内稳定；超过约 30° 灯条倾角超界。
- 提高曝光：1.3× 附近可能出现伪数字误报，2.0× 时远处灯条过曝粘连。

---

## 6. 消息契约、话题与 QoS

### 6.1 消息定义（`src/armor_interfaces/msg/`）

```text
# Armor.msg
uint8 RED=0
uint8 BLUE=1
uint8 color
geometry_msgs/Point32[4] corners   # 原图像素浮点坐标，严格按 0～3 排列，z 填 0

# ArmorArray.msg
std_msgs/Header header             # 直接透传输入图像的 header
Armor[] armors                     # 有效帧无目标时为空数组
```

三条契约：**一帧一条消息 + 严格透传 header**；**四点定长有序（0～3）且为原图像素浮点坐标**；
**有效帧无目标时照常发布 `armors` 为空的消息**。没有"置信度/数字类别填 0 占位"的字段，
需要时再扩展。

### 6.2 话题 / QoS

| 方向 | 话题 | 类型 | QoS |
|---|---|---|---|
| 订阅 | `/image_raw` | `sensor_msgs/Image` | `SensorDataQoS().keep_last(1)`（best effort，显式设置） |
| 发布 | `/armor_detection` | `armor_interfaces/ArmorArray` | reliable, keep_last(10) |
| 发布 | `/armor_detection/image` | `sensor_msgs/Image` | best effort, keep_last(1) |
| 发布 | `/armor_detection/panel` | `sensor_msgs/Image` | best effort, keep_last(1)（`publish_panel:=true` 时） |
| 服务 | `/armor_detector/snapshot` | `std_srvs/Trigger` | 默认 |

实现要点（第 6.2 节）：

- `toCvShare(msg, "bgr8")` 可能直接指向消息内存，**不 clone、不绘图**；画框用 `clone()` 后的副本。
- 宽高为 0、`data.size() != step*height`、`cv_bridge` 异常都记 `ERROR` 并 return，**不发布空数组**。
- 首次收到非 `bgr8` 编码时 `WARN` 一次，提示用已知颜色物体验证通道顺序。
- 检测消息与结果图都用 `msg->header`，不替换为 `now()`。

---

## 7. 实测性能

环境：24 核 CPU，本容器内 ROS 2 Humble / Fast DDS；720×432 离线帧与 360×216 降采样帧；
检测参数 `offline.yaml`。

### 7.1 单帧处理耗时

| 场景 | 耗时 |
|---|---|
| 核心库 `detect()`，720×432 | **0.44 ms**（200 次均值；本机负载下 0.27～0.44 ms 波动） |
| 节点回调，720×432，面板关闭 | **≈1.1 ms**（中位数，日志逐帧统计） |
| 节点回调，720×432，面板开启 | **4.55 ms** 中位数，p95 6.32 ms，max 8.92 ms（59 帧） |

面板开启时多出的开销来自 1440×560 的拼图与发布；实时部署默认关闭面板。

### 7.2 帧率与端到端延迟

端到端延迟定义为"收到检测消息的时刻 − 该帧 `header.stamp`"，用 `tools/e2e_test.py --mode latency`
统计（跳过前 0.8 s 的启动瞬态）：

| 场景 | 发布帧率 | 结果帧率 | 延迟均值 | 延迟范围 |
|---|---|---|---|---|
| 360×216，无慢回调 | 30.0 Hz | **30.0 Hz** | **0.94 ms** | 0.56～1.91 ms |
| 720×432，无慢回调 | 30.0 Hz | 15.3 Hz※ | **1.57 ms** | 1.17～2.11 ms |

※ 720×432 的 933 KB 图像在本容器内没法走共享内存传输，Fast DDS 走 UDP 分片时按 best-effort
丢弃约一半样本；节点每处理一帧仍只发一条消息，延迟本身仍是 1.5 ms 量级。作为对照，360×216
（233 KB）可以稳定 30 Hz 进、30 Hz 出。实车部署使用共享内存传输，不受此限制——这是环境问题，
不是节点逻辑问题。节点侧的 `proc` 与发布节奏在两种尺寸下都远快于 30 Hz。

### 7.3 队列深度实验（T_cam = 20 ms，t_proc = 45 ms）

节点参数 `slowdown_ms` 只用于复现"回调慢于采集"的场景（等价于第 6.3 节的 45 ms 回调）：

| 队列深度 N | 理论区间 (N−1)T+t_proc ～ NT+t_proc | 实测 min～p95 | 均值 | 结果帧率 |
|---|---|---|---|---|
| 1 | 45～65 ms | **46.0～65.2 ms** | 56.2 ms | 22.1 Hz |
| 4 | 105～125 ms | **105.9～126.0 ms** | 117.6 ms | 22.0 Hz |
| 10 | 225～245 ms | **226.2～421.3 ms** | 254.1 ms | 22.0 Hz |

- 深度 1 与 4 的稳态区间与公式吻合；深度 10 的最小值 226 ms 与公式一致，p95/最大值受本机调度
  抖动影响（偶发 Python 端发布停顿），均值比理论上界高约 9 ms（回调与传输开销）。
- 三种深度下结果帧率都是 **22 Hz**，与 `1/(t_proc+T_cam 等待)` 的预期一致：结果帧率由处理耗时
  决定，与队列深度无关；队列深度只增加**延迟**。这正是"不积帧、始终处理最新画面"的量化依据。
- 因此原图订阅必须 `keep_last(1)`：默认的 `SensorDataQoS()` 深度 5、示例里的 `create_subscription(...,10, ...)`
  都会把延迟堆到 100 ms 以上。

复现命令见 2.4 节。

---

## 8. 代码结构

```
armor_interfaces        # 只有 .msg 与 rosidl 生成，无逻辑
armor_detector          # 纯 C++/OpenCV
  types.hpp             # Color / Armor / StageStats / Result
  params.hpp/.cpp       # 参数结构与 YAML 加载（缺省键保留默认值）
  detector.hpp/.cpp     # detect(I) -> D(I)，全部局部状态
  result_io.cpp         # JSON 序列化 + 画框 + 同屏面板（都返回新图）
  offline_main.cpp      # 离线入口
armor_detector_ros      # 只做话题/服务/日志/留样，不写检测逻辑
armor_camera            # camera_node（V4L2）与 image_player（演示/回放）
```

`Detector::detect()` 的输入是一个 `const cv::Mat&`，输出 `Result`；函数内只使用局部变量，
多线程并发调用安全。核心库不含 `rclcpp`、`cv_bridge`、任何 `.msg` 生成头文件——可以用
`grep -r "rclcpp\|cv_bridge" src/armor_detector/include src/armor_detector/src` 验证（无输出）。

---

## 9. 已知限制

1. **本环境无相机**：真实相机链路未点亮，`camera_node` 与 `camera.yaml` 需要现场标定；
   演示用序列源等价验证了同一 ROS 链路。
2. **工作区路径必须 ASCII**：`rosidl` 在含中文路径下失败（已复现），构建前请复制到 ASCII 路径。
3. **容器内 DDS 大图传输丢帧**：720×432 在 30 Hz 下约一半图像样本被 best-effort 丢弃；
   这是传输层问题，节点 per-frame 行为与延迟不受影响（360×216 可稳定 30/30）。
4. **滚转上限约 30°**：灯条倾角上限 30°、点序先验约 45°；翻滚超过 30° 会先在单灯条级丢失。
5. **数字证据依赖曝光**：数字区域过暗（曝光过短）或过曝粘连时会失效；`enable_number_check`
   可关闭，但误报率会上升，不建议在强干扰场地关闭。
6. **规则方法对"恰好满足几何比例的干扰物"敏感**：1.3× 过曝时的误报就是例子，需要靠末级
   数字证据与现场负例集兜底。

---

## 10. 复现清单（对应提交要求）

- 源码、接口包、构建文件：`src/`
- README（设计记录 + 消息定义 + 话题/QoS + 构建运行命令 + 实测性能）：本文件
- 离线结果：`docs/result_offline.png`、`docs/result_offline.json`
- 设计记录数据：`docs/feature_distribution.png`、`docs/feature_stats.json`、
  `docs/exposure_table.csv`、`docs/exposure_measured.csv`、`docs/exposure_sweep.png`、
  `docs/boundary_results.json`
- 实机链路证据：`docs/e2e_summary.json`、`docs/detector_node_state.log`、
  `docs/detector_node_nopanel.log`、`docs/panel_live.png`
- 同帧留样：`docs/snapshot_example/`、`docs/snapshot_replay.json`
- 性能数据：`docs/latency_*.json`
- 不含 `build/`、`install/`、`log/`
