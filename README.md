# X5 比赛导航

这是 2026-12-10 现场版本的归档。下面的点位和 `match.json` 是当时的配置。新场地提供起点与柜前点各自的 `map` 坐标 `(x, y, yaw)` 后，更新 `goals.home`、`goals.work` 和 `home_yaw_deg`，并在发送 `work` 目标时传入柜前 `--yaw-deg`。坐标单位为米，朝向单位为度。`home` 用于返航，出发前仍需在 RViz 确认当前 AMCL 位姿。

比赛地图使用原始 PGM。原始地图参数保存在 `maps/wheeltec_map_original.yaml`。本入口使用 `free_thresh: 0.19`，让 Nav2 将灰度 205 的栅格保留为未知区。坐标均为 `map` 系下的米。

| 目标 | x | y | 停车朝向 |
|---|---:|---:|---|
| 工作区 | 4.79 | 0.00 | 每次用 `--yaw-deg` 指定 |
| 返回起点 | 0.00 | 0.00 | 默认 0°，可用 `--yaw-deg` 覆盖 |

## 安装

从电脑将 `x5_match_nav_20261210.tar.gz` 上传到 X5 的家目录，然后在 X5 终端解包。

```bash
tar -xzf ~/x5_match_nav_20261210.tar.gz -C ~
```

入口默认使用 ROS 2 Humble、`~/nav2_ws`、ROS 域 46 和 Cyclone DDS，对应当时的 X5。现场可以通过 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION`、`CYCLONEDDS_URI` 及 `MATCH_NAV_WS` 覆盖。后续更换的机器人当时使用 ROS 域 41，部署时以两块板卡的当前配置为准。

## 加载地图

底盘、雷达、定位和导航都未启动时，在 X5 留一个终端运行原导航启动器。

```bash
bash ~/x5_match_nav_20261210/match_nav.sh start
```

底盘和雷达已经运行、定位和导航尚未启动时，分别用两个终端运行 `localize` 和 `nav` 子命令。若地图服务和导航已经启动且当前空闲，使用 `load` 子命令加载比赛地图。加载后在 RViz 用 **2D Pose Estimate** 按机器人当前实际位置和朝向校正 AMCL。

## 发送目标

```bash
bash ~/x5_match_nav_20261210/match_nav.sh status
bash ~/x5_match_nav_20261210/match_nav.sh work --yaw-deg 0
bash ~/x5_match_nav_20261210/match_nav.sh home
```

工作区命令的 `0` 只是填写示例。按现场柜面替换朝向，`0°` 朝地图 +X，`90°` 朝地图 +Y。返回起点如需不同朝向，使用 `home --yaw-deg 角度`。

目标命令会验证在线栅格与比赛地图一致，并检查 AMCL 和 Nav2 的生命周期状态，然后等待 Nav2 的结果。收到 `Arrived` 代表 Nav2 报告目标成功。运行途中可在发送目标的终端按 Ctrl+C 请求取消。

可先在电脑上预览坐标和朝向，预览无需 ROS 环境。

```bash
python match_nav.py work --yaw-deg 0 --preview
python match_nav.py home --preview
```
