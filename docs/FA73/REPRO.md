# FA73 · 复现和查看

## 档案

外置归档 [FA73](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73) 包含冻结输入链接、实际配置、区间、原生二进制、日志、分项 CSV、矩阵 trace、闭环及消费者录包。约 50 GB，SHA256SUMS 覆盖 495 文件，INPUTS.sha256 另列依赖。研究仓保存工具、汇总及 XML。CSV 在仓内统一 LF。使用现有 FA52/53/55C/57/68/69/69_ASTRA_REVIEW/70/71/72 同级归档。依赖 ROS Jazzy、固定消息 overlay、NumPy、SciPy、Matplotlib、PyYAML、mcap、GTest、C++17 和 unshare。请在研究仓执行。

## PlotJuggler

分别用 MCAP DataLoader 打开数据、选择全部 /fa73 通道，加载同名 XML。在 XY 页面开启等比例坐标。01 为所载文件全轨迹，02 为指定刹停起步，03 以各轨迹窗内首个样本归零，单位 mm。04–10 为误差、跨时刻量、速度、姿态偏置、资格、生产对照和覆盖。实车用相对变化替代 GT 误差，Loop44 可查天线 GPS 参考。完整包保留全速 XY 与传感器选定原始数值，M/C 以表中单个重点窗为入口，其他入口查 *_clone.csv。bias、P 的时间覆盖以 run.sh 的插桩窗为准。没有填充空缺。

| 案例与入口 s | 轻量 MCAP | 全包 MCAP | 布局 | PNG |
|---|---|---|---|---|
| 正常 76.54 | [截图](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_sim_closed_stop.mcap) | [全包](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_sim_closed.mcap) | [轻量](FA73_sim_closed_stop.xml) · [全包](FA73_sim_closed.xml) | [图](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_sim_closed.png) |
| 故障 193.22 | [刹停](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_fault_stop.mcap) | [全包](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_fault.mcap) | [轻量](FA73_fault_stop.xml) · [全包](FA73_fault.xml) | [图](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_fault.png) |
| Loop44 155 | [中窗](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l44_stop.mcap) | [全包](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l44.mcap) | [轻量](FA73_l44_stop.xml) · [全包](FA73_l44.xml) | [图](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l44.png) |
| Loop7 1001 | [长停](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l7_stop.mcap) | [全包](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l7.mcap) | [轻量](FA73_l7_stop.xml) · [全包](FA73_l7.xml) | [图](/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73/FA73_l7.png) |

xy 为地图 m，entry 为纵横 mm。/fa73/sensor 为原始字段解码，stst_original 是注入前原值，gate/opt 是考虑故障与新鲜度后的可用性。/gate/mode 表示资格，非每个子步成功标记。diff 是单窗固定法向位置差分，vy 是瞬时车体轴速度，二者在转弯和地图更新时不应相等。跨时刻通道单位 mm，状态标准差和偏置用 SI。分析通道以物理时间显示，非接收墙钟。原始字节在 .in、*_pub.cdr 和闭环 bag。派生传感器和状态数组的时间经 float64 转换，可能有亚微秒舍入，滤波和评分使用原生整数 Header。

## 冻结输入

已归档目录只读复核可用 sha256sum -c SHA256SUMS。重跑请使用新外置同级目录，以免覆盖记录。源版本 36642db，文档提交不改算法。工作区入口不接受脏源码。build.py 仿照 FA72 复用 FA71 的 10d62eb 构建模型与 harness、IMU、filter 对象，重编当前 replay 与节点插桩对象，链接同 ABI 原生库。env.sh 加载相应 kin_verify.log，原生闭环和默认回归另用当前 build.log/verify.log。默认构建与插桩构建均须保留。主工具不读其他存档的 GT 来修正状态。

```bash
cd ~/flyagle/eskf_localizer
B=/media/ltc/新加卷/autoeagle/eskf_build
export FA73_DIR=/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73_repeat
mkdir "$FA73_DIR"
T=$PWD/docs/FA73/tools
"$B/eskf-workspace" preflight
"$B/eskf-workspace" build >"$FA73_DIR/build.log" 2>&1
"$B/eskf-workspace" verify >"$FA73_DIR/verify.log" 2>&1
source "$T/env.sh"
python3 "$T/build.py"
python3 "$T/oracle.py"
python3 "$T/strict.py"
python3 "$T/sensors.py" sim_closed fault l44 l7
python3 "$T/qualify.py"
python3 "$T/qualify.py" hold
python3 "$T/wrong.py"
for k in fault sim_closed; do
  for tag in off native S; do bash "$T/run.sh" "$k" "$tag" ideal.txt; done
  bash "$T/run.sh" "$k" strict strict.txt
  python3 "$T/clone.py" "$k" S
  python3 "$T/events.py" "$k" S
done
for k in fault sim_closed l44 l7; do
  python3 "$T/events.py" "$k" A
  for tag in real hold; do
    file=$k.txt
    if [[ $tag == hold ]]; then file=${k}_hold.txt; fi
    bash "$T/run.sh" "$k" "$tag" "$file"
    python3 "$T/clone.py" "$k" "$tag"
    python3 "$T/events.py" "$k" "$tag"
  done
done
for k in fault l7; do bash "$T/run.sh" "$k" wrong "${k}_wrong.txt"; done
python3 "$T/stress.py"
for tag in zero zerooff; do bash "$T/run.sh" l7 "$tag" xx; done
python3 "$T/score.py"
python3 "$T/gps.py"
for k in fault sim_closed l44 l7; do python3 "$T/visual.py" "$k"; done
python3 "$T/summary.py"
python3 "$T/validate.py"
bash "$T/test.sh"
cp ../FA71_20261228/regression.sh .
bash regression.sh
bash "$T/closed.sh"
bash "$T/consume.sh"
python3 "$T/finish.py"
bash "$T/checksum.sh"
```

首版激活失败在 f1509f8，归档标签 ideal，仅用来审计首次发布缺失。最终 S 使用 ideal.txt。严格资格只改变标签。错误模式从 real 区间人为插入或延长，未改观测。zero 子目录仅将 Loop7 指定窗口的四轮 CDR 置零，blind 和 drop 为资格层压力测试。GPS 逐圈按历史 lap 编号映射至 0–7。原生 launch 固定 104 秒，消费按录包墙钟偏移 75 秒播放 26 秒，实际覆盖按 NATIVE.json。异步重跑不承诺逐位相等。

## 指标约定

PARKING_COMPARISON 与 START_STOP_COMPARISON 使用基线 D 的 Header 网格，允许最大 50 ms 插值间隔，SIM GT 最大 150 ms。ptp_mm 是固定入口横轴的位置极差，lat_residual_ptp_mm 在 SIM 扣除 GT，实车仅为位置极差。start/end 是请求范围，n/expected 是已有 D 时基内的匹配数，不表示初始化前也在发布。HIGH_SPEED_COMPARISON 的 all/low/high 为全包、基线 D 平面速率 ≤8 和 ≥25 m/s，步长按两个相邻有效时刻的瞬时 GT 横向误差计。GPS1_high 使用 GPS 速度。CROSS_TIME_COMPARISON 的轴沿 Raw 入口姿态，first/last 表示实际完整匹配时刻。sigma_lon 和更细微动窗补算于 SIM 的 S、hold 两组。各表未计算或不可观的字段留空。FA72 的基线与候选均按单一信息集递推，不能把在线结果与最终物理历史直接相加。
