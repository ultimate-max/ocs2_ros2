# 一个周期步态，对应 C++ 的 switched_model::Gait。
#
# 接触模式是 0–15 的整数，四条腿各占 1 bit（腿顺序 LF, RF, LH, RH）：
#   mode = LF*8 + RF*4 + LH*2 + RH*1
#   STANCE = 15  四足全着地
#   FLY    = 0   四脚腾空
# 对角小跑常用 LF_RH=9 与 RF_LH=6。
#
# 时间用归一化相位：一个周期是 duration 秒，相位 0 是周期开始、1 是结束。
# event_phases 只记录“模式切换点”，不含 0 和 1，因此：
#   - 每个值严格在开区间 (0, 1) 内，且升序
#   - 长度比 mode_sequence 少一个（N 个模式 → N-1 个切换点）
#
# 例子：duration=0.70，event_phases=[0.5]，mode_sequence=[9, 6]
# 前半周期 LF+RH 支撑，后半周期 RF+LH 支撑。
#
# Gait message

float32[] event_phases       # 切换相位，长度 = len(mode_sequence)-1，取值 (0, 1)
int8[]    mode_sequence      # 接触模式序列，四足取值 {0, 1, ..., 15}
float32 duration             # 一个步态周期的时长（秒）
