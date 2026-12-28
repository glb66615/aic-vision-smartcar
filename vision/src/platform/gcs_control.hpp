#pragma once
// gcs_control.hpp — 上位机控制口（HTTP :8082）、运行时参数、逆透视状态、每帧快照
//
// 设计目标：板端算力最小。控制口是 capture_cv 进程里的一个线程，
// 只在收到请求时格式化数据；不订阅 ROS 话题、不新增进程。
//
// 由 capture_cv.cpp 独占包含（inline 变量 / 单 TU）。

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "modules/roundabout.hpp"   // /state 里把状态码翻成字符串（纯头，无 OpenCV 依赖）
#include "modules/turn_class.hpp"   // /state.turn 的类别名（同样是纯头）
#include "modules/fork_route.hpp"   // /state.route 的阶段名（同样是纯头）

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "vision/ipm_map.hpp"      // 逆透视状态 + 每帧 remap 查找表
#include "platform/runtime_cpu.hpp"

namespace gcs {

// ============================ 运行时参数 ============================
// 默认值 = 改版前 capture_cv.cpp 里的常量，保证行为不变。
struct Tuning {
    std::atomic<int> roi_top{12};                 // --roi-top（俯视/处理后坐标系的上边界）
    std::atomic<int> raw_crop_top{105};            // 相机原图裁剪线：IPM 之前把 y < 该值的行抹黑
    // 8083「原图」流的内容
    //   0 = 相机原图（未逆透视；标定/查裁剪/看真实检测框用）—— **现在默认这个**
    //   1 = 逆透视俯视图（与识别流水线看到的画面一致）
    // 切换只影响 8083 推什么，不改变任何识别/控制数据。
    // 2026-11-25 晚改默认值：原来默认 1，导致上位机左右两个视图都是俯视图，
    // 而且检测框在原图坐标算、画到俯视图上会被放大（实测 6.8 倍），框要么糊屏要么不画。
    std::atomic<int> raw_stream_ipm{0};
    // 8083 要不要带检测绘制（2026-11-25 现场要求：录像里也要能看见框和判定结果）
    //   0 = 干净俯视图（只有画面）
    //   1 = 与 8080 同一套绘制：黄线框、停车红线、检测框（绿贴纸/红锥桶/橙红区）、
    //       数字框与数字、TGT 十字与 shift、RED 避让标记、HSV 计数（默认）
    // 只影响 8083 推哪一份图，不改变任何识别/控制数据；想录无框的干净画面就改 0。
    std::atomic<int> raw_stream_draw{1};
    std::atomic<int> sat_max{60};                 // --s-max
    std::atomic<int> v_min{90};                   // --v-min
    std::atomic<double> temporal_alpha{0.7};      // kTemporalAlpha
    std::atomic<int> near_offset_y{210};          // kNearOffsetY
    std::atomic<int> feedforward_y{165};          // 最远前视行（动态前视的下限行）
    std::atomic<double> yellow_conf_alpha{0.50};  // kConfAlpha
    std::atomic<double> yellow_high_early{0.60};  // kConfHighEarly
    std::atomic<double> yellow_high_late{0.45};   // kConfHighLate
    std::atomic<int> yellow_lost_early{2};        // kLostFramesEarly（2026-11-28：5→2，压线停车太晚）
    std::atomic<int> yellow_lost_late{2};         // kLostFramesLate（同上，第二档也改成 2）
    std::atomic<int> yellow_early_count{1};       // kEarlyEventCount
    std::atomic<int> yellow_stop_enable{1};       // 1 = 黄线停车启用（0 = 只识别不拦车）
    std::atomic<int> yellow_near_y{150};          // 黄带底边进到该行以下才算停车线
    // 触发行（2026-11-29）：武装后黄框底边到这一行就直接请求停车，不再等"完全丢失"。
    // 等丢失 = 等线出了画面底边（物理上已经压到车头下），所以默认 225 提前触发；
    // 0~239 都是原图行号，越大越靠近车头。
    std::atomic<int> yellow_stop_y{225};
    std::atomic<int> yellow_arm_frames{3};        // 近端连续 N 帧稳定才武装
    std::atomic<int> yellow_cooldown_frames{60};  // 停车触发后的冷却帧数（30fps：60 帧 ≈ 2s）
    std::atomic<int> score_dist_weight{4};        // 距离项乘数
    std::atomic<int> missed_rows_limit{6};        // 连续丢行上限
    std::atomic<int> max_fillable_hole_area{2500};
    std::atomic<int> max_fillable_hole_height{45};
    std::atomic<int> max_extrapolation_rows{12};
    std::atomic<int> max_frame_to_frame_step{30};
    // ---- 分带阈值（赛道边沿检测） ----
    std::atomic<int> band_count{3};        // 画面纵向分几段
    std::atomic<int> otsu_min{45};         // 自动 Otsu 的下限
    std::atomic<int> otsu_max{180};        // 自动 Otsu 的上限
    std::atomic<int> near_gray_offset{5};  // 近处灰度阈值 = 近处 P20 - 该值
    // 每段的手动阈值：-1 = 用自动 Otsu；0..255 = 强制
    std::atomic<int> band_thr[6] = {{-1}, {-1}, {-1}, {-1}, {-1}, {-1}};
    // ---- 形态学 / 边沿过滤 ----
    std::atomic<int> close_w{9};
    std::atomic<int> close_h{5};
    std::atomic<int> open_w{3};
    std::atomic<int> open_h{3};
    std::atomic<int> contour_min_points{5};
    std::atomic<int> contour_min_area{60};
    std::atomic<int> contour_min_length{40};
    // ---- 连通域边沿提取（二值图逐行取边界）----
    std::atomic<int> edge_jump_limit{8};   // 相邻行边沿最大跳变(px)，超过就钳住
    std::atomic<int> edge_smooth_win{7};   // 边沿滑动平均窗口（1=不平滑）
    // ---- 中线单侧布线 ----
    std::atomic<int> curve_inner_gain{0};  // 单侧布线按边沿斜率放大的百分比（0=只用半宽，负数=比半宽更紧）
    // v2.7（2026-11-29 现场定）：单边半宽再减多少像素。物理含义 = 车离"看得见的那条边沿"
    // 近这么多像素（左单边 left+half、右单边 right-half，半宽一起变小，左右对称）。
    // 只影响"只有一侧真边沿"的行；红区避让走廊与双侧取中点不受影响。0 = 关掉。
    // 现场 15 → 10（2026-11-29 晚：先试 15 觉得贴太紧，改 10）。
    std::atomic<int> single_half_reduce_px{10};
    // v2.10（2026-11-30 现场定）：**出环窗口**的单边半宽（像素）。出环那 21 帧看得见的是
    // 外沿/路沿，留 80。>0 生效；0 = 关闭（回到"车道宽/2"）。
    std::atomic<int> single_half_fixed_px{80};
    // v2.11（2026-11-30 现场定）：**环岛内**（kRound1/kRound2，只看得见内侧岛沿）的单边半宽。
    // 岛沿在弯内侧，60 比 80 更贴，才不压岛。>0 生效；0 = 关闭（环内也用出环那个值）。
    std::atomic<int> single_half_inner_px{60};
    // ---- 控制层：动态前视 / 两点方位角 ----
    // 2026-11-25 现场定：前馈点直接打到 feedforward_y=165（210-45=165，也就是常说的"前馈提前"）。
    // 注意 lookahead_speed 仍然保留，但 y_look 会被 make/steer 那边夹在
    // [max(feedforward_y, roi_top+8), y_near-5] 区间里，所以 base=45 时基本就钉在 165 了；
    // 想退回原来的 185，/set?lookahead_base=25 就行，不用重编译。
    std::atomic<double> lookahead_base{45.0};
    std::atomic<double> lookahead_speed{0.05};  // 每单位车速增加的前视行数
    // 2026-11-22 换律：只保留两个偏差点（近端 + 远端前视），偏差改用"方位角"——
    // 取点相对画幅底边中点（160,239）的有符号夹角，单位度、右为正：
    //     总偏差 = far_gain × 远端方位角 + near_gain × 近端方位角
    // 单位是"分/度"（1° 出多少 ±100 的分）。灵敏度约 1px ≈ 1.1°/远端、2.0°/近端，
    // 调参直接按倍率走：两个都 ×2 = 总增益 ×2；只动 far_gain = 只改"看多远"的力度。
    // 2026-11-25 现场定档：远近权重比 2.22→1.6（压内线），反向跳变限幅关掉（0=不限）。
    // 2026-11-26 v2.8：far_gain 0.80→0.75（权重比 1.6→1.5，弯道压内线再松一点）。
    // 原来 far_gain=1.0 / near_gain=0.45 / far_max_delta=2.0，现场实测改这三项后压内线明显减轻。
    std::atomic<double> far_gain{0.75};   // 远端方位角系数（分/度）
    std::atomic<double> near_gain{0.50};  // 近端方位角系数 K（分/度）
    std::atomic<double> far_max_delta{0.0};  // 远端方位角单帧最大跳变（°/帧），0=不限
    // ---- 数字大小决策（modules/digit_target.hpp）----
    // 认出来的数字里挑最大的那张贴纸，把整条循迹中线朝它平移，但每一行都夹在赛道边沿内。
    // alpha=0 时与原纯循迹完全一致，所以现场可以从 0 开始一点点往上加。
    std::atomic<int> digit_follow_enable{1};        // 总开关：0=完全不影响循迹
    // v3.0（2026-11-26）现场：0.85 还是把车"整台压过去"，降到 0.70（约七成偏移）。
    // v3.3（2026-11-30）现场：0.70 → **0.75**（0.70 还差一点、只擦到边，0.85 又压过头）。
    std::atomic<double> digit_follow_alpha{0.75};   // 瞄准强度：0=纯循迹，1=取点完全压到贴纸中心
                                                    // 2026-11-25 现场：0.75 只能擦边，1.0 又压过头
                                                    // （远端跟随修好之后 1.0 会整车身压在贴纸上），先定 0.85
                                                    // v3.0 再降到 0.70；v3.3 起定 0.75；想回到"擦边过"用 /set?digit_follow_alpha=0.6
    std::atomic<int> digit_edge_margin{-5};         // 2026-12-02 定：负数=允许瞄准点越过车道边 5px，
                                                 // 为了把贴边的牌压实。风险：车会更靠边。
                                                    // 2026-11-25 现场：10 让贴边的贴纸永远压不到，定 0
    std::atomic<int> digit_hold_ms{500};            // 2026-12-02 定：600 -> 500
    std::atomic<int> digit_switch_hysteresis{1};    // 换目标需要领先几个数字
    // 标签最大允许年龄（ms）：v3.1 起位置由当前帧检测提供，这里只管"数字标签还能不能用"。
    // 500 = 5 个 10Hz 识别周期，容忍 worker 偶发丢帧；位置不是旧的，所以放宽是安全的。
    std::atomic<int> digit_max_obs_age_ms{500};
    // v2.8（2026-11-29 现场定）：**锁定行**。目标一走到 y >= 这个行号（更近）就锁死，
    // 之后不再改判/换牌，只按位置跟住那一张，把当时选好的数字用到底。
    // v3.3（2026-11-30）现场：160 → **180**。160 定案时牌还远、标签偶发错一位也来不及纠正；
    // 往后挪 20 行（≈前视点 165 再近 15 行）多留两帧识别，定案更稳；0 = 关掉（每帧都能改判）。
    std::atomic<int> digit_commit_row{180};
    // v2.9（2026-11-29 现场定）：**环岛 1/2 的控制起始行**。环岛的牌和别处不一样：
    //   180 定案（选哪个数字，见 digit_commit_row）→ 180~本值 这段**完全不注入**
    //   （让车先顺着入口线走进环）→ 本值以下才真正把瞄准点压过去。
    // 现场口径："环岛的牌 200 以下才做控制"。0 = 关闭（环岛和普通牌一样，定案就开始压）。
    std::atomic<int> digit_ring_aim_row{200};
    // ---- TTA（测试时增强）2026-12-02 ----
    // 同一张 32x32 做 4 个变体各推一次，和原图平均 8 类概率。
    // 变体分摊到 core0/core3，主循环 core1 不受影响；默认关，确认实时性后再开。
    // 目标检测（贴纸/锥桶/红区）的隔帧步长：1=每帧（默认，原行为），2=隔帧，3=每3帧。
    // 板端 12.2ms/帧 的检测是整帧图像处理，只有砍次数能省 CPU。
    std::atomic<int> det_stride{2};   // 2026-12-02 定：目标检测隔帧（15Hz）。板端实测
                                  // core1 86.2% -> 68.3%，零质量损失，只多 33ms 延迟。
    std::atomic<int> digit_tta_enable{1};      // 2026-12-02 起默认开（配合 det_stride=2 有余量）
    std::atomic<double> digit_tta_lo{0.40};    // 只对 base 概率 >= 这个值的帧做 TTA
    std::atomic<double> digit_tta_hi{0.85};    // 只对 base 概率 <= 这个值的帧做 TTA
    // 投票器单帧接受阈值。开 TTA 时分布会被压平，要同步降到约 0.45，
    // 否则判定率反而下降（实测 92.1% -> 87.8%）。
    std::atomic<double> digit_accept_prob{0.45};   // TTA 会把概率压平，阈值必须同步降到 0.45

    // v2.12（2026-11-30 现场定）：**只针对环岛 2 的数字牌**，换一套触发——
    // 不用"行号到 200 就压"，改成"牌完全消失（进入 hold）之后再压"。
    // 现场原因：环 2 这张牌要靠后轮压，前轮还没过就横移只会把车带到别处；
    // 等牌丢了（前轮已过、位置已定格）再朝最后位置甩过去，后轮正好压上。
    // 1 = 开（环岛 2 用"消失后压"）；0 = 关（环岛 2 也回到行号规则）。
    std::atomic<int> digit_ring2_after_loss{1};
    // v2.13（2026-11-30 现场定）：环岛 2 **再晚一点**。
    // 牌消失之后不立刻横移，再从"最后一次真正看到牌"算起等这么多毫秒才动手。
    // 现场口径："牌没了还是只压到脚" —— 画面下沿到车头还有 ~30cm 盲区，牌"消失"
    // 那一刻它还在车头前面，这时横移就变成前轮先蹭到牌边（只压到脚）。
    // 计时单位是时间不是距离（车上没有轮速里程）：30fps 下 1 帧 ≈ 33ms，
    // 0.5m/s 时 200ms ≈ 10cm，0.7m/s 时 ≈ 14cm。按现场速度用 /set 微调。
    // v3.3（2026-11-30）现场：200 → **220**（再晚 ~2cm，让后轮压到牌面而不是牌脚）。
    // 实际生效值会被夹到 digit_hold_ms-100 以内（超过 hold 目标就 reset 了，永远等不到）。
    std::atomic<int> digit_ring2_delay_ms{220};
    // ---- 赛道到头最终停车（end_stop.hpp）----
    // 触发：band（固定整幅宽）内「上边缘」（首个白占比 >= stop_row_ratio 的行）压到
    //       stop_top_row 以下连续 stop_confirm 帧，或 band 里连续 stop_gone_frames 帧没路，
    //       或整幅全黑。
    std::atomic<double> stop_row_ratio{0.50};        // 上边缘判据：行白占比 >= 该值
    std::atomic<int> stop_top_row{240};              // 上边缘到达该画面行即"到头"（240=最底行）
    std::atomic<int> stop_confirm{2};                // 到顶连续 N 帧确认
    std::atomic<int> stop_regress{3};                // 上边缘回退超过这么多行视为假线
    std::atomic<double> stop_col_ratio{0.50};        // 判"路列"的列白占比门槛
    std::atomic<int> stop_min_cols{30};              // 窗口内路列数低于该值算"没路"
    std::atomic<int> stop_gone_frames{2};            // 没路/全黑连续 N 帧确认
    std::atomic<double> stop_black_ratio{0.005};     // 整幅白占比 <= 该值视为"全黑"
    // 2026-11-29 现场追回：最终停车（0x03）的「起点里程」门控。
    // 视觉到头条件（上边缘到底/整片全黑/窗口没路）之外，还要求"从开始（发车后速度达标点）
    // 累计的左右轮平均脉冲 >= 本值"才允许真正停车；0 = 关闭门控（老行为，条件到就停）。
    // 现场全程约 70000 脉冲：到这之前一律不停，防止岔道/环岛口路面短暂断开被锁死停在半路。
    std::atomic<int> stop_final_min_pulses{70000};
    // ---- 边线拐点检测（modules/corner_detect.hpp，v1 重写 2026-11-27）----
    // 纯观测：结果进 /state.corner 和 8081 叠加，不参与控制律，也不参与最终停车。
    // 现场调参顺序建议：先看 votes/coverage 是否满，再调 corner_turn_min。
    std::atomic<int> corner_stride{2};              // 滑窗步长（行）
    std::atomic<int> corner_win_near{9};            // 小尺度窗长（行）
    std::atomic<int> corner_win_mid{13};            // 中尺度窗长
    std::atomic<int> corner_win_far{17};            // 大尺度窗长（圆角/缓弯靠它）
    std::atomic<int> corner_lag_short{2};           // 短基线（行）：尖锐拐角
    std::atomic<int> corner_lag_long{8};            // 长基线（行）：12~20 行转完 30° 的圆角
    std::atomic<double> corner_turn_min{12.0};      // 普通档最小转角（度）
    std::atomic<double> corner_turn_strict{16.0};   // 严格档最小转角（度）
    std::atomic<double> corner_sig_k{1.0};          // 显著性门限系数；0=关闭
    std::atomic<int> corner_support_min{30};        // 普通档单侧最小支撑弧长（px）
    std::atomic<int> corner_support_strict{44};     // 严格档单侧最小支撑弧长（px）
    std::atomic<int> corner_bump_len{26};           // 突起对最大间距（px）
    std::atomic<int> corner_confirm{2};             // 普通档连续多少帧才确认
    std::atomic<int> corner_hold{2};                // 普通档丢失后保持多少帧
    std::atomic<int> corner_end_margin{10};         // 段首尾不参与候选的行数
    std::atomic<double> corner_resid_rms{2.0};      // 窗口拟合 rms 上限（px）
    std::atomic<int> corner_min_votes{2};           // 多尺度投票：最少确认尺度数
    std::atomic<int> corner_strict_enable{1};       // 严格档拐点（最终停车观测）开关：0=不跑，省 CPU
    // ---- 环岛 / 岔道地图状态机（modules/roundabout.hpp，2026-11-27）----
    // 纯观测：只判"这个地图是圆环还是岔道、走到哪一段"，不参与控制律。
    // 窗口 1 是分岔点：左右拐点都出现 → 圆环（走环岛1→窗口2→环岛2）；否则 → 岔道（直接结束）。
    std::atomic<int> roundabout_enable{1};          // 总开关：0=整块不跑
    std::atomic<double> round_start_speed{4.0};     // 启动判定：|speed| 连续 N 帧 >= 该值（±100 量纲）
    std::atomic<int> round_start_frames{3};         // 启动判定连续帧数
    std::atomic<int> round_d1_min{2500};            // 窗口 1 距离下限（脉冲，从速度达标点起算）
    std::atomic<int> round_d1_max{8000};            // 窗口 1 距离上限
    std::atomic<int> round_d2_min{45000};           // 窗口 2 距离下限（默认从环岛 1 退出点重新起算）
    std::atomic<int> round_d2_max{65000};           // 窗口 2 距离上限
    std::atomic<int> round_d2_from_start{0};        // 0=窗口 2 从退环点起算；1=从速度达标点累计
    // 拐点门限：min/max 是幅度（度），sign +1 只认正角、-1 只认负角、0 不看方向
    std::atomic<double> round_turn1_l_min{45.0};    // 窗口 1 左拐点幅度下限
    std::atomic<double> round_turn1_l_max{60.0};    // 窗口 1 左拐点幅度上限
    std::atomic<int> round_turn1_l_sign{1};         // 窗口 1 左拐点方向
    std::atomic<double> round_turn1_r_min{42.0};    // 窗口 1 右拐点幅度下限
    std::atomic<double> round_turn1_r_max{60.0};    // 窗口 1 右拐点幅度上限
    std::atomic<int> round_turn1_r_sign{-1};        // 窗口 1 右拐点方向
    std::atomic<double> round_turn2_l_min{45.0};    // 窗口 2 左拐点幅度下限
    std::atomic<double> round_turn2_l_max{60.0};    // 窗口 2 左拐点幅度上限
    std::atomic<int> round_turn2_l_sign{1};         // 窗口 2 左拐点方向
    std::atomic<double> round_yaw1{130.0};          // 环岛 1 退出门限（累计角度变化量，度）
    std::atomic<double> round_yaw2{130.0};          // 环岛 2 退出门限（同上）
                                                    // 2026-11-30 现场：120 → 130（出环再晚 10°，先出完再切单边）
    std::atomic<int> round_corner_hold{2};          // 拐点需连续有效帧数
    std::atomic<int> round_yaw_confirm{3};          // 累计角度连续超门限几帧才退段（防岔道口一拐冲高）
    std::atomic<double> round_yaw_jump_max{10.0};   // 单帧偏航增量上限（度），超了判异常帧不计入累积
    std::atomic<double> round_yaw_deadband{0.5};    // 单帧变化小于它当噪声不计（累加 |Δ| 时太小会吞掉慢速变化，现场可调）
    std::atomic<int> round_yaw_min_frames{10};      // 累积到门限至少要这么多合格增量帧
    std::atomic<int> round_ring_pulses_max{20000};  // 圈内编码器最终保护：角度一直不到才强制退段
    std::atomic<int> round_yaw_source{0};           // 偏航来源：0=遥测 yaw 帧间差，1=陀螺 z 积分
    std::atomic<int> round_single_frames{21};       // 退环岛1后单边循迹帧数（21 ≈ 700ms @30fps）
    // 工作边（单边选择）：环中间（累计角到 round_work_angle）时按当时实际在用的边锁定
    std::atomic<double> round_work_angle{80.0};     // 锁工作边的累计角（度，默认 80 = 环中间）
    // ---- 转弯类型识别（modules/turn_class.hpp，2026-11-30 现场定）----
    // 岔道状态机起步那一刻锁 L1/ψ1，之后 R = Δs/Δψ 逐段判：
    //   直角（≈90°、R 小）/ 广域弯（90°~150°、R 大）/ 大弯道（≥150°）/ S 弯（左右各拐）/ 直道。
    // 阈值单位是"脉冲/度"（不需要标定脉冲/米；标好 K 后 × K 就是米）。
    std::atomic<int> turn_enable{1};                // 总开关
    // 双重门控：① 只在岔道地图里判；② 起点里程到 unlock 才解锁
    std::atomic<int> turn_require_fork{1};           // 1=只有 map=岔道 才判（判成圆环整块不判）
    std::atomic<int> turn_unlock_pulses{12000};     // 起点里程解锁门槛（脉冲，0=不门控）；2026-12-01 31000→12000
    std::atomic<int> turn_yaw_source{0};            // 0=遥测 yaw 帧间差，1=陀螺 z 积分
    std::atomic<double> turn_yaw_deadband{0.10};    // 单帧航向增量死区（度）；旧 0.15 把缓弯当噪声
    std::atomic<double> turn_yaw_jump_max{16.0};    // 单帧跳变上限：超了当坏帧丢弃；旧 12 太紧
    std::atomic<double> turn_min_speed{0.05};       // 低于它认为车没动（不累计，顺手重锁基准防漂移）
    std::atomic<int> turn_release_frames{5};        // 连续几帧"没在转"算回正；旧 8
    std::atomic<int> turn_release_ds{200};           // 回正判据里"至少走过多少脉冲"；旧 400
    std::atomic<int> turn_min_ds{100};               // 段结算最小里程（脉冲）；旧 150
    std::atomic<double> turn_min_dpsi{15.0};         // 段结算最小转角（度）；旧 20
    std::atomic<int> turn_straight_min_ds{600};      // 判"直道"至少要连续走多少脉冲；旧 1000
    std::atomic<double> turn_straight_max{25.0};    // 段内 |Δψ| 小于它 = 直道；旧 18
    std::atomic<double> turn_right_angle_min{50.0};   // 直角范围下限（度）；旧 70
    std::atomic<double> turn_right_angle_max{125.0}; // 直角范围上限（度）；旧 110
    std::atomic<double> turn_big_curve_min{125.0};  // 大弯道范围下限（度）；旧 145
    std::atomic<double> turn_big_curve_max{400.0};   // 大弯道范围上限（度）
    std::atomic<double> turn_s_ratio{2.0};           // S 弯保护：绝对转角 ≥ 它 × 净转角 不报；旧 1.4
    std::atomic<int> turn_confirm_frames{2};         // 结算后连续几帧同一结论才改报告值；旧 3
    std::atomic<int> turn_hold_frames{90};           // 结算后保持显示帧数（≈3s）；旧 45
    std::atomic<double> turn_early_deg{180.0};       // 转角超过它直接结算（不等回正）；旧 200

    // ---- 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01 现场定稿）----
    // T 字右拐视觉丢线瞬间：门控（岔道+里程+航向 85~110°）→ 触发（左右都丢+上边界近）
    // → far 点替换为固定右偏点 → 转过 75° 交回正常。控制律零改动。
    std::atomic<int> blind_enable{1};                  // 总开关
    std::atomic<int> blind_unlock_pulses{30000};        // 起点里程门槛（脉冲）
    std::atomic<double> blind_yaw_enter_min{85.0};      // 进入 armed 航向下限（度，绝对值）
    std::atomic<double> blind_yaw_enter_max{110.0};     // 进入 armed 航向上限
    std::atomic<int> blind_enter_confirm{3};            // 航向连续几帧在窗口内
    std::atomic<int> blind_lost_frames{3};              // 左右都丢连续几帧
    std::atomic<double> blind_offset_px{35.0};          // far 点右偏横向偏移（px）
    std::atomic<double> blind_top_dist_max{130.0};      // far 点到上边界垂直距离上限（px）
    std::atomic<double> blind_exit_delta{75.0};         // 相对进入航向转过这么多退出（度）

    // ---- 岔道路径状态机（modules/fork_route.hpp，2026-12-01）----
    // 岔道地图 + 里程 30000 解锁 → 尖点分左右 → 右岔道解锁左窗口 → 左折角锁定 →
    // 消失 3 帧往右偏 → 航向转 50° 退出。
    std::atomic<int> fork_route_enable{1};               // 总开关
    std::atomic<int> fork_route_unlock{30000};           // 起点里程门槛（脉冲）
    std::atomic<int> fork_route_miss{2};                 // 2026-12-02 定：3 -> 2（更早开始往右偏）
    std::atomic<int> fork_route_prefer{0};               // 0=自动判 1=强制右 -1=强制大弯
    std::atomic<int> fork_route_ramp{10};                // 偏移渐入/渐出帧数
    std::atomic<double> fork_route_bias{30.0};           // 往右偏的横向偏移（px）
    std::atomic<double> fork_route_exit{60.0};           // 2026-12-02 定：50 -> 60（多转 10° 再交回）
    // ---- 红区避让（modules/red_avoid.hpp，v4.0 2026-11-29 现场定稿）----
    // 不再把瞄准点横推，改成"自由侧单边 + 走廊"重建中线：
    //   红区框底行 >= 触发行 → 连续确认 → 用非红区那一侧的边线，按 corridor 宽度拟合中线
    //   （中线离自由侧边线 corridor/2）→ 保持 single_frames 帧 → 虚宽渐回车道宽。
    // 触发前（红区还远）完全不动；窗口内红区丢了也不回正；一只红区只避一次。
    std::atomic<int> red_avoid_enable{1};            // 0 = 只报不控；1 = 参与避让（默认）
    // v2.14（2026-11-30 现场定）：触发改用**原图**行号。
    // 现场口径："直接在原图上面控制，检测框下边缘接近 200 行以下就触发"。
    // 原图行号 = 预览里看到的那条框底边，不受 IPM 标定区钳位/外推影响。
    //   red_avoid_trigger_raw = 1 → 用 red_avoid_trigger_row_raw（原图行，越大越近）
    //   red_avoid_trigger_raw = 0 → 退回 red_avoid_trigger_row（俯视图行，v4.0 口径）
    std::atomic<int> red_avoid_trigger_raw{1};
    // 2026-12-02 现场定：220 → **200**。220 只有红区贴到画面最下沿（240）时达得到，
    // 等于"已经压上去才开始躲"；200 提前约 2cm 起步。回滚：/set?red_avoid_trigger_row_raw=220
    std::atomic<int> red_avoid_trigger_row_raw{200}; // 原图触发线（框底边 >= 本行）；0=关
    std::atomic<int> red_avoid_trigger_row{210};     // 俯视图触发线（trigger_raw=0 时生效）；0=关
    std::atomic<double> red_avoid_corridor_px{65.0}; // 自由侧走廊宽（px，中线离自由侧边线 = 本值/2）
    std::atomic<int> red_avoid_single_frames{24};    // 触发后保持单边的帧数（30fps → 800ms）
    std::atomic<int> red_avoid_release_frames{5};    // 到期后虚宽渐回车道宽的帧数（v2.14：12→5 ≈167ms）
    std::atomic<int> red_avoid_enter_frames{2};      // 连续命中多少帧才触发（防单帧误检）
    std::atomic<int> red_avoid_rearm_frames{12};     // 触发后连续多少帧没命中才重新武装（一只红区只避一次）
    std::atomic<int> red_avoid_enter_ramp_frames{8}; // 触发时虚宽从车道宽渐到走廊的帧数（≈270ms）
    // ---- 红区检出的大小门槛（v2.7 2026-11-25）----
    // 检出端（vision/hsv_targets.hpp）原本硬编码 red_px <= 40000，对"细框"等于没有上限，
    // 结果墙上/立柱上的大片红色也被当成红区、画出一个占半屏的大框。这里改成可在线调：
    //   red_area_max     = 红色像素数上限（不是框面积）
    //   red_box_area_max = 外接框面积上限（框太大一律不认）；0 = 不限
    std::atomic<int> red_area_max{20000};            // 红色像素数上限
    std::atomic<int> red_box_area_max{20000};        // 外接框面积上限（0=不限）
    // ---- 数字贴纸的检出灵敏度（v3.2 2026-11-26）----
    // 现场：贴纸斜视时被压成 14x5、蓝像素只有 59~69px，被 area_min=90 / axis_min=7 挡掉，
    // 于是"录制原图里看不到任何数字框"。这两条改成可在线调，不用再为调门限重编：
    //   sticker_area_min = 填充后面积下限（像素）
    //   sticker_axis_min = 拟合椭圆短轴下限（像素；再小 CNN 也读不清，只会出 "?"）
    std::atomic<int> sticker_area_min{45};
    std::atomic<double> sticker_axis_min{4.0};
    // ---- 面积-远近自洽闸（2026-12-02）----
    // 现场症状：环岛中心岛（深蓝圆盘）在 1.5~2.5m 处被当成数字贴纸 ——
    //   实测掩码面积 ≈3500px、行 122~155，面积 45~6000 / 填充率 0.785 / 长短轴 4.3 /
    //   字形离散度 全部放行，CNN 读出 "1!" 60%，差一步把车带向中心岛。
    // 物理事实：牌只有那么大，**远处的牌不可能有 2000 个像素**。
    // 判据（同帧实测）：真牌在 row173 只有 ~1000px，按 1/d² 外推到 row160 约 700px，
    //   取 1100 留 1.5 倍余量；近处的牌（row>170）无论多大都不受这条影响。
    // sticker_far_area_max = 0 即完全关闭这条（回到旧行为）。
    std::atomic<int> sticker_far_row{160};        // 高于该行（= 更远）的目标算"远处"
    std::atomic<int> sticker_far_area_max{1100};  // 远处目标允许的最大填充面积（0=关）
    // ---- ⑥ 色相无关检测（2026-11-29）----
    // 贴纸检测现在只认蓝 H[95,150]。颜色可变的赛题下，黄/绿/青/紫底的牌检不出来。
    // 打开这个开关后，检测层和矫正层一起放宽到 H[26,160]（**排除橙红**）：
    //   排除橙红是因为 PC 实测锥桶(H≈12，带白色反光带) 会被误当成贴纸（压锥桶 +10s/次）；
    //   排除后 8 种底色的牌仍能检出 7 种（只丢红底），锥桶/红区/地垫都不误检。
    //   sticker_agnostic_s_min 是色相无关模式的饱和度下限（比蓝色模式的 40 更高，压误检）。
    std::atomic<int> sticker_hue_agnostic{1};          // 2026-12-01：默认改成 1（排除橙红的任意色）
    // 原因：赛题明确字体/背景颜色可变，只认蓝会让黄/绿/青/紫底全部漏检。
    // 仍排除橙红 H[0,25] 与 H[161,179] —— 那是锥桶和红禁行区的颜色。
    // 想回退：/set?sticker_hue_agnostic=0
    std::atomic<double> sticker_agnostic_s_min{40.0};  // 2026-12-01：60 -> 40
    // 实测（板上实拍）：强光下牌会「洗白」，'5' 的 S 只有 41、'3' 只有 8。
    // 60 会把它们全挡掉；40~45 能多检出，再低（35）反而变差 ——
    // 白赛道本身 S≈7 会进入掩码，和牌连通成一片互相吞掉。
    // 注意：S<20 的近中性牌（如 '3' 的 S=8）这套掩码原理上找不到，
    // 需要另加一条「按亮度找暗块」的通路，见 docs 里的缺陷分析。
};
inline Tuning tuning;

// ============================ 逆透视 ============================
// 状态、标定落盘、每帧查找表都在 ipm_map.hpp 里（单独文件，查表重采样）

// 串口抓包文件：serial_bridge_node 每 200ms 写一次，/serial 直接读回给上位机
constexpr const char* kSerialTracePath = "/dev/shm/track_serial.json";
// ============================ 每帧快照 ============================
struct FrameSnapshot {
    int frame = 0;
    double fps = 0.0;
    int near_valid = 0, near_x = 0, near_y = 210, near_off = 0;
    int far_valid = 0, far_x = 0, far_y = 165, far_off = 0;
    int yellow_valid = 0, yellow_area = 0;
    int yellow_box[4] = {0, 0, 0, 0};
    double yellow_conf = 0.0;
    // 黄线停车状态机诊断（vision/yellow_stop.hpp）：和面板黄线参数一一对应
    int yellow_armed = 0;          // 1 = 已进入"待停"（稳定识别完成）
    int yellow_lost = 0;           // 当前连续"真实检测"丢失帧数
    int yellow_lost_target = 0;    // 当前档丢帧停车阈值
    int yellow_events = 0;         // 已触发停车次数
    int yellow_cooldown = 0;       // 冷却剩余帧
    int yellow_reason = 0;         // 上次触发原因：1=触发行 2=完全丢失兜底
    int phase = 0;          // 0=IDLE 1=ARMED 2=STOPPED
    int otsu = 0;
    int vmin_eff = 0;
    int near_gray = -1;
    int roi_eff = -1;
    // 画幅尺寸（像素坐标范围 x<width、y<height），让上位机不用猜 320/240
    int width = 320;
    int height = 240;
    // 本帧各段实际使用的阈值（自动 Otsu 或手动值）
    int band_count_used = 0;
    int band_actual[6] = {-1, -1, -1, -1, -1, -1};
    int lane_w = 0;             // 跨帧车道宽模型（单侧布线时的半宽 = lane_w/2）
    int lane_obs = -1;          // 最近一次车道宽观测（调试）
    int lane_upd = 0;           // 本帧模型更新次数（调试）
    // 独立拐点静态观测：ROI 与左右结果均为 8080/8081 的整图坐标
    int corner_roi[4] = {0, 0, 0, 0};
    int corner_valid[2] = {0, 0};   // [0]=左，[1]=右
    int corner_x[2] = {0, 0};
    int corner_y[2] = {0, 0};
    double corner_tangent[2] = {0.0, 0.0};
    double corner_turn[2] = {0.0, 0.0};
    double corner_rms[2] = {0.0, 0.0};
    // 拐点诊断量（modules/corner_detect.hpp）：两侧支撑弧长、支撑模型、覆盖率、多尺度票数
    double corner_support_l[2] = {0.0, 0.0};   // 断点左侧支撑弧长（px）
    double corner_support_r[2] = {0.0, 0.0};   // 断点右侧支撑弧长（px）
    int corner_model_l[2] = {0, 0};            // 0=none 1=line 2=arc
    int corner_model_r[2] = {0, 0};
    double corner_coverage[2] = {0.0, 0.0};    // 两侧覆盖率取小
    int corner_votes[2] = {0, 0};              // 一致的尺度个数
    int corner_status[2] = {0, 0};             // 帧间状态 0=lost 1=candidate 2=confirmed 3=holding
    // 左侧黑块 Γ 折角（modules/left_corner.hpp）：8080/8081 整图坐标 + 折角（度）
    int lbc_valid = 0;
    int lbc_x = 0;
    int lbc_y = 0;
    double lbc_bend = 0.0;
    // v2 诊断：失败原因码（0=ok 1=no_top 2=top_edge 3=xc_left 4=xc_right 5=v_ratio
    //   6=h_pts 7=h_span 8=fit 9=tilt 10=xsec）、命中窗口宽度、窄窗那一段的原因码
    int lbc_rej = 0;
    int lbc_win = 0;
    int lbc_rejn = 0;
    // 右上黑块向下楔形尖角（modules/right_tip.hpp）
    int rtc_valid = 0;
    int rtc_x = 0;
    int rtc_y = 0;
    double rtc_turn = 0.0;
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）
    int round_state = 0;                       // 0=wait 1=window1 2=round1 3=window2 4=round2 5=done
    int round_map = 0;                         // 0=unknown 1=circle 2=fork
    int round_reason = 0;                      // 0=none 1=fork 2=roundabout 3=window_missed
    double round_d1 = 0.0;                     // 窗口 1 已累积距离（脉冲）
    double round_d2 = 0.0;                     // 窗口 2 已累积距离（脉冲）
    double round_yaw1 = 0.0;                   // 环岛 1 已累计角度变化量（度，单调增、不回落）
    double round_yaw2 = 0.0;                   // 环岛 2 已累计角度变化量（度）
    double round_ring_pulses = 0.0;            // 本段（环岛1/2）已走里程（脉冲）
    int round_yaw_frames = 0;                  // 本段合格偏航增量帧数
    int round_guard = 0;                       // 1 = 本段是被编码器兜底顶出去的
    int round_work_side = 0;                   // 工作边（环中 80° 实测锁定，-1 左 / +1 右）
    int round_work_src = 0;                    // 工作边来源：0 未定 / 1 环中（累计角到 80°）实测
    int round_single_side = 0;                 // 退环后强制单边：-1 左单边 / +1 右单边 / 0 双边
    int round_single_left = 0;                 // 单边窗口还剩几帧
    int round_used_left = 0;                   // 本帧中线实际用了左边线（HUD 判单/双边用）
    int round_used_right = 0;                  // 本帧中线实际用了右边线
    // 转弯类型识别（modules/turn_class.hpp）：岔道地图 + 里程双门控，只判直角 / 大弯道
    int turn_kind = 0;                         // 0=unknown 2=right_angle 4=big_curve
    int turn_unlocked = 0;                     // 1 = 双重门控已放行（岔道地图 + 里程到 L1）
    double turn_mileage = 0.0;                 // 本帧起点里程（脉冲，和 stop.enc 同一把尺子）
    int turn_in_turn = 0;                      // 1 = 正在累计某一段
    double turn_dpsi = 0.0;                    // 本段净转角（度，带符号）
    double turn_abs_dpsi = 0.0;                // 本段绝对转角（度）
    double turn_ds = 0.0;                      // 本段里程（脉冲，左右平均）
    double turn_r = 0.0;                       // 本段 R（脉冲/度）
    int turn_flips = 0;                        // 本段曲率符号翻转次数
    int turn_l1 = 0;                           // 本段基准脉冲 L1（岔道状态机起步那一刻锁的）
    double turn_yaw1 = 0.0;                    // 本段基准航向 ψ1
    // 上一段结算结果（hold 期间也有效）
    int turn_last_kind = 0;
    double turn_last_dpsi = 0.0;
    double turn_last_r = 0.0;
    // 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）
    int blind_stage = 0;            // 0=idle 1=armed 2=blind
    int blind_overridden = 0;       // 本帧 far 点是否被盲弯接管
    int blind_far_x = 0;            // 生效的 far 点 x
    int blind_far_y = 0;            // 生效的 far 点 y
    double blind_top_dist = 0.0;    // far 点到上边界的垂直距离（px）
    // 岔道路径状态机（modules/fork_route.hpp，2026-12-01）
    int route_stage = 0;            // 0=idle 1=wait_tip 2=right_branch 3=inject 4=done
    int route_kind = 0;             // 0=none 1=right_fork 2=big_curve
    int route_tip_unlocked = 0;
    int route_left_unlocked = 0;
    int route_left_latched = 0;
    int route_left_miss = 0;
    double route_bias_px = 0.0;
    double route_yaw0 = 0.0;
    double route_yaw_delta = 0.0;
    // 赛道到头最终停车：stop_state 0=UNARMED 1=ARMED（等上边缘到底）2=STOPPED
    int stop_state = 0;
    int stop_locked = 0;         // 已武装（判定窗口已锁定）
    int stop_active = 0;         // 已触发最终停车
    int stop_confirm = 0;        // 到顶确认计数
    int stop_miss = 0;           // 连续"没路"帧数
    int stop_black = 0;          // 连续全黑帧数
    int stop_cols = 0;           // band 内"路列"数（上边缘占比的分母）
    // v2.6：整幅掩码白像素占比 + 全黑判据的"见过画面"守卫状态。
    // white 现场定 stop_black_ratio 用（全黑画面里通常还剩噪点/反光，0.5% 未必够）；
    // seen_road=0 表示还没见过有画面的帧，此时全黑不停车（防开机/镜头被挡误锁死）。
    double stop_white = 1.0;
    int stop_seen_road = 0;
    // 最终停车的「起点里程」门控（2026-11-29 现场追加）：
    // blocked=视觉到头条件已满足但里程没到（没真正停车）；gate=门控放行；
    // enc=从起点基线（发车后速度达标点）累计的左右轮平均脉冲；need=门控阈值（0=关）。
    int stop_blocked = 0;
    int stop_gate = 0;
    double stop_pulses = 0.0;
    int stop_pulses_need = 0;
    int stop_started = 0;
    int stop_line_x0 = -1;       // 锁定窗口左边界（画面 x）
    int stop_line_x1 = -1;       // 锁定窗口右边界（画面 x）
    int stop_line_y = -1;        // 当前上边缘画面行（-1 = 还没测到）
    int stop_corner_x = 0;       // 武装时用的左拐点
    int stop_corner_y = 0;
    double stop_corner_turn = 0.0;
    // 控制律本帧中间量：就是 steer_control.hpp 里 SteerTerms 的内容。
    // 打不动时一眼能看出是"远端不够远（角度小）"还是"近端已经偏了"，以及总和有没有打满
    double ctrl_far_deg = 0.0;   // 远端方位角（度，右正）
    double ctrl_near_deg = 0.0;  // 近端方位角（度，右正）
    double ctrl_far_term = 0.0;  // 远端贡献 = far_gain × ctrl_far_deg
    double ctrl_near_term = 0.0; // 近端贡献 = near_gain × ctrl_near_deg
    double ctrl_cmd = 0.0;       // 最终命令 ±100
    int ctrl_sat = 0;            // 是否打满
    // ---- 数字识别 + 大小决策（上位机显示用，见 modules/digit_target.hpp）----
    // digits：每个贴纸一项 {数字, 置信度%, 是否已判定, 俯视图x, 俯视图y}
    std::vector<std::array<int, 5>> digits;
    int tgt_digit = 0;       // 当前选中的目标数字，0=没有目标
    int tgt_x = 0;           // 目标位置（俯视图，已低通）
    int tgt_y = 0;
    int tgt_state = 0;       // 0=无目标 1=跟随 2=保持中（目标暂时看不见）
    int tgt_clamped = 0;     // 1=想压过去但被赛道边沿挡住
    int tgt_shift = 0;       // 本帧瞄准点相对目标行中线的横向偏移（像素，右为正）
    double tgt_alpha = 0.0;  // 当前 alpha（上位机显示"用了多大力"）
    int tgt_obs_age_ms = 0;  // 这批观测的采集时刻距今多少 ms（识别在 worker 里跑，天然滞后）
    // ---- 红区避让（modules/red_avoid.hpp，v4.0：自由侧单边 + 走廊）----
    // state：0=IDLE 1=AVOID(单边避让) 2=RELEASE(虚宽渐出回正)
    int red_valid = 0;       // 1 = 本帧真的命中触发条件（框底行过触发行且横向在车道内）
    int red_side = 0;        // 自由侧单边：-1 = 用左边线、+1 = 用右边线、0 = 不用单边
    int red_state = 0;
    int red_hold = 0;        // AVOID 剩余帧数（24 帧≈800ms 窗口倒数）
    int red_corridor = 0;    // 本帧生效的走廊宽（px；RoadTracker 用 corridor/2 当单边半宽）
    int red_gap = 0;         // 触发时自由侧剩余缝宽（px）
    int red_clamped = 0;     // 1 = 自由侧缝容不下整车（只标记，仍按缝中心走）
    int red_row = -1;        // 红区框底行（俯视图，离车最近的那条边）
    int red_row_raw = -1;    // 红区框底行（原图，v2.14 的触发判据；-1 = 本帧没看到）
    int red_box[4] = {0, 0, 0, 0};   // 红区框（俯视图坐标 x, y, w, h）
    // 上位机只显示**过了面积闸门**的红区，所以这里报个数与面积。
    // red_count 是本帧 hsv_targets 判为 kRedZone 且通过 red_size_ok 的个数（含完全在车道外、
    // 不会被避让的那些）；red_area 是"本帧选中的那个红区"的外接框面积（像素²），没选中为 0。
    int red_count = 0;
    int red_area = 0;
    // 1 = 避让在工作（red_avoid_enable=1），0 = 只报不控。
    // 上位机靠这个区分"没动"是因为红区不该躲，还是因为避让被隔离了。
    int red_enabled = 0;
    // 本帧各段耗时（ms，均摊后 EMA）：查"CPU 去哪了"只靠这几个数，板子上没有 profiler
    double ms_mask = 0.0;       // 掩码流水线（色彩/分带 Otsu/形态学/连通域/填洞）
    double ms_center = 0.0;     // 逐行中线跟踪
    double ms_ipm = 0.0;        // 逆透视查表重采样
    double ms_yel = 0.0;        // 黄线检测
    double ms_draw = 0.0;       // 8081 预览绘制（没人看时应接近 0）
    double ms_enc = 0.0;        // 预览帧克隆 + 交给推流线程
    double ms_corner = 0.0;     // 拐点检测（普通档 + 严格档）
    // 掩码流水线内部分项（ms.mask 的拆解，用来定位到底哪一步贵）
    double ms_mask_colour = 0.0;   // 灰度 + 亮度/低饱和
    double ms_mask_otsu = 0.0;     // 模糊 + 分带 Otsu + 二值化
    double ms_mask_cc = 0.0;       // 形态学 + 连通域 + 只留主连通域
    double ms_mask_hole = 0.0;     // 填洞
    std::vector<std::array<int, 2>> left, right, center;
};
inline std::mutex snapshot_mutex;
inline std::shared_ptr<const FrameSnapshot> snapshot;

inline std::mutex raw_mutex;
inline cv::Mat raw_frame;   // 最近一帧原始画面（未逆透视、未绘制），给标定预览用
// 主循环据此决定"这一帧要不要留原图"：8083 有人看、/preview.jpg 刚被请求过才 clone，
// 否则每帧白拷一份 230KB（320x240x3）。/preview 与 /calib 的交互都够慢，300ms 足够。
inline std::atomic<long long> raw_frame_wanted_ms{0};

inline long long steady_now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ============================ 车况（下位机遥测） ============================
// serial_bridge_node 从串口收到 0x10/0x11/0x12 后发 /vehicle/telemetry，
// capture_cv 订阅后写到这里，控制口 /state 带出去给上位机显示。
struct CarState {
    int link = 0;              // 1 = 下位机 0x81 握手已确认
    double yaw = 0.0;          // 度，上电置零相对角
    double gyro = 0.0;         // 度/s
    double speed = 0.0;        // ±100 归一化实际速度
    int pulse_l = 0;           // 左轮累积脉冲
    int pulse_r = 0;           // 右轮累积脉冲
    double steer = 0.0;        // 最近一次下发（或回中）的 0x06 偏差值
    int stops = 0;             // 发起过几次黄线停车（桥侧计数，0x12 回执已不等）
    int frame_age_ms = -1;     // 距下位机最后一帧多少毫秒（-1 = 从没收到）
    long long received_ms = 0; // 最近一次遥测的 steady_clock 毫秒；0 = 从没收到
};
inline std::mutex car_mutex;
inline CarState car;

inline std::string car_json() {
    CarState copy;
    {
        std::lock_guard<std::mutex> lock(car_mutex);
        copy = car;
    }
    const auto now_ms = steady_now_ms();
    // 遥测本身断了（串口桥没在跑/挂了）→ 车况一律按未连接报
    const bool bridge_alive = copy.received_ms > 0 && (now_ms - copy.received_ms) <= 1000;
    const int link = bridge_alive ? copy.link : 0;
    const int age_ms = bridge_alive ? copy.frame_age_ms : -1;
    std::ostringstream os;
    os << std::fixed
       << "{\"link\":" << link
       << ",\"yaw\":" << std::setprecision(2) << copy.yaw
       << ",\"gyro\":" << std::setprecision(2) << copy.gyro
       << ",\"speed\":" << std::setprecision(1) << copy.speed
       << ",\"pulse_l\":" << copy.pulse_l
       << ",\"pulse_r\":" << copy.pulse_r
       << ",\"steer\":" << std::setprecision(1) << copy.steer
       << ",\"stops\":" << copy.stops
       << ",\"age_ms\":" << age_ms << "}";
    return os.str();
}

// 控制口 -> ROS 动作：capture_cv 注册（发 /control/action），
// 这样 gcs_control.hpp 不用直接依赖 ROS 头文件。
// 命令：0x01 握手 / 0x02 停车（黄线）/ 0x03 最终停车（赛道到头）/ 0x07 发车
using ActionFn = bool (*)(int command);
inline std::atomic<ActionFn> action_send_fn{nullptr};

// 发车（0x07）命令序号：/vehicle?cmd=start 成功下发后 +1。
// 主循环据此重新起算「起点里程」基线（stop_final_min_pulses 门控用）：每次发车算新一圈。
// 0x02 停车不算（那是中途刹车，不是重新开始）。
inline std::atomic<unsigned> start_command_seq{0};

// 原 /control/tune 出口已删除：serial_bridge 里从来没有订阅者，控制律搬到 capture_cv 之后
// 只剩"/gain 改值 -> publish -> 没人接"的空链路。4 个前视量现在直接放进 Tuning。

// ============================ 参数表 ============================
struct ParamDesc {
    const char* name;
    char type;      // 'i' 整数 / 'd' 浮点
    double lo;
    double hi;
    int decimals;
};

inline const ParamDesc kParams[] = {
    {"roi_top", 'i', 0, 239, 0},
    {"raw_crop_top", 'i', 0, 239, 0},
    {"raw_stream_ipm", 'i', 0, 1, 0},
    {"raw_stream_draw", 'i', 0, 1, 0},
    {"sat_max", 'i', 0, 255, 0},
    {"v_min", 'i', 0, 255, 0},
    {"temporal_alpha", 'd', 0.05, 1.0, 2},
    {"near_offset_y", 'i', 60, 239, 0},
    {"feedforward_y", 'i', 40, 230, 0},
    {"yellow_conf_alpha", 'd', 0.01, 1.0, 2},
    {"yellow_high_early", 'd', 0.05, 1.0, 2},
    {"yellow_high_late", 'd', 0.05, 1.0, 2},
    {"yellow_lost_early", 'i', 1, 10, 0},
    {"yellow_lost_late", 'i', 1, 10, 0},
    {"yellow_early_count", 'i', 0, 10, 0},
    {"yellow_stop_enable", 'i', 0, 1, 0},
    {"yellow_near_y", 'i', 0, 239, 0},
    {"yellow_stop_y", 'i', 0, 239, 0},
    {"yellow_arm_frames", 'i', 1, 30, 0},
    {"yellow_cooldown_frames", 'i', 0, 300, 0},
    {"score_dist_weight", 'i', 0, 50, 0},
    {"missed_rows_limit", 'i', 1, 60, 0},
    {"max_fillable_hole_area", 'i', 0, 20000, 0},
    {"max_fillable_hole_height", 'i', 0, 239, 0},
    {"max_extrapolation_rows", 'i', 0, 80, 0},
    {"max_frame_to_frame_step", 'i', 2, 160, 0},
    {"ipm_enable", 'i', 0, 1, 0},
    // 分带阈值
    {"band_count", 'i', 1, 6, 0},
    {"otsu_min", 'i', 0, 255, 0},
    {"otsu_max", 'i', 0, 255, 0},
    {"near_gray_offset", 'i', 0, 60, 0},
    {"band_thr_0", 'i', -1, 255, 0},
    {"band_thr_1", 'i', -1, 255, 0},
    {"band_thr_2", 'i', -1, 255, 0},
    {"band_thr_3", 'i', -1, 255, 0},
    {"band_thr_4", 'i', -1, 255, 0},
    {"band_thr_5", 'i', -1, 255, 0},
    // 形态学 / 边沿过滤
    {"close_w", 'i', 1, 31, 0},
    {"close_h", 'i', 1, 31, 0},
    {"open_w", 'i', 1, 15, 0},
    {"open_h", 'i', 1, 15, 0},
    {"contour_min_points", 'i', 2, 100, 0},
    {"contour_min_area", 'i', 0, 5000, 0},
    {"contour_min_length", 'i', 0, 2000, 0},
    {"edge_jump_limit", 'i', 2, 40, 0},
    {"edge_smooth_win", 'i', 1, 31, 0},
    {"curve_inner_gain", 'i', -100, 100, 0},
    {"single_half_reduce_px", 'i', 0, 60, 0},
    {"single_half_fixed_px", 'i', 0, 200, 0},
    {"single_half_inner_px", 'i', 0, 200, 0},
    // 控制层：唯一一条控制链——两点的方位角加权（远端×系数 + 近端×K）
    {"lookahead_base", 'd', 0.0, 120.0, 1},
    {"lookahead_speed", 'd', 0.0, 2.0, 3},
    {"far_gain", 'd', 0.0, 10.0, 2},
    {"near_gain", 'd', 0.0, 10.0, 2},
    {"far_max_delta", 'd', 0.0, 20.0, 1},
    // 数字大小决策：往数字最大的贴纸压过去（不越赛道边沿）
    {"digit_follow_enable", 'i', 0, 1, 0},
    {"digit_follow_alpha", 'd', 0.0, 1.3, 2},
    {"digit_edge_margin", 'i', -20, 60, 0},   // 下限放到 -20：允许压到车道边外
    {"digit_hold_ms", 'i', 0, 3000, 0},
    {"digit_switch_hysteresis", 'i', 0, 8, 0},
    {"digit_max_obs_age_ms", 'i', 0, 1000, 0},
    {"digit_commit_row", 'i', 0, 239, 0},
    {"digit_ring_aim_row", 'i', 0, 239, 0},
    {"digit_ring2_after_loss", 'i', 0, 1, 0},
    {"digit_ring2_delay_ms", 'i', 0, 1500, 0},
    {"det_stride", 'i', 1, 4, 0},
    {"digit_tta_enable", 'i', 0, 1, 0},
    {"digit_tta_lo", 'd', 0.0, 1.0, 2},
    {"digit_tta_hi", 'd', 0.0, 1.0, 2},
    {"digit_accept_prob", 'd', 0.20, 0.95, 2},
    // 赛道到头最终停车（end_stop.hpp）
    {"stop_row_ratio", 'd', 0.2, 0.9, 2},
    {"stop_top_row", 'i', 200, 240, 0},
    {"stop_confirm", 'i', 1, 10, 0},
    {"stop_regress", 'i', 0, 20, 0},
    {"stop_col_ratio", 'd', 0.2, 0.9, 2},
    {"stop_min_cols", 'i', 5, 160, 0},
    {"stop_gone_frames", 'i', 1, 10, 0},
    {"stop_black_ratio", 'd', 0.0, 0.1, 3},
    // 最终停车的起点里程门控（从发车后速度达标点累计的左右轮平均脉冲下限；0=关）
    {"stop_final_min_pulses", 'i', 0, 300000, 0},
    // 边线拐点检测（modules/corner_detect.hpp）
    {"corner_stride", 'i', 1, 6, 0},
    {"corner_win_near", 'i', 5, 21, 0},
    {"corner_win_mid", 'i', 5, 25, 0},
    {"corner_win_far", 'i', 5, 31, 0},
    {"corner_lag_short", 'i', 1, 8, 0},
    {"corner_lag_long", 'i', 3, 20, 0},
    {"corner_turn_min", 'd', 5.0, 60.0, 1},
    {"corner_turn_strict", 'd', 5.0, 90.0, 1},
    {"corner_sig_k", 'd', 0.0, 5.0, 1},
    {"corner_support_min", 'i', 10, 80, 0},
    {"corner_support_strict", 'i', 10, 120, 0},
    {"corner_bump_len", 'i', 8, 60, 0},
    {"corner_confirm", 'i', 1, 6, 0},
    {"corner_hold", 'i', 0, 12, 0},
    {"corner_end_margin", 'i', 0, 40, 0},
    {"corner_resid_rms", 'd', 0.5, 8.0, 2},
    {"corner_min_votes", 'i', 1, 3, 0},
    {"corner_strict_enable", 'i', 0, 1, 0},
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）
    {"roundabout_enable", 'i', 0, 1, 0},
    {"round_start_speed", 'd', 0.0, 100.0, 1},
    {"round_start_frames", 'i', 1, 30, 0},
    {"round_d1_min", 'i', 0, 200000, 0},
    {"round_d1_max", 'i', 0, 200000, 0},
    {"round_d2_min", 'i', 0, 200000, 0},
    {"round_d2_max", 'i', 0, 200000, 0},
    {"round_d2_from_start", 'i', 0, 1, 0},
    {"round_turn1_l_min", 'd', 1.0, 90.0, 1},
    {"round_turn1_l_max", 'd', 1.0, 180.0, 1},
    {"round_turn1_l_sign", 'i', -1, 1, 0},
    {"round_turn1_r_min", 'd', 1.0, 90.0, 1},
    {"round_turn1_r_max", 'd', 1.0, 180.0, 1},
    {"round_turn1_r_sign", 'i', -1, 1, 0},
    {"round_turn2_l_min", 'd', 1.0, 90.0, 1},
    {"round_turn2_l_max", 'd', 1.0, 180.0, 1},
    {"round_turn2_l_sign", 'i', -1, 1, 0},
    {"round_yaw1", 'd', 10.0, 720.0, 1},
    {"round_yaw2", 'd', 10.0, 720.0, 1},
    {"round_corner_hold", 'i', 1, 10, 0},
    {"round_yaw_confirm", 'i', 1, 60, 0},
    {"round_yaw_jump_max", 'd', 1.0, 90.0, 1},
    {"round_yaw_deadband", 'd', 0.0, 10.0, 2},
    {"round_yaw_min_frames", 'i', 1, 1000, 0},
    {"round_ring_pulses_max", 'i', 1000, 200000, 0},
    {"round_yaw_source", 'i', 0, 1, 0},
    {"round_single_frames", 'i', 0, 300, 0},
    {"round_work_angle", 'd', 10.0, 179.0, 1},
    // 转弯类型识别（modules/turn_class.hpp）：R 用"脉冲/度"，不用标定脉冲/米
    {"turn_enable", 'i', 0, 1, 0},
    {"turn_require_fork", 'i', 0, 1, 0},
    {"turn_unlock_pulses", 'i', 0, 300000, 0},
    {"turn_yaw_source", 'i', 0, 1, 0},
    {"turn_yaw_deadband", 'd', 0.0, 5.0, 2},
    {"turn_yaw_jump_max", 'd', 1.0, 90.0, 1},
    {"turn_min_speed", 'd', 0.0, 20.0, 2},
    {"turn_release_frames", 'i', 1, 100, 0},
    {"turn_release_ds", 'i', 0, 20000, 0},
    {"turn_min_ds", 'i', 0, 20000, 0},
    {"turn_min_dpsi", 'd', 1.0, 180.0, 1},
    {"turn_straight_min_ds", 'i', 0, 50000, 0},
    {"turn_straight_max", 'd', 1.0, 90.0, 1},
    {"turn_right_angle_min", 'd', 1.0, 179.0, 1},
    {"turn_right_angle_max", 'd', 1.0, 359.0, 1},
    {"turn_big_curve_min", 'd', 30.0, 360.0, 1},
    {"turn_big_curve_max", 'd', 30.0, 720.0, 1},
    {"turn_s_ratio", 'd', 1.0, 5.0, 2},
    {"turn_confirm_frames", 'i', 1, 30, 0},
    {"turn_hold_frames", 'i', 0, 900, 0},
    {"turn_early_deg", 'd', 30.0, 720.0, 1},
    // 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）
    {"blind_enable", 'i', 0, 1, 0},
    {"blind_unlock_pulses", 'i', 0, 300000, 0},
    {"blind_yaw_enter_min", 'd', 0.0, 180.0, 1},
    {"blind_yaw_enter_max", 'd', 0.0, 180.0, 1},
    {"blind_enter_confirm", 'i', 1, 30, 0},
    {"blind_lost_frames", 'i', 1, 30, 0},
    {"blind_offset_px", 'd', 0.0, 160.0, 1},
    {"blind_top_dist_max", 'd', 0.0, 240.0, 0},
    {"blind_exit_delta", 'd', 10.0, 180.0, 1},
    // 岔道路径状态机（modules/fork_route.hpp，2026-12-01）
    {"fork_route_enable", 'i', 0, 1, 0},
    {"fork_route_unlock", 'i', 0, 300000, 0},
    {"fork_route_miss", 'i', 1, 30, 0},
    {"fork_route_prefer", 'i', -1, 1, 0},
    {"fork_route_ramp", 'i', 1, 60, 0},
    {"fork_route_bias", 'd', 0.0, 160.0, 1},
    {"fork_route_exit", 'd', 10.0, 180.0, 1},
    // 红区避让（modules/red_avoid.hpp，v4.0：自由侧单边 + 走廊）
    {"red_avoid_enable", 'i', 0, 1, 0},
    {"red_avoid_trigger_raw", 'i', 0, 1, 0},
    {"red_avoid_trigger_row_raw", 'i', 0, 239, 0},
    {"red_avoid_trigger_row", 'i', 0, 239, 0},
    {"red_avoid_corridor_px", 'd', 8.0, 160.0, 0},
    {"red_avoid_single_frames", 'i', 1, 300, 0},
    {"red_avoid_release_frames", 'i', 0, 120, 0},
    {"red_avoid_enter_frames", 'i', 1, 10, 0},
    {"red_avoid_rearm_frames", 'i', 1, 120, 0},
    {"red_avoid_enter_ramp_frames", 'i', 1, 60, 0},
    {"red_area_max", 'i', 0, 40000, 0},
    {"red_box_area_max", 'i', 0, 80000, 0},
    // 数字贴纸的检出灵敏度（v3.2）：斜视小贴纸被 area_min/axis_min 挡掉时在线放宽
    {"sticker_area_min", 'i', 10, 400, 0},
    {"sticker_axis_min", 'd', 2.0, 20.0, 1},
    // 面积-远近自洽闸（2026-12-02）：远处目标不许这么大；far_area_max=0 关闭
    {"sticker_far_row", 'i', 0, 239, 0},
    {"sticker_far_area_max", 'i', 0, 6000, 0},
    // ⑥ 色相无关检测（默认关）：打开后认"除橙红外的任意鲜艳颜色"
    {"sticker_hue_agnostic", 'i', 0, 1, 0},
    {"sticker_agnostic_s_min", 'd', 20.0, 200.0, 0},
};

inline const ParamDesc* find_param(const std::string& name) {
    for (const auto& desc : kParams) {
        if (name == desc.name) return &desc;
    }
    return nullptr;
}

inline std::atomic<int>* int_param(const std::string& name) {
    if (name == "roi_top") return &tuning.roi_top;
    if (name == "raw_crop_top") return &tuning.raw_crop_top;
    if (name == "raw_stream_ipm") return &tuning.raw_stream_ipm;
    if (name == "raw_stream_draw") return &tuning.raw_stream_draw;
    if (name == "sat_max") return &tuning.sat_max;
    if (name == "v_min") return &tuning.v_min;
    if (name == "near_offset_y") return &tuning.near_offset_y;
    if (name == "feedforward_y") return &tuning.feedforward_y;
    if (name == "yellow_lost_early") return &tuning.yellow_lost_early;
    if (name == "yellow_lost_late") return &tuning.yellow_lost_late;
    if (name == "yellow_early_count") return &tuning.yellow_early_count;
    if (name == "yellow_stop_enable") return &tuning.yellow_stop_enable;
    if (name == "yellow_near_y") return &tuning.yellow_near_y;
    if (name == "yellow_stop_y") return &tuning.yellow_stop_y;
    if (name == "yellow_arm_frames") return &tuning.yellow_arm_frames;
    if (name == "yellow_cooldown_frames") return &tuning.yellow_cooldown_frames;
    if (name == "score_dist_weight") return &tuning.score_dist_weight;
    if (name == "missed_rows_limit") return &tuning.missed_rows_limit;
    if (name == "max_fillable_hole_area") return &tuning.max_fillable_hole_area;
    if (name == "max_fillable_hole_height") return &tuning.max_fillable_hole_height;
    if (name == "max_extrapolation_rows") return &tuning.max_extrapolation_rows;
    if (name == "max_frame_to_frame_step") return &tuning.max_frame_to_frame_step;
    if (name == "band_count") return &tuning.band_count;
    if (name == "otsu_min") return &tuning.otsu_min;
    if (name == "otsu_max") return &tuning.otsu_max;
    if (name == "near_gray_offset") return &tuning.near_gray_offset;
    if (name == "band_thr_0") return &tuning.band_thr[0];
    if (name == "band_thr_1") return &tuning.band_thr[1];
    if (name == "band_thr_2") return &tuning.band_thr[2];
    if (name == "band_thr_3") return &tuning.band_thr[3];
    if (name == "band_thr_4") return &tuning.band_thr[4];
    if (name == "band_thr_5") return &tuning.band_thr[5];
    if (name == "close_w") return &tuning.close_w;
    if (name == "close_h") return &tuning.close_h;
    if (name == "open_w") return &tuning.open_w;
    if (name == "open_h") return &tuning.open_h;
    if (name == "contour_min_points") return &tuning.contour_min_points;
    if (name == "contour_min_area") return &tuning.contour_min_area;
    if (name == "contour_min_length") return &tuning.contour_min_length;
    if (name == "edge_jump_limit") return &tuning.edge_jump_limit;
    if (name == "edge_smooth_win") return &tuning.edge_smooth_win;
    if (name == "curve_inner_gain") return &tuning.curve_inner_gain;
    if (name == "single_half_reduce_px") return &tuning.single_half_reduce_px;
    if (name == "single_half_fixed_px") return &tuning.single_half_fixed_px;
    if (name == "single_half_inner_px") return &tuning.single_half_inner_px;
    if (name == "stop_top_row") return &tuning.stop_top_row;
    if (name == "stop_confirm") return &tuning.stop_confirm;
    if (name == "stop_regress") return &tuning.stop_regress;
    if (name == "stop_min_cols") return &tuning.stop_min_cols;
    if (name == "stop_gone_frames") return &tuning.stop_gone_frames;
    if (name == "stop_final_min_pulses") return &tuning.stop_final_min_pulses;
    // 边线拐点检测（modules/corner_detect.hpp，v1 2026-11-27）
    if (name == "corner_stride") return &tuning.corner_stride;
    if (name == "corner_win_near") return &tuning.corner_win_near;
    if (name == "corner_win_mid") return &tuning.corner_win_mid;
    if (name == "corner_win_far") return &tuning.corner_win_far;
    if (name == "corner_lag_short") return &tuning.corner_lag_short;
    if (name == "corner_lag_long") return &tuning.corner_lag_long;
    if (name == "corner_support_min") return &tuning.corner_support_min;
    if (name == "corner_support_strict") return &tuning.corner_support_strict;
    if (name == "corner_bump_len") return &tuning.corner_bump_len;
    if (name == "corner_confirm") return &tuning.corner_confirm;
    if (name == "corner_hold") return &tuning.corner_hold;
    if (name == "corner_end_margin") return &tuning.corner_end_margin;
    if (name == "corner_min_votes") return &tuning.corner_min_votes;
    if (name == "corner_strict_enable") return &tuning.corner_strict_enable;
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）
    if (name == "roundabout_enable") return &tuning.roundabout_enable;
    if (name == "round_start_frames") return &tuning.round_start_frames;
    if (name == "round_d1_min") return &tuning.round_d1_min;
    if (name == "round_d1_max") return &tuning.round_d1_max;
    if (name == "round_d2_min") return &tuning.round_d2_min;
    if (name == "round_d2_max") return &tuning.round_d2_max;
    if (name == "round_d2_from_start") return &tuning.round_d2_from_start;
    if (name == "round_turn1_l_sign") return &tuning.round_turn1_l_sign;
    if (name == "round_turn1_r_sign") return &tuning.round_turn1_r_sign;
    if (name == "round_turn2_l_sign") return &tuning.round_turn2_l_sign;
    if (name == "round_corner_hold") return &tuning.round_corner_hold;
    if (name == "round_yaw_confirm") return &tuning.round_yaw_confirm;
    if (name == "round_yaw_min_frames") return &tuning.round_yaw_min_frames;
    if (name == "round_ring_pulses_max") return &tuning.round_ring_pulses_max;
    if (name == "round_yaw_source") return &tuning.round_yaw_source;
    if (name == "round_single_frames") return &tuning.round_single_frames;
    // 红区避让（modules/red_avoid.hpp，v4.0：自由侧单边 + 走廊）
    if (name == "red_avoid_enable") return &tuning.red_avoid_enable;
    if (name == "red_avoid_trigger_raw") return &tuning.red_avoid_trigger_raw;
    if (name == "red_avoid_trigger_row_raw") return &tuning.red_avoid_trigger_row_raw;
    if (name == "red_avoid_trigger_row") return &tuning.red_avoid_trigger_row;
    if (name == "red_avoid_single_frames") return &tuning.red_avoid_single_frames;
    if (name == "red_avoid_release_frames") return &tuning.red_avoid_release_frames;
    if (name == "red_avoid_enter_frames") return &tuning.red_avoid_enter_frames;
    if (name == "red_avoid_rearm_frames") return &tuning.red_avoid_rearm_frames;
    if (name == "red_avoid_enter_ramp_frames") return &tuning.red_avoid_enter_ramp_frames;
    // 红区检出的大小门槛（vision/hsv_targets.hpp，v2.7）
    // 注意：这两个是 int（像素数/面积），必须挂在 int_param() 里
    if (name == "red_area_max") return &tuning.red_area_max;
    if (name == "red_box_area_max") return &tuning.red_box_area_max;
    if (name == "sticker_area_min") return &tuning.sticker_area_min;
    if (name == "sticker_far_row") return &tuning.sticker_far_row;
    if (name == "sticker_far_area_max") return &tuning.sticker_far_area_max;
    // ⑥ 色相无关检测（vision/hsv_targets.hpp 的色相范围，v3.3）
    if (name == "sticker_hue_agnostic") return &tuning.sticker_hue_agnostic;
    // 数字大小决策（modules/digit_target.hpp）
    if (name == "digit_follow_enable") return &tuning.digit_follow_enable;
    if (name == "digit_edge_margin") return &tuning.digit_edge_margin;
    if (name == "digit_hold_ms") return &tuning.digit_hold_ms;
    if (name == "digit_switch_hysteresis") return &tuning.digit_switch_hysteresis;
    if (name == "digit_max_obs_age_ms") return &tuning.digit_max_obs_age_ms;
    if (name == "digit_commit_row") return &tuning.digit_commit_row;
    if (name == "digit_ring_aim_row") return &tuning.digit_ring_aim_row;
    if (name == "digit_ring2_after_loss") return &tuning.digit_ring2_after_loss;
    if (name == "digit_ring2_delay_ms") return &tuning.digit_ring2_delay_ms;
    if (name == "det_stride") return &tuning.det_stride;
    if (name == "digit_tta_enable") return &tuning.digit_tta_enable;
    // 转弯类型识别（modules/turn_class.hpp）：int 侧
    if (name == "turn_enable") return &tuning.turn_enable;
    if (name == "turn_require_fork") return &tuning.turn_require_fork;
    if (name == "turn_unlock_pulses") return &tuning.turn_unlock_pulses;
    if (name == "turn_yaw_source") return &tuning.turn_yaw_source;
    if (name == "turn_release_frames") return &tuning.turn_release_frames;
    if (name == "turn_release_ds") return &tuning.turn_release_ds;
    if (name == "turn_min_ds") return &tuning.turn_min_ds;
    if (name == "turn_straight_min_ds") return &tuning.turn_straight_min_ds;
    if (name == "turn_confirm_frames") return &tuning.turn_confirm_frames;
    if (name == "turn_hold_frames") return &tuning.turn_hold_frames;
    // 盲右弯兜底（modules/blind_right_turn.hpp）：int 侧
    if (name == "blind_enable") return &tuning.blind_enable;
    if (name == "blind_unlock_pulses") return &tuning.blind_unlock_pulses;
    if (name == "blind_enter_confirm") return &tuning.blind_enter_confirm;
    if (name == "blind_lost_frames") return &tuning.blind_lost_frames;
    // 岔道路径状态机（modules/fork_route.hpp）：int 侧
    if (name == "fork_route_enable") return &tuning.fork_route_enable;
    if (name == "fork_route_unlock") return &tuning.fork_route_unlock;
    if (name == "fork_route_miss") return &tuning.fork_route_miss;
    if (name == "fork_route_prefer") return &tuning.fork_route_prefer;
    if (name == "fork_route_ramp") return &tuning.fork_route_ramp;
    return nullptr;
}

inline std::atomic<double>* double_param(const std::string& name) {
    if (name == "temporal_alpha") return &tuning.temporal_alpha;
    if (name == "yellow_conf_alpha") return &tuning.yellow_conf_alpha;
    if (name == "yellow_high_early") return &tuning.yellow_high_early;
    if (name == "yellow_high_late") return &tuning.yellow_high_late;
    if (name == "lookahead_base") return &tuning.lookahead_base;
    if (name == "lookahead_speed") return &tuning.lookahead_speed;
    if (name == "far_gain") return &tuning.far_gain;
    if (name == "near_gain") return &tuning.near_gain;
    if (name == "far_max_delta") return &tuning.far_max_delta;
    if (name == "stop_row_ratio") return &tuning.stop_row_ratio;
    if (name == "stop_col_ratio") return &tuning.stop_col_ratio;
    if (name == "stop_black_ratio") return &tuning.stop_black_ratio;
    // 边线拐点检测（modules/corner_detect.hpp，v1 2026-11-27）
    if (name == "corner_turn_min") return &tuning.corner_turn_min;
    if (name == "corner_turn_strict") return &tuning.corner_turn_strict;
    if (name == "corner_sig_k") return &tuning.corner_sig_k;
    if (name == "corner_resid_rms") return &tuning.corner_resid_rms;
    // 环岛 / 岔道地图状态机（modules/roundabout.hpp）
    if (name == "round_start_speed") return &tuning.round_start_speed;
    if (name == "round_turn1_l_min") return &tuning.round_turn1_l_min;
    if (name == "round_turn1_l_max") return &tuning.round_turn1_l_max;
    if (name == "round_turn1_r_min") return &tuning.round_turn1_r_min;
    if (name == "round_turn1_r_max") return &tuning.round_turn1_r_max;
    if (name == "round_turn2_l_min") return &tuning.round_turn2_l_min;
    if (name == "round_turn2_l_max") return &tuning.round_turn2_l_max;
    if (name == "round_yaw1") return &tuning.round_yaw1;
    if (name == "round_yaw_jump_max") return &tuning.round_yaw_jump_max;
    if (name == "round_yaw_deadband") return &tuning.round_yaw_deadband;
    if (name == "round_work_angle") return &tuning.round_work_angle;
    // 转弯类型识别（modules/turn_class.hpp）：double 侧
    if (name == "turn_min_speed") return &tuning.turn_min_speed;
    if (name == "turn_yaw_deadband") return &tuning.turn_yaw_deadband;
    if (name == "turn_yaw_jump_max") return &tuning.turn_yaw_jump_max;
    if (name == "turn_min_dpsi") return &tuning.turn_min_dpsi;
    if (name == "turn_straight_max") return &tuning.turn_straight_max;
    if (name == "turn_right_angle_min") return &tuning.turn_right_angle_min;
    if (name == "turn_right_angle_max") return &tuning.turn_right_angle_max;
    if (name == "turn_big_curve_min") return &tuning.turn_big_curve_min;
    if (name == "turn_big_curve_max") return &tuning.turn_big_curve_max;
    if (name == "turn_s_ratio") return &tuning.turn_s_ratio;
    if (name == "turn_early_deg") return &tuning.turn_early_deg;
    if (name == "round_yaw2") return &tuning.round_yaw2;
    // 盲右弯兜底（modules/blind_right_turn.hpp）：double 侧
    if (name == "blind_yaw_enter_min") return &tuning.blind_yaw_enter_min;
    if (name == "blind_yaw_enter_max") return &tuning.blind_yaw_enter_max;
    if (name == "blind_offset_px") return &tuning.blind_offset_px;
    if (name == "blind_top_dist_max") return &tuning.blind_top_dist_max;
    if (name == "blind_exit_delta") return &tuning.blind_exit_delta;
    // 岔道路径状态机（modules/fork_route.hpp）：double 侧
    if (name == "fork_route_bias") return &tuning.fork_route_bias;
    if (name == "fork_route_exit") return &tuning.fork_route_exit;
    // 红区避让（modules/red_avoid.hpp，v4.0：自由侧单边 + 走廊）
    if (name == "red_avoid_corridor_px") return &tuning.red_avoid_corridor_px;
    // 贴纸检出灵敏度（vision/hsv_targets.hpp，v3.2）：短轴下限是 float，挂 double_param
    if (name == "sticker_axis_min") return &tuning.sticker_axis_min;
    if (name == "sticker_agnostic_s_min") return &tuning.sticker_agnostic_s_min;
    // 数字大小决策（modules/digit_target.hpp）
    if (name == "digit_follow_alpha") return &tuning.digit_follow_alpha;
    if (name == "digit_tta_lo") return &tuning.digit_tta_lo;
    if (name == "digit_tta_hi") return &tuning.digit_tta_hi;
    if (name == "digit_accept_prob") return &tuning.digit_accept_prob;
    return nullptr;
}

// 参数代数：每次 /set 成功才 +1，param_json() 据此复用上次拼好的字符串。
// /state 每帧都被上位机轮询，而 58 项格式化结果几乎永远不变。
inline std::atomic<unsigned> param_generation{0};

inline std::string get_param_value(const std::string& name) {
    char buf[64];
    if (name == "ipm_enable") {
        std::lock_guard<std::mutex> lock(ipm_mutex);
        std::snprintf(buf, sizeof(buf), "%d", ipm.enable ? 1 : 0);
        return buf;
    }
    const ParamDesc* desc = find_param(name);
    if (desc == nullptr) return {};
    if (auto* pi = int_param(name)) {
        std::snprintf(buf, sizeof(buf), "%d", pi->load());
        return buf;
    }
    if (auto* pd = double_param(name)) {
        std::snprintf(buf, sizeof(buf), "%.*f", desc->decimals, pd->load());
        return buf;
    }
    return {};
}

inline bool set_param(const std::string& name, const std::string& value, std::string& err) {
    const ParamDesc* desc = find_param(name);
    if (desc == nullptr) {
        err = "unknown param: " + name;
        return false;
    }
    char* tail = nullptr;
    const double number = std::strtod(value.c_str(), &tail);
    if (tail == value.c_str() || (tail != nullptr && *tail != '\0')) {
        err = "bad value for " + name + ": " + value;
        return false;
    }
    if (number < desc->lo || number > desc->hi) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%s out of range (%.0f..%.0f)", name.c_str(),
                      desc->lo, desc->hi);
        err = buf;
        return false;
    }
    if (name == "ipm_enable") {
        std::lock_guard<std::mutex> lock(ipm_mutex);
        if (number > 0.5 && ipm.H.empty()) {
            err = "ipm_enable=1 but no calibration yet";
            return false;
        }
        ipm.enable = number > 0.5;
        param_generation.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    if (auto* pi = int_param(name)) {
        pi->store(static_cast<int>(std::lround(number)));
        param_generation.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    if (auto* pd = double_param(name)) {
        pd->store(number);
        param_generation.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    err = "param is read-only: " + name;
    return false;
}

inline std::string param_json() {
    // 按代数缓存：/state 内嵌整张参数表，上位机 10Hz 轮询时不该每次重拼几十项。
    static std::mutex cache_mutex;
    static std::string cache;
    static unsigned cached_generation = 0;
    static bool cache_valid = false;

    const unsigned generation = param_generation.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(cache_mutex);
        if (cache_valid && cached_generation == generation) return cache;
    }
    std::ostringstream os;
    os << "{";
    bool first = true;
    for (const auto& desc : kParams) {
        if (!first) os << ",";
        first = false;
        os << "\"" << desc.name << "\":" << get_param_value(desc.name);
    }
    os << "}";
    std::string text = os.str();
    {
        std::lock_guard<std::mutex> lock(cache_mutex);
        cache = std::move(text);
        cached_generation = generation;
        cache_valid = true;
        return cache;
    }
}

inline std::string ipm_json() {
    std::lock_guard<std::mutex> lock(ipm_mutex);
    std::ostringstream os;
    os << "{\"enable\":" << (ipm.enable ? 1 : 0)
       << ",\"calibrated\":" << (!ipm.H.empty() ? 1 : 0)
       << ",\"src\":[";
    for (int i = 0; i < 8; ++i) os << (i ? "," : "") << ipm.src[i];
    os << "],\"dst\":[";
    for (int i = 0; i < 8; ++i) os << (i ? "," : "") << ipm.dst[i];
    os << "]}";
    return os.str();
}

// ============================ 小工具 ============================
inline std::string url_param(const std::string& query, const std::string& key) {
    size_t pos = 0;
    while (pos < query.size()) {
        size_t end = query.find('&', pos);
        if (end == std::string::npos) end = query.size();
        const std::string item = query.substr(pos, end - pos);
        const size_t eq = item.find('=');
        if (eq != std::string::npos && item.substr(0, eq) == key) {
            return item.substr(eq + 1);
        }
        pos = end + 1;
    }
    return {};
}

// 顺序取 name=value（/set 和 /gain 共用，避免再各写一遍 query 拆分）
inline bool next_query_pair(const std::string& query, size_t& pos,
                            std::string& name, std::string& value) {
    while (pos < query.size()) {
        size_t end = query.find('&', pos);
        if (end == std::string::npos) end = query.size();
        const std::string item = query.substr(pos, end - pos);
        pos = end + 1;
        if (item.empty()) continue;
        const size_t eq = item.find('=');
        if (eq == std::string::npos) continue;
        name = item.substr(0, eq);
        value = item.substr(eq + 1);
        return true;
    }
    return false;
}

inline bool parse_int_csv(const std::string& text, int* out, int count) {
    int index = 0;
    size_t pos = 0;
    while (index < count && pos <= text.size()) {
        size_t end = text.find(',', pos);
        if (end == std::string::npos) end = text.size();
        const std::string token = text.substr(pos, end - pos);
        if (token.empty()) return false;
        char* tail = nullptr;
        const long value = std::strtol(token.c_str(), &tail, 10);
        if (tail == token.c_str() || (tail != nullptr && *tail != '\0')) return false;
        out[index++] = static_cast<int>(value);
        pos = end + 1;
    }
    return index == count;
}

inline void append_points(std::ostringstream& os,
                          const std::vector<std::array<int, 2>>& points, size_t max_points) {
    const size_t total = points.size();
    const size_t step = (total > max_points && max_points > 0)
        ? (total + max_points - 1) / max_points : 1;
    os << "[";
    bool first = true;
    for (size_t i = 0; i < total; i += step) {
        if (!first) os << ",";
        first = false;
        os << "[" << points[i][0] << "," << points[i][1] << "]";
    }
    os << "]";
}

inline std::string state_json() {
    std::shared_ptr<const FrameSnapshot> snap;
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex);
        snap = snapshot;
    }
    std::ostringstream os;
    os << std::fixed;
    os << "{\"ok\":1";
    if (snap) {
        os << ",\"w\":" << snap->width
           << ",\"h\":" << snap->height
           << ",\"fps\":" << std::setprecision(1) << snap->fps
           << ",\"frame\":" << snap->frame
           << ",\"phase\":" << snap->phase
           << ",\"near\":[" << snap->near_valid << "," << snap->near_x << ","
           << snap->near_y << "," << snap->near_off << "]"
           << ",\"far\":[" << snap->far_valid << "," << snap->far_x << ","
           << snap->far_y << "," << snap->far_off << "]"
           << ",\"yellow\":{\"valid\":" << snap->yellow_valid
           << ",\"area\":" << snap->yellow_area
           << ",\"conf\":" << std::setprecision(2) << snap->yellow_conf
           << ",\"stop_en\":" << tuning.yellow_stop_enable.load()
           << ",\"box\":[" << snap->yellow_box[0] << "," << snap->yellow_box[1] << ","
           << snap->yellow_box[2] << "," << snap->yellow_box[3] << "]"
           // 状态机诊断：面板调"阈值/丢帧/冷却/武装帧数"时，这几个量就是参数生效的证据
           << ",\"armed\":" << snap->yellow_armed
           << ",\"lost\":" << snap->yellow_lost
           << ",\"lost_tgt\":" << snap->yellow_lost_target
           << ",\"events\":" << snap->yellow_events
           << ",\"cool\":" << snap->yellow_cooldown
           // reason：上次停车是怎么触发的（1=触发行 2=完全丢失兜底），现场调 stop_y 用
           << ",\"reason\":" << snap->yellow_reason << "}"
           << ",\"otsu\":" << snap->otsu
           << ",\"vmin_eff\":" << snap->vmin_eff
           << ",\"near_gray\":" << snap->near_gray
           << ",\"roi_eff\":" << snap->roi_eff
           << ",\"band_count\":" << snap->band_count_used
           << ",\"band_actual\":[";
        const int band_shown = std::max(0, std::min(6, snap->band_count_used));
        for (int i = 0; i < band_shown; ++i) {
            os << (i ? "," : "") << snap->band_actual[i];
        }
        os << "],\"left\":";
        append_points(os, snap->left, 40);
        os << ",\"right\":";
        append_points(os, snap->right, 40);
        os << ",\"center\":";
        append_points(os, snap->center, 48);
        os << ",\"lane\":{\"w\":" << snap->lane_w
           << ",\"obs\":" << snap->lane_obs
           << ",\"upd\":" << snap->lane_upd << "}"
           << ",\"ctrl\":{\"far_deg\":" << std::setprecision(1) << snap->ctrl_far_deg
           << ",\"near_deg\":" << snap->ctrl_near_deg
           << ",\"far_term\":" << snap->ctrl_far_term
           << ",\"near_term\":" << snap->ctrl_near_term
           << ",\"cmd\":" << snap->ctrl_cmd
           << ",\"sat\":" << snap->ctrl_sat << "}"
           // ---- 数字识别 + 大小决策：上位机拿这一段直接画表 ----
           // digits: [[数字, 置信度%, 是否已判定, x, y], ...]（x/y 是俯视图坐标）
           << ",\"digits\":[";
        for (size_t i = 0; i < snap->digits.size(); ++i) {
            const auto& d = snap->digits[i];
            os << (i ? "," : "") << "[" << d[0] << "," << d[1] << "," << d[2] << ","
               << d[3] << "," << d[4] << "]";
        }
        os << "],\"digit_target\":{\"digit\":" << snap->tgt_digit
           << ",\"x\":" << snap->tgt_x
           << ",\"y\":" << snap->tgt_y
           << ",\"state\":" << snap->tgt_state
           << ",\"clamped\":" << snap->tgt_clamped
           << ",\"shift\":" << snap->tgt_shift
           << ",\"alpha\":" << std::setprecision(2) << snap->tgt_alpha
           << ",\"obs_age_ms\":" << snap->tgt_obs_age_ms << "}"
           << ",\"corner\":{\"roi\":[" << snap->corner_roi[0] << ","
           << snap->corner_roi[1] << "," << snap->corner_roi[2] << ","
           << snap->corner_roi[3] << "]";
        for (int side = 0; side < 2; ++side) {
            os << (side == 0 ? ",\"left\"" : ",\"right\"")
               << ":{\"valid\":" << snap->corner_valid[side]
               << ",\"x\":" << snap->corner_x[side]
               << ",\"y\":" << snap->corner_y[side]
               << ",\"tangent_deg\":" << std::setprecision(2) << snap->corner_tangent[side]
               << ",\"turn_deg\":" << snap->corner_turn[side]
               << ",\"rms\":" << snap->corner_rms[side]
               << ",\"left_support_px\":" << snap->corner_support_l[side]
               << ",\"right_support_px\":" << snap->corner_support_r[side]
               << ",\"left_model\":" << snap->corner_model_l[side]
               << ",\"right_model\":" << snap->corner_model_r[side]
               << ",\"coverage\":" << snap->corner_coverage[side]
               << ",\"scale_votes\":" << snap->corner_votes[side]
               << ",\"status\":" << snap->corner_status[side] << "}";
        }
        os << "}"
           << ",\"left_corner\":{\"valid\":" << snap->lbc_valid
           << ",\"x\":" << snap->lbc_x
           << ",\"y\":" << snap->lbc_y
           << ",\"bend_deg\":" << std::setprecision(1) << snap->lbc_bend
           << ",\"rej\":" << snap->lbc_rej
           << ",\"win\":" << snap->lbc_win
           << ",\"rejn\":" << snap->lbc_rejn << "}"
           << ",\"right_tip\":{\"valid\":" << snap->rtc_valid
           << ",\"x\":" << snap->rtc_x
           << ",\"y\":" << snap->rtc_y
           << ",\"turn_deg\":" << std::setprecision(1) << snap->rtc_turn << "}"
           << ",\"roundabout\":{\"state\":\""
           << roundabout::state_name(static_cast<roundabout::State>(snap->round_state))
           << "\",\"map\":\""
           << roundabout::map_name(static_cast<roundabout::MapKind>(snap->round_map))
           << "\",\"reason\":\""
           << roundabout::reason_name(static_cast<roundabout::DoneReason>(snap->round_reason))
           << "\",\"d1\":" << std::setprecision(0) << snap->round_d1
           << ",\"d2\":" << snap->round_d2
           << ",\"yaw1\":" << std::setprecision(1) << snap->round_yaw1
           << ",\"yaw2\":" << snap->round_yaw2
           << ",\"ring_pulses\":" << std::setprecision(0) << snap->round_ring_pulses
           << ",\"yaw_frames\":" << snap->round_yaw_frames
           << ",\"guard\":" << snap->round_guard
           << ",\"work_side\":" << snap->round_work_side
           << ",\"work_src\":" << snap->round_work_src
           << ",\"single_side\":" << snap->round_single_side
           << ",\"single_left\":" << snap->round_single_left
           << ",\"used_left\":" << snap->round_used_left
           << ",\"used_right\":" << snap->round_used_right << "}"
            // 转弯类型（岔道状态机起步锁 L1，之后 R=Δs/Δψ 逐段判）：kind 是枚举名
            << ",\"turn\":{\"kind\":\""
            << trackmsg::turn_kind_name(static_cast<trackmsg::TurnKind>(snap->turn_kind))
            << "\",\"cn\":\""
            << trackmsg::turn_kind_cn(static_cast<trackmsg::TurnKind>(snap->turn_kind))
            << "\",\"unlocked\":" << snap->turn_unlocked
            << ",\"mileage\":" << std::setprecision(0) << snap->turn_mileage
            << ",\"in_turn\":" << snap->turn_in_turn
            << ",\"dpsi\":" << std::setprecision(1) << snap->turn_dpsi
            << ",\"abs_dpsi\":" << snap->turn_abs_dpsi
            << ",\"ds\":" << std::setprecision(0) << snap->turn_ds
            << ",\"r\":" << std::setprecision(1) << snap->turn_r
            << ",\"flips\":" << snap->turn_flips
            << ",\"l1\":" << snap->turn_l1
            << ",\"yaw1\":" << snap->turn_yaw1
            << ",\"last_kind\":\""
            << trackmsg::turn_kind_name(static_cast<trackmsg::TurnKind>(snap->turn_last_kind))
            << "\",\"last_dpsi\":" << std::setprecision(1) << snap->turn_last_dpsi
            << ",\"last_r\":" << std::setprecision(1) << snap->turn_last_r << "}"
           // 盲右弯兜底（modules/blind_right_turn.hpp，2026-12-01）
           << ",\"blind\":{\"stage\":" << snap->blind_stage
           << ",\"overridden\":" << snap->blind_overridden
           << ",\"far\":[" << snap->blind_far_x << "," << snap->blind_far_y << "]"
           << ",\"top_dist\":" << std::setprecision(0) << snap->blind_top_dist << "}"
           << ",\"route\":{\"stage\":\"" << fork_route::stage_name(static_cast<fork_route::Stage>(snap->route_stage))
           << "\",\"kind\":\"" << fork_route::route_name(static_cast<fork_route::Route>(snap->route_kind))
           << "\",\"tip_unlocked\":" << snap->route_tip_unlocked
           << ",\"left_unlocked\":" << snap->route_left_unlocked
           << ",\"left_latched\":" << snap->route_left_latched
           << ",\"left_miss\":" << snap->route_left_miss
           << ",\"bias_px\":" << std::setprecision(1) << snap->route_bias_px
           << ",\"yaw0\":" << snap->route_yaw0
           << ",\"yaw_delta\":" << snap->route_yaw_delta << "}"
           << ",\"stop\":{\"state\":\""
           << (snap->stop_state == 1 ? "ARMED" : snap->stop_state == 2 ? "STOPPED" : "UNARMED")
           << "\",\"armed\":" << snap->stop_locked
           << ",\"active\":" << snap->stop_active
           << ",\"top\":" << snap->stop_line_y
           << ",\"confirm\":" << snap->stop_confirm
           << ",\"miss\":" << snap->stop_miss
           << ",\"cols\":" << snap->stop_cols
           << ",\"black\":" << snap->stop_black
           << ",\"line\":[" << snap->stop_line_x0 << "," << snap->stop_line_x1 << ","
           << snap->stop_line_y << "]"
           << ",\"corner\":[" << snap->stop_corner_x << "," << snap->stop_corner_y << "]"
           << ",\"turn\":" << std::setprecision(1) << snap->stop_corner_turn
           // v2.6：全黑判据的实测白占比与守卫状态（现场定 stop_black_ratio 用）
           << ",\"white\":" << std::setprecision(4) << snap->stop_white
           << ",\"seen\":" << snap->stop_seen_road
           // 2026-11-29：最终停车的「起点里程」门控 —— blocked=视觉到头条件已满足但里程没到
           //（不真正停车）；gate=门控放行；enc=从起点基线累计的左右轮平均脉冲；
           // need=门控阈值（stop_final_min_pulses，0=关）；started=起点基线已锁存
           << ",\"blocked\":" << snap->stop_blocked
           << ",\"gate\":" << snap->stop_gate
           << ",\"enc\":" << std::setprecision(0) << snap->stop_pulses
           << ",\"need\":" << snap->stop_pulses_need
           << ",\"started\":" << snap->stop_started << "}"
           // 红区避让（modules/red_avoid.hpp，v4.0）：state 0=IDLE 1=AVOID 2=RELEASE
           << ",\"red\":{\"valid\":" << snap->red_valid
           << ",\"side\":" << snap->red_side
           << ",\"corr\":" << snap->red_corridor
           << ",\"gap\":" << snap->red_gap
           << ",\"state\":" << snap->red_state
           << ",\"hold\":" << snap->red_hold
           << ",\"clamped\":" << snap->red_clamped
           << ",\"row\":" << snap->red_row
           // v2.14：原图坐标的框底行（= red_avoid_trigger_row_raw 比的这一条），没看到为 -1
           << ",\"rowraw\":" << snap->red_row_raw
           << ",\"box\":[" << snap->red_box[0] << "," << snap->red_box[1] << ","
           << snap->red_box[2] << "," << snap->red_box[3] << "]"
           // v2.8：n = 本帧过了面积闸门的红区个数；area = 选中那个的框面积（px²，没选中=0）
           << ",\"n\":" << snap->red_count
           << ",\"area\":" << snap->red_area
           // v3.0：en = 1 避让参与控制；0 = 只报不控（现场把红区控制隔离了）
           << ",\"en\":" << snap->red_enabled << "}"
           << ",\"ms\":{\"mask\":" << std::setprecision(2) << snap->ms_mask
           << ",\"center\":" << snap->ms_center
           << ",\"ipm\":" << snap->ms_ipm
           << ",\"yel\":" << snap->ms_yel
           << ",\"draw\":" << snap->ms_draw
           << ",\"enc\":" << snap->ms_enc
           << ",\"corner\":" << snap->ms_corner
           << ",\"mask_c\":" << snap->ms_mask_colour
           << ",\"mask_o\":" << snap->ms_mask_otsu
           << ",\"mask_cc\":" << snap->ms_mask_cc
           << ",\"mask_hole\":" << snap->ms_mask_hole << "}";
    }
    os << ",\"car\":" << car_json()
       << ",\"ipm\":" << ipm_json()
       << ",\"params\":" << param_json()
       << "}";
    return os.str();
}

// ============================ 激光雷达接口 ============================
// capture_cv.cpp 里的雷达线程启动后把回调注册进来；控制口收到 /scan.json 时现算最新一圈。
// 这样 gcs_control.hpp 不需要知道 lidar_x3.hpp 的存在（单 TU 里解耦）。
using ScanJsonFn = std::string (*)();
inline std::atomic<ScanJsonFn> scan_json_fn{nullptr};

inline std::string scan_json()
{
    const ScanJsonFn fn = scan_json_fn.load();
    if (fn == nullptr) {
        return "{\"ok\":1,\"connected\":0,\"seq\":0,\"fps\":0,\"hz\":0,\"mode\":\"-\","
               "\"dev\":\"\",\"baud\":0,\"err\":\"lidar disabled\",\"pts\":[]}";
    }
    return fn();
}

// ============================ 控制口服务 ============================
class ControlServer {
public:
    explicit ControlServer(int port) : port_(port) {}
    ~ControlServer() { stop(); }

    // 同步完成 socket/bind/listen：失败返回 false 由调用方中止启动；
    // 线程只跑 accept 循环。不变量：thread_ joinable 当且仅当 start 成功，
    // 不会再出现"监听没建成、joinable 线程被析构 -> std::terminate"。
    bool start() {
        if (running_.exchange(true)) return true;
        server_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (server_fd_ < 0) {
            perror("gcs control socket");
            running_.store(false);
            return false;
        }
        int opt = 1;
        setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(port_);
        if (bind(server_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            perror("gcs control bind");
            close(server_fd_);
            server_fd_ = -1;
            running_.store(false);
            return false;
        }
        if (listen(server_fd_, 8) < 0) {
            perror("gcs control listen");
            close(server_fd_);
            server_fd_ = -1;
            running_.store(false);
            return false;
        }
        thread_ = std::thread([this]() {
            runtime::pin_current_thread(runtime::kLidar);   // 控制口跟雷达同核（都是轻负载 I/O）
            loop();
        });
        return true;
    }

    void stop() {
        if (!running_.exchange(false)) return;
        if (thread_.joinable()) thread_.join();
        if (server_fd_ >= 0) {
            close(server_fd_);
            server_fd_ = -1;
        }
    }

private:
    static bool send_all(int fd, const void* data, size_t size) {
        const char* bytes = static_cast<const char*>(data);
        size_t sent = 0;
        while (sent < size) {
            const ssize_t result = send(fd, bytes + sent, size - sent, MSG_NOSIGNAL);
            if (result < 0 && errno == EINTR) continue;
            if (result <= 0) return false;
            sent += static_cast<size_t>(result);
        }
        return true;
    }

    static void send_text(int fd, int code, const char* type, const std::string& body) {
        std::ostringstream header;
        header << "HTTP/1.0 " << code << (code == 200 ? " OK" : " Error") << "\r\n"
               << "Server: gcs-control\r\n"
               << "Content-Type: " << type << "\r\n"
               << "Content-Length: " << body.size() << "\r\n"
               << "Cache-Control: no-cache\r\n"
               << "Connection: close\r\n\r\n";
        if (!send_all(fd, header.str().data(), header.str().size())) return;
        send_all(fd, body.data(), body.size());
    }

    static void send_jpeg(int fd, const std::vector<uchar>& jpeg) {
        std::ostringstream header;
        header << "HTTP/1.0 200 OK\r\n"
               << "Server: gcs-control\r\n"
               << "Content-Type: image/jpeg\r\n"
               << "Content-Length: " << jpeg.size() << "\r\n"
               << "Cache-Control: no-cache\r\n"
               << "Connection: close\r\n\r\n";
        const std::string head = header.str();
        if (!send_all(fd, head.data(), head.size())) return;
        send_all(fd, jpeg.data(), jpeg.size());
    }

    void loop() {
        // 监听 socket 已在 start() 同步建好，这里只负责 accept。
        while (running_.load()) {
            pollfd descriptor{server_fd_, POLLIN, 0};
            const int ready = poll(&descriptor, 1, 200);
            if (!running_.load()) break;
            if (ready <= 0) continue;
            sockaddr_in client{};
            socklen_t len = sizeof(client);
            const int fd = accept(server_fd_, reinterpret_cast<sockaddr*>(&client), &len);
            if (fd < 0) continue;
            handle(fd);
            close(fd);
        }
    }

    void handle(int fd) {
        timeval tv{};
        tv.tv_usec = 300000;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        std::string request;
        char buffer[2048];
        while (request.size() < 8192) {
            const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
            if (n <= 0) break;
            request.append(buffer, static_cast<size_t>(n));
            if (request.find("\r\n\r\n") != std::string::npos) break;
        }
        if (request.empty()) return;

        const size_t line_end = request.find("\r\n");
        const std::string first_line = request.substr(0, line_end);
        size_t sp1 = first_line.find(' ');
        if (sp1 == std::string::npos) {
            send_text(fd, 400, "application/json", "{\"ok\":0,\"err\":\"bad request\"}");
            return;
        }
        size_t sp2 = first_line.find(' ', sp1 + 1);
        const std::string target = first_line.substr(
            sp1 + 1, (sp2 == std::string::npos ? first_line.size() : sp2) - sp1 - 1);
        const size_t qmark = target.find('?');
        const std::string path = target.substr(0, qmark);
        const std::string query = (qmark == std::string::npos) ? "" : target.substr(qmark + 1);

        if (path == "/ping") {
            send_text(fd, 200, "application/json", "{\"ok\":1,\"ver\":\"gcs2\"}");
        } else if (path == "/state") {
            send_text(fd, 200, "application/json", state_json());
        } else if (path == "/params") {
            send_text(fd, 200, "application/json",
                      "{\"ok\":1,\"params\":" + param_json() + "}");
        } else if (path == "/set") {
            handle_set(fd, query);
        } else if (path == "/scan.json" || path == "/scan") {
            send_text(fd, 200, "application/json", scan_json());
        } else if (path == "/calib") {
            handle_calib(fd, query);
        } else if (path == "/vehicle") {
            handle_vehicle(fd, query);
        } else if (path == "/serial") {
            handle_serial(fd);
        } else if (path == "/cpustat") {
            handle_cpustat(fd);
        } else if (path == "/gain") {
            handle_gain(fd, query);
        } else if (path == "/preview.jpg" || path == "/preview") {
            handle_preview(fd, query);
        } else {
            send_text(fd, 404, "application/json", "{\"ok\":0,\"err\":\"not found\"}");
        }
    }

    // /vehicle             -> 车况 JSON
    // /vehicle?cmd=handshake -> 往串口发 0x01（下位机回 0x81）
    // /vehicle?cmd=stop      -> 往串口发 0x02（桥连发 5 帧，不等下位机 0x12 回执）
    void handle_serial(int fd) {
        std::ifstream file(kSerialTracePath);
        if (!file) {
            send_text(fd, 200, "application/json", "{\"ok\":1,\"seq\":0,\"frames\":[]}");
            return;
        }
        std::ostringstream buffer;
        buffer << file.rdbuf();
        send_text(fd, 200, "application/json", buffer.str());
    }

    // /cpustat -> 各 CPU 核心占用率（%），上位机状态栏用。
    // 内部仍按 250ms 做一次 /proc/stat 差分（请求再密也不重复读），但对外返回
    // 最近 ~1.2s 内采样点的平均值、保留一位小数：
    // 只给瞬时整数时，250ms 窗口里 1 tick 就是 4%，编译/重启/SSH 诊断这类短促爆发
    // 会被放大显示成 90%+，看起来像"CPU 又高了"。
    void handle_cpustat(int fd) {
        constexpr int hist_slots = 4;                  // 最多留 4 个采样点
        constexpr auto hist_window = std::chrono::milliseconds(1200);
        using Clock = std::chrono::steady_clock;
        static std::mutex mtx;
        static std::array<std::uint64_t, 8> prev_total{};
        static std::array<std::uint64_t, 8> prev_idle{};
        static std::array<std::array<int, hist_slots>, 8> hist{};
        static std::array<Clock::time_point, hist_slots> hist_time{};
        static int hist_slot = 0;
        static int hist_filled = 0;
        static int core_count = 0;
        static std::chrono::steady_clock::time_point prev_time{};

        std::lock_guard<std::mutex> lock(mtx);
        std::array<std::uint64_t, 8> total{};
        std::array<std::uint64_t, 8> idle{};
        int n = 0;
        std::ifstream stat("/proc/stat");
        std::string line;
        while (n < 8 && std::getline(stat, line)) {
            if (line.rfind("cpu", 0) != 0 || line.size() < 4 ||
                line[3] < '0' || line[3] > '9') {
                continue;
            }
            std::istringstream row(line.substr(3));
            std::uint64_t value = 0, sum = 0;
            int field = 0;
            // 只累计前 8 个字段（user..steal）：guest/guest_nice 已经算进 user 了，
            // 一起加会让总时间虚高、占用率偏低。
            while (field < 8 && row >> value) {
                sum += value;
                if (field == 3 || field == 4) idle[n] += value;   // idle + iowait
                ++field;
            }
            total[n] = sum;
            ++n;
        }
        if (n == 0) {
            send_text(fd, 200, "application/json", "{\"ok\":0,\"err\":\"no /proc/stat\"}");
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - prev_time).count();
        if (core_count != n) {
            hist = {};
            hist_filled = 0;
            hist_slot = 0;
            prev_time = now;
        } else if (elapsed_ms >= 250) {
            for (int i = 0; i < n; ++i) {
                const std::uint64_t delta_total = total[i] - prev_total[i];
                const std::uint64_t delta_idle = idle[i] - prev_idle[i];
                // 整数百分比只作为中间量：窗口短时 1 tick 就是 4%，别直接给上位机看。
                hist[i][hist_slot] =
                    delta_total == 0
                        ? 0
                        : static_cast<int>((delta_total - std::min(delta_total, delta_idle)) *
                                           100 / delta_total);
            }
            hist_time[hist_slot] = now;
            hist_slot = (hist_slot + 1) % hist_slots;
            if (hist_filled < hist_slots) ++hist_filled;
            prev_time = now;
        }
        prev_total = total;
        prev_idle = idle;
        core_count = n;

        std::ostringstream json;
        json << "{\"ok\":1,\"n\":" << n << ",\"usage\":[" << std::fixed << std::setprecision(1);
        for (int i = 0; i < n; ++i) {
            if (i != 0) json << ',';
            // 只平均窗口内的采样点；刚启动还没采到样就先给 0.0。
            double sum = 0.0;
            int count = 0;
            for (int s = 0; s < hist_filled; ++s) {
                const int idx = (hist_slot - 1 - s + hist_slots) % hist_slots;
                if (now - hist_time[idx] > hist_window) continue;
                sum += hist[i][idx];
                ++count;
            }
            json << (count > 0 ? sum / count : 0.0);
        }
        json << "]}";
        send_text(fd, 200, "application/json", json.str());
    }

    // /gain -> 前视项增益（兼容串口桥时代的接口名）
    //   不带参数：读回当前值；给出的字段走 /set 同一套参数校验后立即生效。
    //   half_width 已被跨帧车道宽模型取代（lane_w 由赛道两侧实测），传了也忽略。
    void handle_gain(int fd, const std::string& query) {
        bool ignored_half_width = false;
        std::string err;
        size_t pos = 0;
        std::string name;
        std::string value;
        while (next_query_pair(query, pos, name, value)) {
            if (name == "half_width") {
                ignored_half_width = true;
                continue;
            }
            if (!set_param(name, value, err)) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"param\":\"" + name + "\",\"err\":\"" + err + "\"}");
                return;
            }
        }

        std::ostringstream json;
        json.setf(std::ios::fixed);
        json << "{\"ok\":1,\"gain\":{\"far_gain\":" << std::setprecision(2)
             << tuning.far_gain.load()
             << ",\"near_gain\":" << std::setprecision(2) << tuning.near_gain.load();
        if (ignored_half_width) json << ",\"ignored\":[\"half_width\"]";
        json << "}}";
        send_text(fd, 200, "application/json", json.str());
    }

    void handle_vehicle(int fd, const std::string& query) {
        const std::string cmd = url_param(query, "cmd");
        if (cmd.empty()) {
            send_text(fd, 200, "application/json",
                      "{\"ok\":1,\"car\":" + car_json() + "}");
            return;
        }
        int command = -1;
        if (cmd == "handshake") command = 0x01;
        else if (cmd == "stop") command = 0x02;
        else if (cmd == "start") command = 0x07;   // 0x03 已让给"最终停车"，发车改 0x07
        if (command < 0) {
            send_text(fd, 400, "application/json",
                      "{\"ok\":0,\"err\":\"cmd must be handshake, stop or start\"}");
            return;
        }
        const ActionFn fn = action_send_fn.load();
        if (fn == nullptr) {
            send_text(fd, 503, "application/json",
                      "{\"ok\":0,\"err\":\"serial bridge not available\"}");
            return;
        }
        if (!fn(command)) {
            send_text(fd, 503, "application/json",
                      "{\"ok\":0,\"err\":\"publish action failed\"}");
            return;
        }
        // 发车（0x07）：主循环按这个序号重新锁"起点里程"基线（最终停车门控用）
        if (command == 0x07) {
            start_command_seq.fetch_add(1, std::memory_order_relaxed);
        }
        send_text(fd, 200, "application/json",
                  "{\"ok\":1,\"cmd\":\"" + cmd + "\"}");
    }

    void handle_set(int fd, const std::string& query) {
        std::string err;
        size_t pos = 0;
        std::string name;
        std::string value;
        while (next_query_pair(query, pos, name, value)) {
            if (!set_param(name, value, err)) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"param\":\"" + name + "\",\"err\":\"" + err + "\"}");
                return;
            }
        }
        send_text(fd, 200, "application/json",
                  "{\"ok\":1,\"params\":" + param_json() + "}");
    }

    void handle_calib(int fd, const std::string& query) {
        const std::string src_text = url_param(query, "src");
        const std::string dst_text = url_param(query, "dst");
        const std::string enable_text = url_param(query, "enable");

        if (!src_text.empty() || !dst_text.empty()) {
            int src[8];
            int dst[8];
            if (!parse_int_csv(src_text, src, 8) || !parse_int_csv(dst_text, dst, 8)) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"err\":\"src/dst need 8 ints each\"}");
                return;
            }
            if (!ipm_points_in_range(src) || !ipm_points_in_range(dst)) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"err\":\"point out of 320x240\"}");
                return;
            }
            cv::Mat homography;
            if (!ipm_build_h(src, dst, homography)) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"err\":\"degenerate points\"}");
                return;
            }
            std::lock_guard<std::mutex> lock(ipm_mutex);
            ipm.H = homography;
            std::memcpy(ipm.src, src, sizeof(src));
            std::memcpy(ipm.dst, dst, sizeof(dst));
            if (enable_text.empty()) ipm.enable = true;
            ipm_build_maps_locked();   // 新标定 -> 重建 remap 查找表
            ipm_save_locked();
        }
        if (!enable_text.empty()) {
            std::lock_guard<std::mutex> lock(ipm_mutex);
            const bool want = (enable_text != "0");
            if (want && ipm.H.empty()) {
                send_text(fd, 400, "application/json",
                          "{\"ok\":0,\"err\":\"no calibration\"}");
                return;
            }
            ipm.enable = want;
            ipm_save_locked();
        }
        send_text(fd, 200, "application/json", "{\"ok\":1,\"ipm\":" + ipm_json() + "}");
    }

    void handle_preview(int fd, const std::string& query) {
        // 告诉主循环"有人要原图了"，下一帧它才会 clone 一份放进 raw_frame
        raw_frame_wanted_ms.store(steady_now_ms(), std::memory_order_relaxed);
        cv::Mat raw;
        {
            std::lock_guard<std::mutex> lock(raw_mutex);
            if (raw_frame.empty()) {
                send_text(fd, 503, "application/json", "{\"ok\":0,\"err\":\"no frame\"}");
                return;
            }
            raw = raw_frame.clone();
        }
        cv::Mat output = raw;
        const std::string src_text = url_param(query, "src");
        const std::string dst_text = url_param(query, "dst");
        if (!src_text.empty() && !dst_text.empty()) {
            int src[8];
            int dst[8];
            if (parse_int_csv(src_text, src, 8) && parse_int_csv(dst_text, dst, 8)) {
                cv::Point2f src_pts[4];
                cv::Point2f dst_pts[4];
                for (int i = 0; i < 4; ++i) {
                    src_pts[i] = cv::Point2f(static_cast<float>(src[2 * i]), static_cast<float>(src[2 * i + 1]));
                    dst_pts[i] = cv::Point2f(static_cast<float>(dst[2 * i]), static_cast<float>(dst[2 * i + 1]));
                }
                try {
                    const cv::Mat homography = cv::getPerspectiveTransform(src_pts, dst_pts);
                    cv::warpPerspective(raw, output, homography, raw.size(),
                                        cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
                } catch (const cv::Exception&) {
                    output = raw;
                }
            }
        }
        std::vector<uchar> jpeg;
        if (!cv::imencode(".jpg", output, jpeg, {cv::IMWRITE_JPEG_QUALITY, 80})) {
            send_text(fd, 500, "application/json", "{\"ok\":0,\"err\":\"encode failed\"}");
            return;
        }
        send_jpeg(fd, jpeg);
    }

    int port_;
    int server_fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread thread_;
};

}  // namespace gcs
