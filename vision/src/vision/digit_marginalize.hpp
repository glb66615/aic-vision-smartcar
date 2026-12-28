// digit_marginalize.hpp — 把 CNN 输出整理成"每个数字一个 log 概率"
//
// 为什么要单独一个头文件：
//   这段数学是板端唯一和"模型是 8 类还是 32 类"绑定在一起的地方，搞错了不会崩、
//   只会悄悄认错（前 8 个数是"1 号的 4 个朝向 + 2 号的 4 个朝向"，当成 8 个数字用就是乱码）。
//   单独抽出来是为了能在 PC 上用 g++ 直接单元测试（test_marginalize.cpp），
//   不依赖 opencv / ncnn，测的就是上板跑的同一份代码。
//
// 两种模型：
//   旧 8 类（exp9_flat）：输出 8 个 logits，直接 softmax
//   新 32 类（exp12 / exp17）：输出 32 个 logits = 8 数字 × 4 朝向，顺序 d*4+k
//      k = 0/90/180/270，"要逆时针转多少度才正立"
//      推理不需要知道朝向 -> 同一数字的 4 个朝向合并
//
// 合并方式：对 4 个朝向做 logsumexp（等价于"32 类 softmax 后把 4 个概率相加"，
// 但不会 exp 溢出）。之后对 8 个数字做 softmax，得到的概率含义是
// P(数字=d | 图)，和单帧阈值 0.60 的口径一致。
#pragma once

#include <algorithm>
#include <cmath>

namespace digit {

constexpr int kClassCount = 8;     // 数字 1~8
constexpr int kOrientCount = 4;    // 0/90/180/270

// logits: 网络原始输出；ncls: 输出长度（8 或 32）；l8: 8 个 log 概率（输出）
inline void marginalize8(const float* logits, int ncls, float* l8)
{
    if (logits == nullptr || l8 == nullptr) return;
    if (ncls >= kClassCount * kOrientCount) {
        for (int d = 0; d < kClassCount; ++d) {
            const int base = d * kOrientCount;
            float m = logits[base];
            for (int k = 1; k < kOrientCount; ++k) m = std::max(m, logits[base + k]);
            float s = 0.f;
            for (int k = 0; k < kOrientCount; ++k) s += std::exp(logits[base + k] - m);
            l8[d] = m + std::log(std::max(s, 1e-30f));
        }
    } else {
        for (int d = 0; d < kClassCount; ++d) l8[d] = logits[d];
    }
}

// 在 l8 上做 softmax，把 8 个概率全部写出来（TTA 要按类平均，不能只留最大值）
inline void softmax8(const float* l8, float* p8)
{
    if (l8 == nullptr || p8 == nullptr) return;
    float mx = l8[0];
    for (int i = 1; i < kClassCount; ++i) mx = std::max(mx, l8[i]);
    float sum = 0.f;
    for (int i = 0; i < kClassCount; ++i) sum += std::exp(l8[i] - mx);
    const float inv = 1.f / std::max(sum, 1e-30f);
    for (int i = 0; i < kClassCount; ++i) p8[i] = std::exp(l8[i] - mx) * inv;
}

// 在 l8 上做 softmax，返回最大的下标（0~7）与概率
inline int argmax_softmax8(const float* l8, float* prob)
{
    float mx = l8[0];
    for (int i = 1; i < kClassCount; ++i) mx = std::max(mx, l8[i]);
    float sum = 0.f;
    for (int i = 0; i < kClassCount; ++i) sum += std::exp(l8[i] - mx);
    int best = 0;
    float bestp = 0.f;
    for (int i = 0; i < kClassCount; ++i) {
        const float p = std::exp(l8[i] - mx) / std::max(sum, 1e-30f);
        if (p > bestp) { bestp = p; best = i; }
    }
    if (prob != nullptr) *prob = bestp;
    return best;
}

}  // namespace digit
