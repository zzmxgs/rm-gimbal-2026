#pragma once
struct Tracker1D
{
    double p = 0, v = 0;                       // position
    double P00 = 1, P01 = 0, P10 = 0, P11 = 1; // 协方差
    // P00	对“位置 p”有多没把握	决定 K0
    // P11 对“速度 v”有多没把握 影响速度修正
    // P01 /P10 位置和速度的关联误差，由计算决定
    double q = 0.5, // 过程噪声,预测过程中会影响的值
        r = 0.02;   // 测量噪声,描述 z 围绕真值抖多大。
    bool inited = false;

    void reset();

    void predict(double dt);

    double update(double z, double dt); // 这一帧 PnP 算出来的原始距离
};
