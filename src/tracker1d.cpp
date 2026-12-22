#include "tracker1d.hpp"

void Tracker1D::reset()
{
    inited = false; // 有值才是true
    p = v = 0;
    P00 = P11 = 1;
    P01 = P10 = 0;
}

void Tracker1D::predict(double dt)
{
    if (!inited)
        return;
    p += v * dt;

    // P' = F P Fᵀ + Q
    const double nP00 = P00 + dt * (P10 + P01) + dt * dt * P11 + q * dt * dt * dt * dt / 4;
    const double nP01 = P01 + dt * P11 + q * dt * dt * dt / 2;
    const double nP10 = P10 + dt * P11 + q * dt * dt * dt / 2;
    const double nP11 = P11 + q * dt * dt;
    P00 = nP00;
    P01 = nP01;
    P10 = nP10;
    P11 = nP11;
}

double Tracker1D::update(double z, double dt) // 这一帧 PnP 算出来的原始距离
{
    if (!inited)
    {
        p = z;
        v = 0;
        inited = true;
        return p;
    }

    // ① 预测
    predict(dt);

    // ② 增益（H = [1,0]）
    const double S = P00 + r;  // 加上噪声，判断权重
    const double K0 = P00 / S; // 对观测位置的不确定性
    const double K1 = P10 / S; // 对预测位置的不确定性

    // ③ 更新
    const double y = z - p;
    p += K0 * y;
    v += K1 * y;

    const double u00 = (1 - K0) * P00, u01 = (1 - K0) * P01;
    const double u10 = P10 - K1 * P00, u11 = P11 - K1 * P01;
    P00 = u00;
    P01 = u01;
    P10 = u10;
    P11 = u11;

    return p;
}