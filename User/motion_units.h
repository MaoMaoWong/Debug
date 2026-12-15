#ifndef MOTION_UNITS_H
#define MOTION_UNITS_H

// 轮缘线速度换算为轮轴转速，减速比在各自驱动接口处理。
static inline float WheelRpm(float speed_mm_s, float radius_mm)
{
    return radius_mm > 0.0f ? speed_mm_s * 60.0f / (6.283185307f * radius_mm) : 0.0f;
}

#endif
