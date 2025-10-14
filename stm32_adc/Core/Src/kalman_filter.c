#include "kalman_filter.h"

void KalmanFilter_Init(KalmanFilter *kf, float q, float r, float initial_value) {
    kf->q = q;
    kf->r = r;
    kf->x = initial_value;
    kf->p = 1.0f;  // 초기 추정 오차
    kf->k = 0.0f;
}

float KalmanFilter_Update(KalmanFilter *kf, float measurement) {
    // 예측 단계
    kf->p += kf->q;

    // 측정 업데이트
    kf->k = kf->p / (kf->p + kf->r);
    kf->x += kf->k * (measurement - kf->x);
    kf->p *= (1 - kf->k);

    return kf->x;
}
