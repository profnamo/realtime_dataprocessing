/*
 * kalman_filter.h
 *
 *  Created on: Oct 14, 2025
 *      Author: kalchmis
 */

#ifndef SRC_KALMAN_FILTER_H_
#define SRC_KALMAN_FILTER_H_

typedef struct {
 float q;  // 프로세스 노이즈 분산 (Process noise covariance)
    float r;  // 측정 노이즈 분산 (Measurement noise covariance)
    float x;  // 필터링된 추정값 (Estimated value)
    float p;  // 추정 오차 분산 (Estimation error covariance)
    float k;  // 칼만 이득 (Kalman gain)
} KalmanFilter;

void KalmanFilter_Init(KalmanFilter *kf, float q, float r, float initial_value);
float KalmanFilter_Update(KalmanFilter *kf, float measurement);

#endif /* SRC_KALMAN_FILTER_H_ */
