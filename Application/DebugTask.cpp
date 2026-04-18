#include "task_public.h"

#include "main.h"
#include "usart.h"
#include "tim.h"
#include "cmsis_os.h"

#include "PM4310.h"
#include "IMU.h"
#include "PID.h"

extern uint8_t IMU_uartRxBuffer;

constexpr static float yaw_center = -0.456f; // 云台偏航中心位置,单位: rad
constexpr static float pitch_center = 2.31f; // 云台俯仰中心位置,单位: rad

float yaw_speed_imu = 0.0f;      // 云台偏航速度,IMU计算结果,发电机,单位: rpm
float yaw_speed_vision = 0.0f;   // 云台偏航速度,视觉计算结果,给IMU内环,单位: rpm
float pitch_speed_vision = 0.0f; // 云台俯仰速度,视觉计算结果,直接发给电机,单位: rpm

bool stabilizer_enabled = false; // 云台增稳是否开启

PID PID_yaw_imu{
    PID::PID_type::position_type,
    5.0f, 0.0f, 15.0f,
    NAN, NAN,
    900, -900
};

PID PID_yaw{
    PID::PID_type::position_type,
    -0.4f, 0.0f, 0.0f, // 应为负值
    NAN, NAN,
    20, -20
};

PID PID_pitch{
    PID::PID_type::position_type,
    -0.4f, 0.0f, 0.0f, // 应为负值
    NAN, NAN,
    20, -20
};

void enableIMU() {
    HAL_UART_Receive_DMA(&huart1, &IMU_uartRxBuffer, 1);
}

void enable_stabilizer();
void disable_stabilizer();

extern uint8_t commUARTBuffer[32];

void enableCommunicationUART() {
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, commUARTBuffer, 32);
}

// 最多传8个数字，反正试试就知道了
int32_t values[8] = {666, 666};

void commUARTCallback(char *buf) {
    // 只需要两个整数，所以将中间的逗号隔开就行
    char *subStr = buf;
    char *ptr = buf;
    uint8_t valuesIdx = 0;
    while (true) {
        if (((*ptr >= '0') && (*ptr <= '9')) || (*ptr == '+') || (*ptr == '-')) {
            ptr++;
        } else if (*ptr == ',') //遇到逗号
        {
            values[valuesIdx] = atoi(subStr);
            ptr++;
            subStr = ptr;
            valuesIdx += 1;
        } else {
            values[valuesIdx] = atoi(subStr);
            break;
        }
    }
}

PM4310 YawMotor(&hcan1, 0x00);   // 云台偏航电机
PM4310 PitchMotor(&hcan1, 0x01); // 云台俯仰电机

void CAN_InterfaceInit();

void DebugTask(void *argument) {
    CAN_InterfaceInit();
    osDelay(pdMS_TO_TICKS(100));
    enableIMU();
    enableCommunicationUART();

    // 上电复位云台角度
    YawMotor.enable();
    PitchMotor.enable();
    YawMotor.setAngle(yaw_center);
    PitchMotor.setAngle(pitch_center);
    osDelay(500); // 延时确保云台到达指定角度

    // enable_stabilizer();
    HAL_TIM_Base_Start_IT(&htim14); // 开启云台控增稳制采集定时器
    HAL_TIM_Base_Start_IT(&htim13); // 开启视觉追踪定时器
    while (true) {
        osDelay(pdMS_TO_TICKS(100));
    }
}

void CAN_InterfaceInit() {
    CAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) Error_Handler();
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan == &hcan1) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
        if (rx_header.StdId >= 0x500 && rx_header.StdId <= 0x508) {
            if (rx_header.StdId == 0x500) {
                YawMotor.update(rx_data);
            } else if (rx_header.StdId == 0x501) {
                PitchMotor.update(rx_data);
            }
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim == &htim14) {
        // 200Hz,云台增稳,陀螺仪补偿
        if (stabilizer_enabled) {
            PID_yaw_imu.target += yaw_speed_vision / 200 * 6;
            if (PID_yaw_imu.target > 360.0f) {
                PID_yaw_imu.target -= 360.0f;
            } else if (PID_yaw_imu.target < 0.0f) {
                PID_yaw_imu.target += 360.0f;
            }

            // 过零点处理
            if (PID_yaw_imu.target - yawAngle > 180.0f) {
                yaw_speed_imu = PID_yaw_imu.calc(yawAngle + 360.0f);
            } else if (PID_yaw_imu.target - yawAngle < -180.0f) {
                yaw_speed_imu = PID_yaw_imu.calc(yawAngle - 360.0f);
            } else {
                yaw_speed_imu = PID_yaw_imu.calc(yawAngle);
            }
        } else {
            yaw_speed_imu = 0;
        }
        YawMotor.setSpeed(yaw_speed_imu);
    } else if (htim == &htim13) {
        // 100Hz
        // 视觉追踪相关代码
        // 这里可以添加处理视觉追踪的逻辑
        if (values[0] == 666 && values[1] == 666) {
            // 666，关闭imu增稳
            disable_stabilizer();
        } else {
            enable_stabilizer();

            if (values[0] < -320 || values[0] > 320 || values[1] < -240 || values[1] > 240) {
                if (values[0] == 404 && values[1] == 404) {
                    // 404错误，表示没有检测到目标，停止转动，并且应该可以用手拨动电机
                    yaw_speed_vision = 0.0f;   // 停止偏航
                    pitch_speed_vision = 0.0f; // 停止俯仰
                } else if (values[0] == 333 && values[1] == 333) {
                    // 333错误，表示目标超出范围，变成速度控制
                    yaw_speed_vision = values[2] / 100.0f; // 设置yaw速度
                    pitch_speed_vision = NAN;
                    PitchMotor.setAngle(pitch_center); // 设置俯仰角度为中心位置
                }
            } else {
                // 视觉追踪逻辑
                // 这里可以添加处理视觉追踪的逻辑
                float yaw_error = values[0];
                float pitch_error = values[1];
                yaw_speed_vision = PID_yaw.calc(yaw_error);       // 设置yaw轴转速,rpm
                pitch_speed_vision = PID_pitch.calc(pitch_error); // 设置yaw轴转速,rpm
            }
        }

        /*==============pitch轴限位===============*/
        if (!std::isnan(pitch_speed_vision)) {
            if (pitch_speed_vision > 0) {
                if (PitchMotor.angle > 2.35) PitchMotor.setSpeed(0);
                else PitchMotor.setSpeed(pitch_speed_vision);
            } else if (pitch_speed_vision < 0) {
                if (PitchMotor.angle < 2.15) PitchMotor.setSpeed(0);
                else PitchMotor.setSpeed(pitch_speed_vision);
            } else {
                PitchMotor.setSpeed(0); // 停止俯仰
            }
        }

    }
}

void enable_stabilizer() {
    if (stabilizer_enabled) return;
    PID_yaw_imu.target = yawAngle; // 设置当前角度为目标角度
    stabilizer_enabled = true;
}

void disable_stabilizer() {
    if (!stabilizer_enabled) return;
    stabilizer_enabled = false;
}
