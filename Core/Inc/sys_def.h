#ifndef __SYS_DEF_H
#define __SYS_DEF_H

#include <stdint.h>

// --- 系统心跳监控结构体 ---
typedef struct {
    uint32_t sensor_task_tick; // 传感器采集任务心跳
    uint32_t tx_task_tick;     // 数据发送任务心跳
    uint8_t  is_system_running;
} System_Health_t;

// --- 多模态触觉感知节点数据帧 ---
typedef struct {
    uint32_t timestamp;        // 绝对对齐的时间戳
    
    // 12路气压传感器数据阵列
    float pressure[12];        
    
    // 3路 MPU6050 运动学数据
    float acc_x[3]; float acc_y[3]; float acc_z[3];
    float gyro_x[3]; float gyro_y[3]; float gyro_z[3];
    
    // 1路推拉力计异步数据
    float current_force;       
    uint8_t force_updated;     // 异步更新标志
} MultiModal_State_t;

// 外部全局变量声明 (实现在 main.c 中分配内存)
extern volatile System_Health_t sys_health;
extern volatile MultiModal_State_t sensor_data_pool;

#endif /* __SYS_DEF_H */
