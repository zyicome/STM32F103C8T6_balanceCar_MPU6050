#ifndef MPU6050FUNCTION_HPP_
#define MPU6050FUNCTION_HPP_

#define MPU6050_ADDR 0x68 // I2C address of MPU6050 AD0为低电平时
#define MPU6050_ADDR_AD0 0x69 // I2C address of MPU6050 AD0为高电平时
// 电源管理相关寄存器
#define PWR_MGMT_1 0x6B // 控制设备电源模式（如休眠模式、唤醒周期、时钟源选择等）
#define PWR_MGMT_2 0x6C // 控制加速度计和陀螺仪各轴的使能状态
// 采样率与同步
#define SMPLRT_DIV 0x19 // 设置采样率分频值，与陀螺仪输出速率相关
#define INT_PIN_CFG 0x37 // 中断引脚配置，可用于同步外部传感器（如磁力计）
// 配置寄存器
#define CONFIG 0x1A // 设置数字低通滤波器（DLPF）带宽，影响数据平滑度
#define GYRO_CONFIG 0x1B // 配置陀螺仪的量程（±250°/s 到 ±2000°/s）
#define ACCEL_CONFIG 0x1C // 配置加速度计的量程（±2g 到 ±16g）
#define WHO_AM_I 0x75 // 设备ID寄存器（默认值0x68），用于验证通信是否正常
#define INT_ENABLE 0x38 // 控制中断信号的使能状态（如数据就绪中断）
// 传感器数据寄存器
#define ACCEL_XOUT_H 0x3B // 加速度计数据（16位，需组合高低字节）
// X轴：0x3B（高字节）、0x3C（低字节）
// Y轴：0x3D（高字节）、0x3E（低字节）
// Z轴：0x3F（高字节）、0x40（低字节）
#define GYRO_XOUT_H 0x43 // 陀螺仪数据（16位，需组合高低字节）
// X轴：0x43（高字节）、0x44（低字节）
// Y轴：0x45（高字节）、0x46（低字节）
// Z轴：0x47（高字节）、0x48（低字节）
#define TEMP_OUT_H 0x41 // 温度传感器数据（16位，需组合高低字节）
// 0x41（高字节）、0x42（低字节）

#define g 9.80665f // 重力加速度常数，单位为 m/s²

#define MPU_OK 0
#define MPU_ERROR -1

#endif // !MPU6050FUNCTION_HPP_
