#include "CXXmain.hpp"

// const variables
/* USER CODE BEGIN CV */

/* USER CODE END CV */

// define
/* USER CODE BEGIN D */

/* USER CODE END D */

// variables
/* USER CODE BEGIN V */
SerialPlot UART1_serialplot; // 创建SerialPlot对象，用于串口通信
uint8_t rx_buffer[64]; // 接收缓冲区
uint8_t tx_buffer[21]; // 发送缓冲区

PS2 ps2;

// 创建BLDCMotor对象
BLDCMotor left_motor; // 创建BLDCMotor对象
BLDCMotor right_motor; // 创建BLDCMotor对象

int motor_mode = 0; // 默认速度环控制 - 0， 角度环控制 - 1
int button_changed = 0;
int test_mode = 0; // 测试模式开关，0为关闭，1为开启 用L1来控制开启，并且需在红灯模式下才有
int test_changed = 0;
int velocity_mode = 0;
int velocity_changed = 0;

float target_velocity = 0.0f; // 目标速度
float target_angle = 0.0f; // 目标角度
float uq_angle = 0.0f; // 达到目标角度所需的电压
float uq_velocity = 0.0f; // 达到目标速度所需的电压
float uq = 0.0f; // d轴分量电压
float uq_left = 0.0f; // 左电机d轴分量电压
float uq_right = 0.0f; // 右电机d轴分量电压

float pid_angle_add = 0.0f;

PIDController rotation_pid_controller; // 旋转PID控制器
float target_rotation_velocity = 0.0f; // 目标旋转速度
float uq_rotation = 0.0f; // 达到目标旋转速度所需的电压

float pid_angle[3] = {0.0f, 0.0f, 0.0f}; // PID角度控制参数
float pid_velocity[3] = {0.0f, 0.0f, 0.0f}; // PID速度控制参数
float pid_rotation[3] = {0.0f, 0.0f, 0.0f}; // PID旋转控制参数

float left_motor_angle = 0.0f; // 左电机角度
float right_motor_angle = 0.0f; // 右电机角度

//JY60 jy60; // 创建JY60对象，用于陀螺仪数据获取
MPU6050 mpu6050; // 创建MPU6050对象，用于陀螺仪数据获取
float roll = 0.0f; // 俯仰角
float yaw = 0.0f; // 偏航角
float pitch = 0.0f; // 滚转角
unsigned long jy60_last_time_ms;
unsigned long jy60_time_ms = 0; // JY60接收数据的间隔时间

unsigned long motor_last_time_ms;
unsigned long motor_time_ms = 0; // motor接收数据的间隔时间

ADC adc; // 创建ADC对象
float adc_in1_voltage = 0.0f; // ADC通道1电压
float adc_in2_voltage = 0.0f; // ADC通道2电压
/* USER CODE END V */

// function prototypes
/* USER CODE BEGIN FP */
void SerialPlotCallback(uint8_t *Buffer, uint16_t Length)
{
    // float data;
    // uint8_t value = 0;
    // float kp, ki, kd, min, max;
    // value = Buffer[0]; // 获取命令字节
    // // 将四位uint8_t数据转换为float
    // // 将 buffer 中的 4 个字节复制到 float 类型的变量中
    // std::memcpy(&data, &Buffer[1], sizeof(float));
    // kp = data; // 获取Kp值
    // std::memcpy(&data, &Buffer[5], sizeof(float));
    // ki = data; // 获取Ki值
    // std::memcpy(&data, &Buffer[9], sizeof(float));
    // kd = data; // 获取Kd值
    // std::memcpy(&data, &Buffer[13], sizeof(float));
    // min = data; // 获取min值
    // std::memcpy(&data, &Buffer[17], sizeof(float));
    // max = data; // 获取max值
    // if(value == 0)
    // {
    //     left_motor.createPIDController(left_motor.velocity_pid_controller_, kp, ki, kd, min, max); // 创建速度PID控制器
    // }
    // else if(value == 1)
    // {
    //     left_motor.createPIDController(left_motor.angle_pid_controller_, kp, ki, kd, min, max); // 创建速度PID控制器
    // }
}
/* USER CODE END FP */

int main()
{
    HAL_Init(); // 初始化HAL库
    SystemClock_Config(); // 配置系统时钟
    // init
    /* USER CODE BEGIN Init */
    MX_GPIO_Init(); // 初始化GPIO
    MX_DMA_Init();
    MX_TIM1_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    MX_SPI1_Init();
    MX_TIM2_Init();
    MX_I2C2_Init();
    MX_ADC1_Init();
    /* USER CODE END Init */

    /* USER CODE BEGIN */
    __HAL_RCC_I2C1_CLK_ENABLE(); // 启用I2C1时钟
    __HAL_RCC_I2C2_CLK_ENABLE(); // 启用I2C2时钟

    __HAL_TIM_ENABLE(&htim1); // 启用定时器1
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // 启动PWM通道1
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); // 启动PWM通道2
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); // 启动PWM通道3

    __HAL_TIM_ENABLE(&htim2); // 启用定时器2
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // 启动PWM通道1
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // 启动PWM通道2
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3); // 启动PWM通道3

    //jy60.setUART(&huart1, true); // 设置JY60的UART句柄
    UART1_serialplot.setUART(&huart1, rx_buffer, sizeof(rx_buffer), SerialPlotCallback); // 设置SerialPlot的UART句柄和回调函数

    ps2.setSPI(&hspi1); // 设置PS2控制器的SPI句柄

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

    adc.initADC(&hadc1, 2); // 初始化ADC，设置通道数量为2

    target_angle = -2.0 * M_PI / 180.0; // 初始目标角度为-2度

    // 初始化陀螺仪
    mpu6050.MPU6050Init(&hi2c1); // 初始化MPU6050，使用I2C1句柄
    mpu6050.mpu6050_params_.update_time = 0.001f;

    // 初始化左电机
    HAL_GPIO_WritePin(GPIOA, LEFT_MOTOR_ENABLE_Pin, GPIO_PIN_SET); // 启用左电机

    left_motor.setMotorParameters(-1, 7, 1000, 10.0f, 12.0f); // 设置电机参数
    left_motor.createAs5600(&hi2c1, 0.0005f); // 设置AS5600的I2C句柄和采样时间
    while(left_motor.as5600_.getAngle() == AS5600_ERROR) // 等待AS5600的I2C句柄设置完成
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
        // 重启I2C总线
        HAL_I2C_DeInit(&hi2c1); // 反初始化I2C1
        HAL_I2C_Init(&hi2c1); // 重新初始化I2C1
        __HAL_RCC_I2C1_CLK_ENABLE(); // 启用I2C1时钟
        left_motor.createAs5600(&hi2c1, 0.0005f); // 设置AS5600的I2C句柄和采样时间
        HAL_Delay(500); // 延时500ms
    }
    pid_velocity[0] = 0.0950f;
    //pid_velocity[0] = 0.0f;
    pid_velocity[1] = pid_velocity[0] / 200.0f;
    pid_velocity[2] = 0.0f;
    left_motor.createPIDController(left_motor.velocity_pid_controller_, pid_velocity[0], pid_velocity[1], pid_velocity[2], -6, 6); // 创建PID控制器
    //left_motor.createPIDController(left_motor.velocity_pid_controller_, 0.06, 0.06 / 200.0f, 0, -6, 6); // 创建PID控制器 优版
    pid_angle[0] = 13.4f;
    pid_angle[1] = 0.0f;
    pid_angle[2] = 0.09f;
    left_motor.createPIDController(left_motor.angle_pid_controller_, pid_angle[0], pid_angle[1], pid_angle[2], -20, 20); // 创建角度控制器
    //left_motor.createPIDController(left_motor.angle_pid_controller_, 0, 0.00, 0.0, -6, 6); // 创建角度控制器
    left_motor.initPWM(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3); // 初始化PWM通道
    left_motor.initZeroAngleBias(); // 初始化电角度零位偏移

    // 初始化右电机
    HAL_GPIO_WritePin(GPIOA, RIGHT_MOTOR_ENABLE_Pin, GPIO_PIN_SET); // 启用右电机
    
    right_motor.setMotorParameters(1, 7, 1000, 10.0f, 12.0f); // 设置电机参数
    right_motor.createAs5600(&hi2c2, 0.0005); // 设置AS5600的I2C句柄和采样时间
    while(right_motor.as5600_.getAngle() == AS5600_ERROR) // 等待AS5600的I2C句柄设置完成
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
        // 重启I2C总线
        HAL_I2C_DeInit(&hi2c2); // 反初始化I2C1
        HAL_I2C_Init(&hi2c2); // 重新初始化I2C1
        __HAL_RCC_I2C2_CLK_ENABLE(); // 启用I2C2时钟
        right_motor.createAs5600(&hi2c2, 0.0005f); // 设置AS5600的I2C句柄和采样时间
        HAL_Delay(500); // 延时500ms
    }
    right_motor.createPIDController(right_motor.velocity_pid_controller_, 0.2, 0.2, 0.0, -6, 6); // 创建PID控制器
    //right_motor.createPIDController(right_motor.velocity_pid_controller_, 0.06, 0.06 / 200.0f, 0, -6, 6); // 创建PID控制器 优版
    right_motor.createPIDController(right_motor.angle_pid_controller_, 5.80, 0.85, 0.01, -100, 100); // 创建角度控制器
    right_motor.initPWM(&htim2, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3); // 初始化PWM通道
    right_motor.initZeroAngleBias(); // 初始化电角度零位偏移

    // pid控制器初始化
    pid_rotation[0] = 0.1f; // 设置旋转PID控制器的Kp
    pid_rotation[1] = 0.0f; // 设置旋转PID控制器的Ki
    pid_rotation[2] = 0.0f; // 设置旋转PID控制器的Kd
    rotation_pid_controller.setPIDParameters(pid_rotation[0], pid_rotation[1], pid_rotation[2], -20, 20); // 创建旋转PID控制器

    // 创建滤波器
    LowPassFilter low_pass_filter_angle = LowPassFilter();
    low_pass_filter_angle.setTS(0.0005); // 创建低通滤波器对象

    LowPassFilter low_pass_filter_Uq_angle = LowPassFilter();
    low_pass_filter_Uq_angle.setTS(0.0005); // 创建低通滤波器对象

    LowPassFilter low_pass_filter_Uq_velocity = LowPassFilter();
    low_pass_filter_Uq_velocity.setTS(0.0005); // 创建低通滤波器对象

    MX_TIM3_Init();
    MX_TIM4_Init();

    TIM_HandleTypeDef TimHandle = {0};
    // TimHandle.Instance = TIM4;
    // TimHandle.Init.Prescaler = 7200 - 1; // 设置定时器3的预分频器为7200-1，计数频率为10kHz
    // TimHandle.Init.Period = 100 - 1;  // 设置定时器3的自动重装载值为100-1，定时器周期为10ms
    // TimHandle.Init.CounterMode = TIM_COUNTERMODE_UP;
    // HAL_TIM_Base_Init(&TimHandle);
    // HAL_TIM_Base_Start_IT(&htim4); // 启动定时器2并启动中断

    TimHandle.Instance = TIM3;
    TimHandle.Init.Prescaler = 7200 - 1; // 设置定时器3的预分频器为7200-1，计数频率为10kHz
    TimHandle.Init.Period = 1000 - 1;  // 设置定时器3的自动重装载值为1000-1，定时器周期为100ms
    TimHandle.Init.CounterMode = TIM_COUNTERMODE_UP;
    HAL_TIM_Base_Init(&TimHandle);
    HAL_TIM_Base_Start_IT(&htim3); // 启动定时器2并启动中断

    HAL_GPIO_WritePin(GPIOC, LED_Pin, GPIO_PIN_RESET);

    // 初始电机不转
    HAL_GPIO_WritePin(GPIOA, LEFT_MOTOR_ENABLE_Pin, GPIO_PIN_RESET); // 关闭左电机
    HAL_GPIO_WritePin(GPIOA, RIGHT_MOTOR_ENABLE_Pin, GPIO_PIN_RESET); // 关闭右电机
    /* USER CODE END 2 */
    
    while (1)
    {
        //Loop
        /* USER CODE BEGIN WHILE */
        // ADC获取
        // adc_in1_voltage = adc.getADCVoltage(0); // 获取ADC通道1电压
        // adc_in2_voltage = adc.getADCVoltage(1); // 获取ADC通道2电压

        // 根据PS2数据控制电机旋转到指定速度
        if(ps2.ps2_data_.X == BUTTON_ON)
        {
            HAL_GPIO_WritePin(GPIOA, LEFT_MOTOR_ENABLE_Pin, GPIO_PIN_RESET); // 关闭电机
            HAL_GPIO_WritePin(GPIOA, RIGHT_MOTOR_ENABLE_Pin, GPIO_PIN_RESET); // 关闭右电机
            motor_mode = 0;
            button_changed = 0; // 重置按钮状态
        }
        else if(ps2.ps2_data_.Y == BUTTON_ON)
        {
            HAL_GPIO_WritePin(GPIOA, LEFT_MOTOR_ENABLE_Pin, GPIO_PIN_SET); // 启动电机
            HAL_GPIO_WritePin(GPIOA, RIGHT_MOTOR_ENABLE_Pin, GPIO_PIN_SET); // 启动右电机
            motor_mode = 0;
            button_changed = 0; // 重置按钮状态
        }

        if(ps2.ps2_data_.A == BUTTON_ON) // 模式A：速度环控制模式
        {
            motor_mode = 0;
            button_changed = 0; // 重置按钮状态
            //left_motor.createPIDController(left_motor.velocity_pid_controller_, 0.2, 0.2, 0.0, -6, 6); // 创建PID控制器
            //right_motor.createPIDController(right_motor.velocity_pid_controller_, 0.2, 0.2, 0.0, -6, 6); // 创建PID控制器
        }
        else if(ps2.ps2_data_.B == BUTTON_ON) // 模式B：角度环控制模式
        {
            motor_mode = 1;
            button_changed = 0; // 重置按钮状态
        }

        if(ps2.ps2_data_.L1 == BUTTON_ON) // 如果按下L1键
        {
            if(test_changed == 0)
            {
                if(test_mode == 0) // 之前为未开启测试模式
                {
                    test_mode = 1; // 设置为开启测试模式
                    target_angle = pitch; // 将当前pitch转换为目标角度
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                    button_changed = 0; // 重置按钮状态
                }
                else if(test_mode == 1) // 如果之前为开启测试模式
                {
                    test_mode = 0; // 设置为关闭测试模式
                    target_angle = pitch; // 将当前pitch转换为目标角度
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                    button_changed = 0; // 重置按钮状态
                }
                test_changed = 1; // 设置为已按下
            }
        }
        else if(ps2.ps2_data_.L1 == BUTTON_OFF) // 如果L1键未按下
        {
            test_changed = 0; // 重置按钮状态
        }

        if (ps2.ps2_data_.R1 == BUTTON_ON) // 如果按下R1键
        {
            if(velocity_changed == 0) // 之前为未按下
            {
                if(velocity_mode == 0) // 如果之前为速度环控制模式
                {
                    velocity_mode = 1; // 切换到角度环控制模式
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                    button_changed = 0; // 重置按钮状态
                }
                else if(velocity_mode == 1) // 如果之前为角度环控制模式
                {
                    velocity_mode = 0; // 切换到速度环控制模式
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                    button_changed = 0; // 重置按钮状态
                }
                velocity_changed = 1; // 设置为已按下
            }
        }
        else if(ps2.ps2_data_.R1 == BUTTON_OFF) // 如果R1键未按下
        {
            velocity_changed = 0; // 重置按钮状态
        }

        if (ps2.ps2_data_.mode == RED_MODE) // 如果处于红灯模式
        {
            target_velocity = - (float)ps2.ps2_data_.right_joystick_y / 127.0f * 12.0f; // 将左摇杆X轴值转换为目标速度
            target_rotation_velocity = (float)ps2.ps2_data_.left_joystick_x / 127.0f * 10.0f; // 将右摇杆Y轴值转换为目标旋转速度
        }
        else if(ps2.ps2_data_.mode == GREEN_MODE) // 如果处于绿灯模式
        {
            target_velocity = 0.0f; // 目标速度为0
        }

        if(velocity_mode == 0 and ps2.ps2_data_.mode != RED_MODE)
        {
            if(motor_mode == 0)
            {
                if(ps2.ps2_data_.mode == GREEN_MODE) 
                {
                    if(ps2.ps2_data_.UP == BUTTON_ON) // 如果按下UP键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_angle[0] = pid_angle[0] + 0.1f; // 增加PID角度控制参数Kp
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.DOWN == BUTTON_ON) // 如果按下DOWN键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_angle[0] = pid_angle[0] - 0.1f; // 减少PID角度控制参数Kp
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.UP == BUTTON_OFF && ps2.ps2_data_.DOWN == BUTTON_OFF) // 如果UP和DOWN键都未按下
                    {
                        button_changed = 0; // 重置按钮状态
                    }
                }
            }
            else if(motor_mode == 1)
            {
                if(ps2.ps2_data_.mode == GREEN_MODE) 
                {
                    if(ps2.ps2_data_.UP == BUTTON_ON) // 如果按下UP键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_angle[2] = pid_angle[2] + 0.01f; // 增加PID角度控制参数Kd
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.DOWN == BUTTON_ON) // 如果按下DOWN键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_angle[2] = pid_angle[2] - 0.01f; // 减少PID角度控制参数Kd
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.UP == BUTTON_OFF && ps2.ps2_data_.DOWN == BUTTON_OFF) // 如果UP和DOWN键都未按下
                    {
                        button_changed = 0; // 重置按钮状态
                    }
                }
            }
        }
            else if(velocity_mode==1)
            {
                if(motor_mode == 0)
                {
                if(ps2.ps2_data_.mode == GREEN_MODE) 
                {
                    if(ps2.ps2_data_.UP == BUTTON_ON) // 如果按下UP键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_velocity[0] = pid_velocity[0] + 0.001f; // 增加PID角度控制参数Kp
                            pid_velocity[1] = pid_velocity[0] / 200.0f; // 设置PID速度控制参数Ki为Kp的1/200
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.DOWN == BUTTON_ON) // 如果按下DOWN键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_velocity[0] = pid_velocity[0] - 0.001f; // 减少PID角度控制参数Kp
                            pid_velocity[1] = pid_velocity[0] / 200.0f; // 设置PID速度控制参数Ki为Kp的1/200
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.UP == BUTTON_OFF && ps2.ps2_data_.DOWN == BUTTON_OFF) // 如果UP和DOWN键都未按下
                    {
                        button_changed = 0; // 重置按钮状态
                    }
                }
            }
            else if(motor_mode == 1)
            {
                if(ps2.ps2_data_.mode == GREEN_MODE) 
                {
                    if(ps2.ps2_data_.UP == BUTTON_ON) // 如果按下UP键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_rotation[0] = pid_rotation[0] + 0.1f;
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.DOWN == BUTTON_ON) // 如果按下DOWN键
                    {
                        if(button_changed == 0) // 之前为未按下
                        {
                            pid_rotation[0] = pid_rotation[0] - 0.1f;
                            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
                            button_changed = 1; // 设置为已按下
                        }
                    }
                    else if(ps2.ps2_data_.UP == BUTTON_OFF && ps2.ps2_data_.DOWN == BUTTON_OFF) // 如果UP和DOWN键都未按下
                    {
                        button_changed = 0; // 重置按钮状态
                    }
                }
            }
            }

        // 发送数据到串口
        tx_buffer[0] = 0xAB; // 起始字节
        // 组合陀螺仪数据
        for(uint8_t i = 0;i<4;i++)
        {
            tx_buffer[i +1] = *((char *)&pid_angle[0] + i);
        }
        for(uint8_t i = 0;i<4;i++)
        {
            tx_buffer[i +5] = *((char *)&pid_angle[2] + i);
        }
        for(uint8_t i = 0;i<4;i++)
        {
            tx_buffer[i +9] = *((char *)&pid_velocity[0] + i);
        }   
        for(uint8_t i = 0;i<4;i++)
        {
            tx_buffer[i +13] = *((char *)&pid_rotation[0] + i);
        }
        float pitch_angle = pitch * 57.3f; // 将俯仰角度转换为度
        for(uint8_t i = 0;i<4;i++)
        {
            tx_buffer[i +17] = *((char *)&pitch_angle + i);
        }
        UART1_serialplot.sendData(tx_buffer, sizeof(tx_buffer)); // 发送数据到串口

        if(mpu6050.MPU6050GetIMUData() != MPU_OK)
        {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // 切换LED状态
            // 重启I2C总线
            HAL_I2C_DeInit(&hi2c1); // 反初始化I2C1
            HAL_I2C_Init(&hi2c1); // 重新初始化I2C1
            __HAL_RCC_I2C1_CLK_ENABLE(); // 启用I2C1时钟
        }
        pitch = mpu6050.imu_data_.pitch; // 获取俯仰角度
        pitch = low_pass_filter_angle.filter(pitch); // 对俯仰角度进行低通滤波

        if(fabs(pitch * 57.3f) > 30.0f)
        {
            pid_angle_add = (fabs(pitch * 57.3f) - 30.0f) * 0.10f;
        }
        else
        {
            pid_angle_add = 0.0f;
        }

        left_motor.angle_pid_controller_.setPIDParameters(pid_angle[0] + pid_angle_add, pid_angle[1], pid_angle[2], -20, 20); // 设置左电机角度PID参数
        left_motor.velocity_pid_controller_.setPIDParameters(pid_velocity[0], pid_velocity[1], pid_velocity[2], -20, 20); // 设置左电机速度PID参数
        rotation_pid_controller.setPIDParameters(pid_rotation[0], pid_rotation[1], pid_rotation[2], -20, 20); // 创建旋转PID控制器
        //left_motor.angle_pid_controller_.setPIDParameters(0, 0, 0.2, -20, 20); // 设置左电机角度PID参数
        //left_motor.velocity_pid_controller_.setPIDParameters(0, 0, 0, -20, 20); // 设置左电机速度PID参数

        // 平衡车程序
        float now_angle = pitch; // 当前角度
        uq_angle = left_motor.angleLoop(target_angle, now_angle); // 角度环控制，得到目标速度

        float now_velocity = (left_motor.as5600_.getVelocity() + right_motor.as5600_.getVelocity()) / 2.0f; // 当前速度取两电机平均值
        uq_velocity = left_motor.velocityLoop(target_velocity, now_velocity); // 速度环控制，得到目标电压

        float now_rotation_velocity = (left_motor.as5600_.getVelocity() - right_motor.as5600_.getVelocity()) / 2.0f; // 当前旋转速度取两电机平均值
        uq_rotation = rotation_pid_controller.PIDControlWithRange(target_rotation_velocity - now_rotation_velocity); // 旋转环控制，得到目标电压

        // 撞击倒地保护
        // if (fabs(now_angle) > 30.0f)
        // {
        //     uq_velocity = 0.0f; // 如果角度超过30度，速度环控制电压设为0
        // }

        uq = -(uq_angle + uq_velocity); // 目标电压为角度环和速度环

        uq_left = uq + uq_rotation; // 左电机的d轴分量电压
        uq_right = uq - uq_rotation; // 右电机的d轴分量电压

        uq_left = constrain(uq_left, -12.0f, 12.0f);
        uq_right = constrain(uq_right, -12.0f, 12.0f);
        
        left_motor.setPhaseVoltage(uq_left, 0.0f, left_motor.getMotorAngleEl()); // 设置左电机相电压
        right_motor.setPhaseVoltage(uq_right, 0.0f, right_motor.getMotorAngleEl()); // 设置右电机相电压

        unsigned long now_time_ms = HAL_GetTick(); // 获取当前时间戳
        motor_time_ms = now_time_ms - motor_last_time_ms; // 计算电机控制的间隔时间
        motor_last_time_ms = now_time_ms; // 更新上次电机控制的时间戳

        mpu6050.mpu6050_params_.update_time = motor_time_ms / 1000.0f; // 更新MPU6050的采样时间

        // left_motor_angle = left_motor.as5600_.getAngle(); // 获取左电机角度
        // right_motor_angle = right_motor.as5600_.getAngle(); // 获取右电机角度
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM3)
    {
        ps2.getPS2Data(); // 获取PS2控制器数据
    }
}

// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
// {
//     if (huart->Instance == USART1) // 如果是USART1接收事件
//     {
//         unsigned long jy60_now_time_ms = HAL_GetTick(); // 获取当前时间戳
//         jy60_time_ms = jy60_now_time_ms - jy60_last_time_ms; // 计算JY60接收数据的间隔时间
//         jy60_last_time_ms = jy60_now_time_ms; // 更新上次接收数据的时间戳
//         jy60.is_data_update = true; // 设置数据更新标志位为true
//         if (jy60.getDataDMA() == JY60_OK) // 获取JY60传感器数据
//         {
//             roll = jy60.imu_datas[0]; // 获取滚转角度
//             pitch = jy60.imu_datas[1]; // 获取俯仰角度
//             yaw = jy60.imu_datas[2]; // 获取偏航角度
//         }
//         HAL_UARTEx_ReceiveToIdle_DMA(
//             huart, 
//             jy60.rx_buffer_dma, 
//             sizeof(jy60.rx_buffer_dma)
//         );
//     }
    // if (huart->Instance == USART2) // 如果是USART2接收事件
    // {
    //     UART2_serialplot.UART_manager_->Callback_Function(
    //         UART2_serialplot.UART_manager_->Rx_Buffer,
    //         UART2_serialplot.UART_manager_->Rx_Buffer_Size
    //     );
    //     HAL_UARTEx_ReceiveToIdle_DMA(
    //         huart, 
    //         UART2_serialplot.UART_manager_->Rx_Buffer, 
    //         UART2_serialplot.UART_manager_->Rx_Buffer_Size
    //     );
    // }
//}