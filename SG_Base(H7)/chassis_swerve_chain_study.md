# Chassis Swerve Chain Study

这个文件把四舵轮底盘控制链路从原工程里单独摘出来，方便只看运动学和控制主线。

原始链路：

```text
StartChassisTask()
-> Chassis_Control()
-> 坐标变换
-> mag/angle 四轮解算
-> NormalizeAngle()
-> Wheel_Cal() / YawAxis_Cal()
-> ChassisBuf 打包发送
```

先忽略这些内容：

- 裁判系统电源输出保护
- 超级电容模式设置
- 功率预测和功率限制
- 调试打印

## 1. 底盘任务入口

来源：`MyTaskHandler.c`

```c
void StartChassisTask(void *argument)
{
    Chassis_Power_Modul_Init(&Chassis_Power_Modul);

    for(;;)
    {
        Chassis_Control(SteeringHandle,
                        VTM.data.rc_ch3 + VTM.mag.xmag,          // x: 横移输入
                        VTM.data.rc_ch2 + VTM.mag.ymag,          // y: 纵移输入
                        VTM.data.rc_pause_button + VTM.mag.wmag, // w: 自转输入
                        VTM.data_flag.rc_stop_flag,              // mode
                        VTM.data.rc_s1,                          // rc_sw
                        VTM.data_flag.kb_f_flag,                 // key_sw
                        -DM_J6006.dm.Position);                  // 底盘参考角

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}
```

这里每 2ms 调用一次底盘控制。舵轮运动学的输入就是：

```text
x_mag: 横向速度指令
y_mag: 纵向速度指令
w_mag: 旋转速度指令
angle: 当前云台 yaw / 底盘参考角
```

## 2. 初始化相关 PID

来源：`M3508Handler.c`

```c
#define SQRT2_OVER_2 0.70710678118f
#define OuterRing_Repeat_Time 15
#define Wheel_Speed_Scale_Factor 8.0f

#define Mp  10.0f
#define Mi  0.1f
#define Md  4.0f

#define Yip 16.0f
#define Yii 0.45f
#define Yid 3.5f
#define Yep 25.0f
#define Yei 0.00f
#define Yed 0.0f

#define ChaP 25.0f
#define ChaI 0.0f
#define ChaD 0.0f

Pid_t ChassisPid = {0};

bool M3508_Init(Steering_Handle_t *steering)
{
    float Mpid[5]  = {Mp, Mi, Md, 10000.0f, 14000.0f};
    float Yipid[5] = {Yip, Yii, Yid, 12000.0f, 12000.0f};
    float Yepid[5] = {Yep, Yei, Yed, 5000.0f, 5000.0f};
    float Chapid[5] = {ChaP, ChaI, ChaD, 5000.0f, 5000.0f};

    for(uint8_t i = 0; i < 4; i++)
    {
        if(Steering_Handle_Init(&steering[i],
                                Mpid,
                                Yipid,
                                Yepid,
                                Inc_Pid,
                                Inc_Pid,
                                Pos_Pid,
                                OuterRing_Repeat_Time) == false)
        {
            return false;
        }
    }

    Pid_Handle_Init(&ChassisPid, Chapid, Pos_Pid);

    return true;
}
```

每个舵轮有两部分：

```text
wheel: 行走轮速度 PID
yawaxis: 舵向轴角度外环 + 舵向速度内环
```

## 3. 最短舵角优化

来源：`M3508Handler.c`

```c
static inline void NormalizeAngle(Forecast_Steer_t *singleStreeing,
                                  SteerYawAxis_t *yawaxis)
{
    float Angle_Diff = singleStreeing->angle - yawaxis->yaw.Angle;

    if(Angle_Diff >= 90.0f)
    {
        singleStreeing->angle -= 180.0f;
        singleStreeing->mag = -singleStreeing->mag;

        if(singleStreeing->angle - yawaxis->yaw.Angle >= 90.0f)
        {
            singleStreeing->angle -= 180.0f;
            singleStreeing->mag = -singleStreeing->mag;
        }
    }
    else if(Angle_Diff <= -90.0f)
    {
        singleStreeing->angle += 180.0f;
        singleStreeing->mag = -singleStreeing->mag;

        if(singleStreeing->angle - yawaxis->yaw.Angle <= -90.0f)
        {
            singleStreeing->angle += 180.0f;
            singleStreeing->mag = -singleStreeing->mag;
        }
    }
}
```

作用：

```text
如果目标舵角和当前舵角差值超过 90 度：
    舵角目标反向 180 度
    轮速目标取反
```

这样舵轮不用转很大角度。比如当前舵角 0 度，目标 170 度，可以改成目标 -10 度，同时轮子反转。

## 4. 轮速 PID 和舵向 PID

来源：`M3508Handler.c`

```c
static inline float Wheel_Cal(float exp, M3508_SinRing_t *wheel)
{
    return PID_Calculate(&wheel->pid, wheel->m3508.Velocity, exp);
}
```

行走轮是单速度环：

```text
目标轮速 exp
实际轮速 wheel->m3508.Velocity
输出行走轮电流命令
```

舵向是串级控制：

```c
static inline float YawAxis_Cal(float exp, SteerYawAxis_t *yawaxis)
{
    exp = fmod(exp, 360.0f);
    exp = exp < 0.0f ? exp + 360.0f : exp;

    if(yawaxis->i == OuterRing_Repeat_Time)
    {
        PID_Calculate_Angle(&yawaxis->extpid, yawaxis->yaw.Angle, exp);
        yawaxis->i = 0;
    }
    else
    {
        yawaxis->i++;
    }

    return PID_Calculate(&yawaxis->inspid,
                         yawaxis->yaw.Velocity,
                         yawaxis->extpid.Tout);
}
```

舵向控制结构：

```text
角度外环：
    目标舵角 exp
    当前舵角 yawaxis->yaw.Angle
    输出目标舵向速度 extpid.Tout

速度内环：
    目标舵向速度 extpid.Tout
    当前舵向速度 yawaxis->yaw.Velocity
    输出舵向电流命令
```

`OuterRing_Repeat_Time = 15` 表示角度外环不是每次都算，速度内环每次都算。

## 5. 底盘旋转反馈估计

来源：`M3508Handler.c`

```c
float wmag_cal(Steering_Handle_t *steering)
{
    if(steering == NULL) return 0.0f;

    float w[4];
    float angle[4];

    angle[0] = steering[0].yawaxis.yaw.Angle / 180.0f * PI - PI * 3.0f / 4.0f;
    angle[1] = steering[1].yawaxis.yaw.Angle / 180.0f * PI + PI * 3.0f / 4.0f;
    angle[2] = steering[2].yawaxis.yaw.Angle / 180.0f * PI - PI * 3.0f / 4.0f;
    angle[3] = steering[3].yawaxis.yaw.Angle / 180.0f * PI + PI * 3.0f / 4.0f;

    for(uint8_t i = 0; i < 4; i++)
    {
        w[i] = steering[i].wheel.m3508.Velocity * arm_cos_f32(angle[i]);
    }

    return (w[0] + w[1] + w[2] + w[3]) / 4.0f;
}
```

这段用于估算当前底盘实际自转速度，后面会补偿到底盘角度里：

```c
angle = (angle + cha_wamg * 0.00545454545f) * PI / 180.0f;
```

## 6. Chassis_Control 学习版

下面是去掉裁判系统保护、超级电容、功率限制之后的核心版本。

来源：`M3508Handler.c`

```c
bool Chassis_Control_Study(Steering_Handle_t *steering,
                           float x_mag,
                           float y_mag,
                           float w_mag,
                           bool mode,
                           uint8_t rc_sw,
                           bool key_sw,
                           float angle)
{
    float x;
    float y;

    /*
     * 当前底盘自转速度估计，用于补偿底盘角度。
     * 原代码变量名是 cha_wamg，应该是 cha_wmag 的拼写误差。
     */
    float cha_wamg = wmag_cal(&steering[0]);

    /*
     * angle 输入单位是度。
     * 这里补偿后转成弧度，供 sin/cos 使用。
     */
    angle = (angle + cha_wamg * 0.00545454545f) * PI / 180.0f;

    /*
     * 坐标变换部分。
     *
     * 不变换：
     *   x = x_mag;
     *   y = y_mag;
     *
     * 变换：
     *   把输入速度旋转 angle。
     *   常用于云台坐标系控制 / 底盘跟随云台控制。
     */
    if(mode == false)
    {
        switch(rc_sw)
        {
            case 0:
                x = x_mag;
                y = y_mag;
                break;

            case 1:
                x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
                y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
                w_mag = PID_Calculate_Angle(&ChassisPid, -DM_J6006.dm.Position, 0.0f);
                break;

            case 2:
                x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
                y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);
                w_mag = 480.0f;
                break;
        }
    }
    else
    {
        x = x_mag * arm_cos_f32(angle) - y_mag * arm_sin_f32(angle);
        y = x_mag * arm_sin_f32(angle) + y_mag * arm_cos_f32(angle);

        if(key_sw == false)
        {
            w_mag = PID_Calculate_Angle(&ChassisPid, -DM_J6006.dm.Position, 0.0f);
        }
        else
        {
            w_mag = 480.0f;
        }
    }

    uint8_t ChassisBuf[16] = {0};
    Forecast_Steer_t forecast_steer[4] = {0};

    /*
     * 四轮目标速度大小解算。
     *
     * 本质：
     *   每个轮子的速度 = 平移速度 + 自转速度在该轮处产生的速度
     *
     * SQRT2_OVER_2 = sqrt(2) / 2
     * 用于正方形四角舵轮的旋转速度投影。
     */
    arm_sqrt_f32(((x + w_mag * SQRT2_OVER_2) * (x + w_mag * SQRT2_OVER_2) +
                  (y + w_mag * SQRT2_OVER_2) * (y + w_mag * SQRT2_OVER_2)),
                 &forecast_steer[0].mag);

    arm_sqrt_f32(((x + w_mag * SQRT2_OVER_2) * (x + w_mag * SQRT2_OVER_2) +
                  (y - w_mag * SQRT2_OVER_2) * (y - w_mag * SQRT2_OVER_2)),
                 &forecast_steer[1].mag);

    arm_sqrt_f32(((x - w_mag * SQRT2_OVER_2) * (x - w_mag * SQRT2_OVER_2) +
                  (y - w_mag * SQRT2_OVER_2) * (y - w_mag * SQRT2_OVER_2)),
                 &forecast_steer[2].mag);

    arm_sqrt_f32(((x - w_mag * SQRT2_OVER_2) * (x - w_mag * SQRT2_OVER_2) +
                  (y + w_mag * SQRT2_OVER_2) * (y + w_mag * SQRT2_OVER_2)),
                 &forecast_steer[3].mag);

    /*
     * 四轮目标舵角解算。
     *
     * atan2f(y_component, x_component) 得到目标速度方向。
     * 后面的 +/-45 度是机械安装角/编码器零位补偿。
     */
    forecast_steer[0].angle =
        (atan2f((-x + y), ( x + y + w_mag)) * 180.0f / PI) - 45.0f;

    forecast_steer[1].angle =
        (atan2f(( x + y), ( x - y + w_mag)) * 180.0f / PI) + 45.0f;

    forecast_steer[2].angle =
        (atan2f(( x - y), (-x - y + w_mag)) * 180.0f / PI) - 45.0f;

    forecast_steer[3].angle =
        (atan2f((-x - y), (-x + y + w_mag)) * 180.0f / PI) + 45.0f;

    /*
     * 对每个舵轮做：
     *   1. 最短舵角优化
     *   2. 行走轮速度 PID
     *   3. 舵向轴角度/速度串级 PID
     */
    for(uint8_t i = 0; i < 4; i++)
    {
        NormalizeAngle(&forecast_steer[i], &steering[i].yawaxis);

        forecast_steer[i].wheel =
            Wheel_Cal(-Wheel_Speed_Scale_Factor * forecast_steer[i].mag,
                      &steering[i].wheel);

        forecast_steer[i].yaw =
            YawAxis_Cal(forecast_steer[i].angle,
                        &steering[i].yawaxis);
    }

    /*
     * float PID 输出转成 int16_t 电流命令。
     */
    for(uint8_t i = 0; i < 4; i++)
    {
        forecast_steer[i].wheel_cmd = (int16_t)forecast_steer[i].wheel;
        forecast_steer[i].yaw_cmd   = (int16_t)forecast_steer[i].yaw;
    }

    /*
     * CAN 数据打包。
     *
     * ChassisBuf[0..7]:
     *   四个行走轮电流，每个 int16_t，高字节在前。
     *
     * ChassisBuf[8..15]:
     *   四个舵向电机电流，每个 int16_t，高字节在前。
     */
    for(uint8_t i = 0; i < 4; i++)
    {
        ChassisBuf[2 * i] =
            (uint8_t)(forecast_steer[i].wheel_cmd >> 8);
        ChassisBuf[2 * i + 1] =
            (uint8_t)(forecast_steer[i].wheel_cmd & 0xFF);

        ChassisBuf[8 + 2 * i] =
            (uint8_t)(forecast_steer[i].yaw_cmd >> 8);
        ChassisBuf[8 + 2 * i + 1] =
            (uint8_t)(forecast_steer[i].yaw_cmd & 0xFF);
    }

    SendChassisInstruction(ChassisBuf);

    return true;
}
```

## 7. 舵轮反馈解析

来源：`BspM3508.c`

```c
bool Steering_Resolving(Steering_Handle_t *steer, const uint8_t *CAN_RX_BUF)
{
    if(steer == NULL || CAN_RX_BUF == NULL) return false;

    /*
     * 行走轮反馈
     */
    steer->wheel.m3508.Angle =
        (int16_t)(CAN_RX_BUF[0] << 8 | CAN_RX_BUF[1]);
    steer->wheel.m3508.Velocity =
        (int16_t)(CAN_RX_BUF[2] << 8 | CAN_RX_BUF[3]);
    steer->wheel.m3508.Current =
        (int16_t)(CAN_RX_BUF[4] << 8 | CAN_RX_BUF[5]);
    steer->wheel.m3508.Temperature =
        (int16_t)CAN_RX_BUF[6];

    /*
     * 舵向轴反馈
     * 角度由 0~65535 映射到 0~360 度。
     */
    steer->yawaxis.yaw.Angle =
        (float)((CAN_RX_BUF[8] << 8 | CAN_RX_BUF[9]) / 65535.0f * 360.0f);
    steer->yawaxis.yaw.Velocity =
        (int16_t)(CAN_RX_BUF[10] << 8 | CAN_RX_BUF[11]);
    steer->yawaxis.yaw.Current =
        (int16_t)(CAN_RX_BUF[12] << 8 | CAN_RX_BUF[13]);
    steer->yawaxis.yaw.Temperature =
        (int16_t)CAN_RX_BUF[14];

    float angle_diff = steer->yawaxis.yaw.Angle - steer->yawaxis.yaw.Last_Angle;

    /*
     * 单圈角归一化到 -180~180。
     */
    if(steer->yawaxis.yaw.Angle > 180.0f)
    {
        steer->yawaxis.yaw.Angle -= 360.0f;
    }
    else if(steer->yawaxis.yaw.Angle < -180.0f)
    {
        steer->yawaxis.yaw.Angle += 360.0f;
    }

    steer->yawaxis.yaw.Total_Angle += angle_diff;
    steer->yawaxis.yaw.Last_Angle = steer->yawaxis.yaw.Angle;

    return true;
}
```

反馈数据进入 `steering[i]` 后，下一次 `Chassis_Control()` 就会用这些真实值做 PID。

## 8. 这条链的数学抽象

可以把原代码理解为：

```text
输入：
    vx = x
    vy = y
    wz = w

对第 i 个舵轮：
    wheel_vector_i = chassis_translation + chassis_rotation_at_wheel_i
    speed_i = vector_length(wheel_vector_i)
    angle_i = vector_direction(wheel_vector_i) - mechanical_offset_i

优化：
    如果 angle_i - current_angle_i 超过 90 度：
        angle_i += 或 -= 180 度
        speed_i = -speed_i

控制：
    wheel_current_i = PID(target_speed_i, real_speed_i)
    yaw_current_i = PID_cascade(target_angle_i, real_angle_i, real_yaw_speed_i)

发送：
    4 个 wheel_current_i + 4 个 yaw_current_i 打包成 16 字节 CAN 帧
```

## 9. 建议阅读顺序

```text
1. StartChassisTask()
2. Chassis_Control_Study() 里的坐标变换
3. 四个 forecast_steer[i].mag
4. 四个 forecast_steer[i].angle
5. NormalizeAngle()
6. Wheel_Cal()
7. YawAxis_Cal()
8. ChassisBuf 打包
9. Steering_Resolving()
```
