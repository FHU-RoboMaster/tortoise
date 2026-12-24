# imu_485_task

DM-IMU-L1（RS485，USART2，2 Mbps，DMA）任务，只在主板运行。

YAW 世界角速度内环需要角速度，因此任务关闭自动轮询后交替请求 `IMU485_RID_GYRO`
与 `IMU485_RID_EULER`，每次请求后让出 1 ms，两项各约 500 Hz。控制层通过
`imu_485_device->data.yaw/pitch/roll/gyro` 读取姿态和角速度，并同时检查
EULER/GYRO 有效位与各自时间戳。

- `IMU485_t *imu_485_device`：全局对象；
- 从板不创建该任务；
- 如果模块本身已配置为主动上报，驱动仍会自动识别并切换接收模式。
