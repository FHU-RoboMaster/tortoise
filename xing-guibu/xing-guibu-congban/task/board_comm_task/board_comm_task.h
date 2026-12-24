/**
 * @file board_comm_task.h
 * @brief CAN3 双板通信任务接口。
 */
#pragma once

/** 2 ms 周期汇总本板控制结果并收发 CAN3 帧。 */
void board_comm_task(void *argument);
