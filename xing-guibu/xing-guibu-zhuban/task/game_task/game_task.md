# game_task

从板裁判系统接收任务，绑定 `huart10`（USART10，115200，DMA）。

- 仅在 `BOARD_IS_SLAVE` 编译时初始化 `Game_Init(..., &huart10, ...)`；
- 由 `freertos.c` 的 USER CODE 段创建任务（主板不创建）；
- `Game_Update()` 周期 10 ms，超时保持最近一次合法解析结果。
