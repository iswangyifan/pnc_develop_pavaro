# common/freespace

静态可通行空间的数据契约。

## 当前模型

- `WorldModel::freespace`：沿参考路径采样后的可通行空间，类型为 `FreeSpace`。
- `FreeSpaceSample`：单个 `s` 位置的道路横向范围、被占用区间和可通行区间。
- `FreeSpaceBlockedInterval`：由静态障碍物或静态 OCC 扣除出的横向占用区间。

## 边界

- 只描述“哪里能走”。
- 不定义 WARNING / IMMINENT / CRITICAL。
- 不决定刹车或避让动作。
