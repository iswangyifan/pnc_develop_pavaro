# Planning Fallback设计文档

1.  只在变道状态为LANE\_FOLLOW和CHANGE\_LANE\_PREPARE才启用fallback
    

车辆在实际运行过程中存在变道的情况，变道的时候，会至少有两条参考线，如果第一条参考线（目标车道）规划失败，才会使用第二条参考线（本车道）进行规划。为了使得流程简单，只有在变道状态为LANE\_FOLLOW和CHANGE\_LANE\_PREPARE状态的时候才会调用fallback。fallback一条变道的轨迹本身不合理，并且也存在较大的风险。

2.  尽可能优先使用上一帧的轨迹作为本周期的fallback轨迹
    

两个周期之间时间间隔为0.1s，大多数情况下，环境不会发生较大的变化，在保证安全的前提下，可以使用上一帧的轨迹作为本周期的fallback轨迹。

3.  若连续多帧出现fallback，需要将状态反馈给上层状态机   ？
    
4.  如何判断是否需要执行fallback？在什么地方判断？
    

task执行完后，可以通过查看reference\_line\_info中的path\_data与speed\_data是否为空，判断是否path与speed生成是否失败了。

为了使得fallback流程简化，只在所有refline task执行完成后，如果所有refline都失败，就运行fallback。

![捕获.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/1GXn4ZZzdg1KODQ4/img/342297df-37e1-48e0-a050-7f8bb67cc998.png)

5. fallback总体流程如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6EMLvoZP1UoZJLlw/90c8bcb144464b25ab5847664cd83b4a0706.png)

path fallback流程：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6EMLvoZP1UoZJLlw/2657eff9b61d48b4bac8797c49a017fa0706.png)

使用上一帧轨迹可以采取时间投影，找到当前时间在上一帧轨迹中所对应的点，截取当前点到后面所有的点作为新的轨迹。

speed fallback流程：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6EMLvoZP1UoZJLlw/97816599d4284d5db400679e0d3425990706.png)

上一帧轨迹是否与障碍物存在碰撞，需要检测自车轨迹与障碍物预测轨迹是否存在碰撞。