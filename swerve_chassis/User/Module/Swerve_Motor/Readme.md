### 推荐的校准大Yaw和舵向电机朝向方式：

1. 先让大 YAW 转到你认为的正前方向。
2. 再手动把某个舵轮机械摆到和大 YAW 同方向。
3. 读取当前：
   - `chassis.steer[i].motor.ecd`
   - `yaw.position`
4. 直接计算：

$$
\text{STR_xx_OFFSET} = \text{motor.ecd} - \text{yaw.position}
$$