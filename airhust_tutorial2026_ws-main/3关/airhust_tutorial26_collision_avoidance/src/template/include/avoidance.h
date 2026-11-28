#pragma once

#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>

//全局变量
//--------------------------------------------雷达（三维点云）--------------------------------------------------
#define BIN_NUM      360                                       //水平方向 1[度] 一个 bin
#define NO_OBSTACLE  100.0f                                    //该方向无有效点时的哨兵距离 [m]

float bin_range[BIN_NUM];                                       //每个 bin 内最近障碍物的水平距离 [m]
int   bin_valid = 0;                                            //本帧有数据的 bin 个数（调试用）

int range_min;                                                  //参与搜索的最小 bin [度]
int range_max;                                                  //参与搜索的最大 bin [度]

float z_band             = 0.30f;                               //"0 度平面"上下取点的高度带 [m]
float min_obstacle_range = 0.15f;                               //小于该距离的点丢弃（自车/地面噪点） [m]
float max_obstacle_range = 8.00f;                               //大于该距离的点丢弃 [m]

//--------------------------------------------算法相关--------------------------------------------------
float R_outside,R_inside;                                       //安全半径 [避障算法相关参数]
float p_R;                                                      //大圈比例参数
float p_r;                                                      //小圈比例参数
float distance_c = NO_OBSTACLE, angle_c = 0;                    //最近障碍物距离[m] 角度[度]（初值=无障碍，避免首帧 0/0）
float distance_cx,distance_cy;                                  //最近障碍物距离XY
float vel_collision[2];                                         //躲避障碍部分速度
float vel_collision_ENU[2];                                     //躲避障碍部分世界速度
float vel_collision_max;                                        //躲避障碍部分速度限幅
float p_xy;                                                     //追踪部分位置环P
float vel_track[2];                                             //追踪部分速度
float vel_track_max;                                            //追踪部分速度限幅

//--------------------------------------------可调常数（写死在代码里的策略参数）--------------------------------------------------
// 绕行侧：+1 = 固定向左绕, -1 = 固定向右绕
// 场景左右对称，把绕行侧固定成常量，可以消除"由某一帧的观测噪声决定方向"带来的不可复现问题。
// 演示时想换一边绕，只改这一行。
const int   kDetourSide = +1;
int         detour_side = 0;                                    //本帧实际使用的绕行侧

// "最近障碍物"的选择迟滞：上一帧选中的 bin 只要不比新候选远太多，就继续沿用它。
// 两根柱子左右对称时，两侧距离差只有几厘米，没有迟滞就会逐帧翻转，斥力方向随之左右跳。
int   sticky_bin  = -1;                                         //上一帧选中的 bin
float sticky_hyst = 0.20f;                                      //切换死区 [m]

// 避障时追踪速度的衰减系数。注意：必须作用在"限幅之后"，否则远距离时会被限幅吃掉。
const float kTrackDecayDuringAvoid = 0.50f;

// 外圈斥力中"沿目标方向向后"的分量最多保留多少（0=完全不刹车，1=完整刹车）。
// 内圈不衰减：真危险时才允许把速度刹停。
const float kBrakeGainOuter = 0.20f;

// 合成速度沿"目标方向"的最小分量 [m/s]：避障只改变方向，不允许真正倒退。
const float kMinForward = 0.03f;

// 切向权重：斥力方向 = 径向 + kTanWeight * 绕行侧 * 切向
const float kTanWeight = 0.80f;

// 恒定侧向偏置 [m/s]：即使两柱完全对称，也保证横向方向不依赖"谁更近"
const float kSideBias  = 0.15f;

//--------------------------------------------输出--------------------------------------------------
std_msgs::Bool flag_collision_avoidance;                       //是否进入避障模式标志位
float vel_sp_ENU[2];                                            //ENU下的总速度
float vel_sp_max;                                               //总速度限幅


//机体系向量 -> 世界系向量（绕 z 轴逆时针转 yaw 弧度）
void rotation_yaw(float yaw_angle, float input[2], float output[2])
{
	output[0] = input[0] * cos(yaw_angle) - input[1] * sin(yaw_angle);
	output[1] = input[0] * sin(yaw_angle) + input[1] * cos(yaw_angle);
}

//在 360 个 bin 里找最近的障碍物：distance_c 为水平距离[m]，angle_c 为机体系角度[度]，0 度 = 机头方向
//带迟滞：避免两个等距障碍物之间逐帧来回切换
void cal_min_distance()
{
    distance_c = NO_OBSTACLE;
    angle_c    = 0;
    bin_valid  = 0;

    int   best_bin  = -1;
    float best_dist = NO_OBSTACLE;

    for (int i = range_min; i <= range_max; i++)
    {
        if (i < 0 || i >= BIN_NUM) continue;            //参数写错了就跳过
        if (bin_range[i] >= NO_OBSTACLE) continue;      //这个方向本帧没有点
        bin_valid++;
        if (bin_range[i] < best_dist)
        {
            best_dist = bin_range[i];
            best_bin  = i;
        }
    }

    //本帧完全没有障碍物：清空迟滞状态
    if (best_bin < 0)
    {
        sticky_bin = -1;
        return;
    }

    //迟滞：上一帧的选点仍然有效，且不比新候选远出 sticky_hyst 以上，就继续用它
    if (sticky_bin >= 0 &&
        bin_range[sticky_bin] < NO_OBSTACLE &&
        bin_range[sticky_bin] <= best_dist + sticky_hyst)
    {
        best_bin  = sticky_bin;
        best_dist = bin_range[sticky_bin];
    }

    sticky_bin = best_bin;
    distance_c = best_dist;
    angle_c    = static_cast<float>(best_bin);
}



//避障函数
void collision_avoidance(float target_x,float target_y)
{
    //---------- 障碍物相对机头的有符号角度，范围 (-180, 180] ----------
    const float a_wrap = (angle_c > 180.0f) ? (angle_c - 360.0f) : angle_c;
    const float abs_a  = fabs(a_wrap);

    //2. 根据最小距离判断：是否启用避障策略
    //   退出有两个条件：
    //     a) 距离超过 R_outside*1.2（迟滞，防止在边界上反复开关）
    //     b) 障碍物已经转到身后（偏离机头 > 110°）并且出了内圈
    //        —— 此时继续"避让"只会被径向斥力往回推，白白拖慢最后一段路
    if (flag_collision_avoidance.data)
    {
        const bool passed = (abs_a > 110.0f) && (distance_c > R_inside);
        flag_collision_avoidance.data = (!passed) && (distance_c < R_outside * 1.2f);
    }
    else
    {
        flag_collision_avoidance.data = (distance_c < R_outside);          //进入阈值
    }

    //绕行侧固定成常量，保证每次运行行为一致
    detour_side = flag_collision_avoidance.data ? kDetourSide : 0;

    //3. 计算追踪速度
    vel_track[0] = p_xy * (target_x - local_pos.pose.pose.position.x);
    vel_track[1] = p_xy * (target_y - local_pos.pose.pose.position.y);

    //速度限幅
    float vel_max = fmax(fabs(vel_track[0]), fabs(vel_track[1]));
    if (vel_max > vel_track_max && vel_max > 1e-6f)
    {
        vel_track[0] = vel_track[0] * vel_track_max / vel_max;
        vel_track[1] = vel_track[1] * vel_track_max / vel_max;
    }

    //★关键：衰减必须放在限幅之后★
    //放在限幅之前的话，远距离时 P 输出（p_xy * 误差）远大于 vel_track_max，
    //先乘衰减系数再被限幅截断，结果仍然是 vel_track_max，衰减完全不起作用。
    if (flag_collision_avoidance.data)
    {
        vel_track[0] *= kTrackDecayDuringAvoid;
        vel_track[1] *= kTrackDecayDuringAvoid;
    }

    vel_collision[0]= 0;
    vel_collision[1]= 0;

    //4. 避障策略
    if(flag_collision_avoidance.data == true)
    {
        distance_cx = distance_c * cos(angle_c * M_PI / 180.0f);
        distance_cy = distance_c * sin(angle_c * M_PI / 180.0f);

        float F_c = 0;

        //小幅度抑制移动速度（外圈：温和推开）
        if(distance_c > R_inside)
        {
            F_c = p_R * (R_outside - distance_c);
        }
        //大幅度抑制移动速度（内圈：强力顶开）
        else
        {
            F_c = p_R * (R_outside - R_inside) + p_r * (R_inside - distance_c);
        }

        //机体系下的方向单位向量
        const float ang = angle_c * M_PI / 180.0f;
        const float ux = -cos(ang);          // 径向：远离障碍物
        const float uy = -sin(ang);
        const float tx =  uy;                // 切向：径向顺时针转 90°（左手侧）
        const float ty = -ux;

        //距离为 0 时"障碍物在哪个方向"没有意义，跳过除法，避免 0/0 = nan
        if (distance_c > 0.01f)
        {
            vel_collision[0] = F_c * (ux + kTanWeight * detour_side * tx);
            vel_collision[1] = F_c * (uy + kTanWeight * detour_side * ty);
        }

        //恒定侧向偏置：打破"两根柱子对称 -> 最近点逐帧翻转"造成的来回抖动
        vel_collision[1] += detour_side * kSideBias;

        //避障速度限幅到设定最大值（等比例缩放，保持方向）
        float vel_max2 = fmax(fabs(vel_collision[0]), fabs(vel_collision[1]));
        if (vel_max2 > vel_collision_max && vel_max2 > 1e-6f)
        {
            for (int i = 0; i < 2; i++)
            {
                vel_collision[i] = vel_collision[i] * vel_collision_max / vel_max2;
            }
        }

        //限流打印，方便观察：距离 / 方位 / 绕行侧 / 斥力大小 / 避障速度
        ROS_INFO_THROTTLE(1.0, "[avoid] d=%.2f a=%.0f side=%d F=%.2f vc=(%.2f, %.2f)",
                          distance_c, angle_c, detour_side, F_c, vel_collision[0], vel_collision[1]);
    }

    //坐标系转换：机体系 -> 世界系（ENU）
    rotation_yaw(yaw, vel_collision, vel_collision_ENU);

    //---------- 目标方向单位向量（ENU）----------
    float gx = target_x - local_pos.pose.pose.position.x;
    float gy = target_y - local_pos.pose.pose.position.y;
    const float gn = sqrt(gx * gx + gy * gy);
    if (gn > 1e-3f) { gx /= gn; gy /= gn; }
    else            { gx = 1.0f; gy = 0.0f; }

    //---------- 限制斥力"拖后腿"的纵向分量 ----------
    // 障碍物在侧前方时，径向斥力会带有向后的分量，把前进速度压成负数，
    // 飞机会在障碍前"前进->被推回->再前进"来回震荡，永远绕不过去。
    // 外圈只保留 20% 的刹车量（主要靠横向分量转向），内圈才允许完整刹车。
    if (flag_collision_avoidance.data)
    {
        const float along = vel_collision_ENU[0] * gx + vel_collision_ENU[1] * gy;
        if (along < 0.0f)
        {
            const float brake_gain = (distance_c > R_inside) ? kBrakeGainOuter : 1.0f;
            vel_collision_ENU[0] -= (1.0f - brake_gain) * along * gx;
            vel_collision_ENU[1] -= (1.0f - brake_gain) * along * gy;
        }
    }

    vel_sp_ENU[0] = vel_track[0] + vel_collision_ENU[0];
    vel_sp_ENU[1] = vel_track[1] + vel_collision_ENU[1];

    //---------- 禁止倒车 ----------
    // 沿目标方向的合速度不低于 kMinForward：避障只改变方向，不允许真正后退。
    {
        const float v_along = vel_sp_ENU[0] * gx + vel_sp_ENU[1] * gy;
        if (v_along < kMinForward)
        {
            const float dv = kMinForward - v_along;
            vel_sp_ENU[0] += dv * gx;
            vel_sp_ENU[1] += dv * gy;
        }
    }

    //速度限幅（总和）。等比例缩放会保持方向，因此上面保证的"前进分量"符号不变。
    float vel_max3 = fmax(fabs(vel_sp_ENU[0]), fabs(vel_sp_ENU[1]));
    if (vel_max3 > vel_sp_max && vel_max3 > 1e-6f)
    {
        for (int i = 0; i < 2; i++)
        {
            vel_sp_ENU[i] = vel_sp_ENU[i] * vel_sp_max / vel_max3;
        }
    }

    ROS_INFO_THROTTLE(1.0, "[cmd] d=%.2f a=%.0f side=%d along=%.3f vsp=(%.2f, %.2f)",
                      distance_c, angle_c, detour_side,
                      vel_sp_ENU[0] * gx + vel_sp_ENU[1] * gy,
                      vel_sp_ENU[0], vel_sp_ENU[1]);

}

//接收处理三维点云（世界系 ENU）：
//   只保留与机体同高（"0 度平面"）这个水平切片里的点
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    //第一步：先把 360 个 bin 全部清空，表示"这些方向都没看到障碍物"
    for (int i = 0; i < BIN_NUM; i++)
    {
        bin_range[i] = NO_OBSTACLE;
    }

    //把 ROS 的点云消息转成 pcl 点云，方便一个点一个点地读
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    //这一帧点云是空的，直接认为"没有障碍物"
    if (cloud.points.empty())
    {
        cal_min_distance();
        return;
    }

    //机体当前位置（世界系 ENU）
    float px = local_pos.pose.pose.position.x;
    float py = local_pos.pose.pose.position.y;
    float pz = local_pos.pose.pose.position.z;

    //机体位置本身是 nan/inf 时，这一帧不处理
    if (!isfinite(px) || !isfinite(py) || !isfinite(pz))
    {
        cal_min_distance();
        return;
    }

    int count = static_cast<int>(cloud.points.size());

    for (int i = 0; i < count; i++)
    {
        float x = cloud.points[i].x;
        float y = cloud.points[i].y;
        float z = cloud.points[i].z;

        //无效点（nan / inf）跳过，否则后面的除法会算出 nan
        if (!isfinite(x) || !isfinite(y) || !isfinite(z)) continue;

        //只取"0 度平面"附近的点：和机体当前高度相差不超过 z_band
        if (fabs(z - pz) > z_band) continue;

        float dx = x - px;
        float dy = y - py;
        float r  = sqrt(dx * dx + dy * dy);     //水平距离 [m]

        //太近的点是自机噪声，太远的点不参与避障；
        //这个检查同时保证了 r > 0，后面算方向不会出现 0/0
        if (r < min_obstacle_range || r > max_obstacle_range) continue;

        //世界系方位角 - 机体偏航角 = 机体系角度（0 度 = 机头方向，逆时针为正）
        float bearing_world = atan2(dy, dx) * 180.0 / M_PI;     //世界系方位角 [度]
        float yaw_degree    = yaw * 180.0 / M_PI;               //机体偏航角 [度]
        float bearing       = bearing_world - yaw_degree;       //机体系角度 [度]

        //角度算出来不是正常数字就跳过，别拿去做下标
        if (!isfinite(bearing)) continue;

        //换算到 [0, 360) 度
        while (bearing < 0)    bearing += 360;
        while (bearing >= 360) bearing -= 360;

        int bin = static_cast<int>(bearing);

        //防止下标越界（正常算不会发生，保险起见）
        if (bin < 0)        bin = 0;
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;

        //同一个方向上取最近的那个点
        if (r < bin_range[bin])
        {
            bin_range[bin] = r;
        }
    }

    cal_min_distance();
}
