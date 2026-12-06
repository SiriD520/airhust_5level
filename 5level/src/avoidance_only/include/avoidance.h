#pragma once

#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>

#include <gazebo_msgs/ModelStates.h>  
float detour_x = 0.0f, detour_y = 0.0f;
float detour_reach_radius = 0.5f;
bool  g_detour_done = false;  //jia
 //全局变量
//--------------------------------------------雷达（三维点云）--------------------------------------------------
#define BIN_NUM      360                                       //水平方向 1[度] 一个 bin
#define NO_OBSTACLE  100.0f                                    //该方向无有效点时的哨兵距离 [m]

float bin_range[BIN_NUM];                                       //每个 bin 内最近障碍物的水平距离 [m]
int   bin_valid = 0;                                            //本帧有数据的 bin 个数（调试用）

int range_min=0;                                                  //参与搜索的最小 bin [度]
int range_max=359;                                                  //参与搜索的最大 bin [度]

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

//--------------------------------------------输出--------------------------------------------------
std_msgs::Bool flag_collision_avoidance;                       //是否进入避障模式标志位
float vel_sp_ENU[2];                                            //ENU下的总速度
float vel_sp_max;                                               //总速度限幅

gazebo_msgs::ModelStates g_models;
void modelCb(const gazebo_msgs::ModelStates::ConstPtr& msg) { g_models = *msg; } //jia

void rotation_yaw(float yaw_angle, float input[2], float output[2])
{   
    float c = cos(yaw_angle);
    float s = sin(yaw_angle);
    output[0] = input[0] * c - input[1] * s;
    output[1] = input[0] * s + input[1] * c;  
}

//在 360 个 bin 里找最近的障碍物：distance_c 为水平距离[m]，angle_c 为机体系角度[度]，0 度 = 机头方向
void cal_min_distance()
{
    distance_c = NO_OBSTACLE;
    angle_c    = 0;
    bin_valid  = 0;

    for (int i = range_min; i <= range_max; i++)
    {
        if (i < 0 || i >= BIN_NUM) continue;            //参数写错了就跳过
        if (bin_range[i] >= NO_OBSTACLE) continue;      //这个方向本帧没有点
        bin_valid++;
        if (bin_range[i] < distance_c)
        {
            distance_c = bin_range[i];
            angle_c    = i;
        }
    }
}



//避障函数
void collision_avoidance(float target_x,float target_y)
{
    //2. 根据最小距离判断：是否启用避障策略
    if (distance_c >= R_outside )
    {
        flag_collision_avoidance.data = false;
    }
    else
    {
        flag_collision_avoidance.data = true;
    }

    //3. 计算追踪速度
        // ---- 航点：先到绕行点，再到目标点 ----
    float tx = target_x;
    float ty = target_y;

    if (!g_detour_done)
    {
        const float ddx = detour_x - local_pos.pose.pose.position.x;
        const float ddy = detour_y - local_pos.pose.pose.position.y;
        tx = detour_x;
        ty = detour_y;

        if (std::sqrt(ddx*ddx + ddy*ddy) < detour_reach_radius)
        {
            g_detour_done = true;
            ROS_INFO("detour reached -> heading to target");
        }
    }

    vel_track[0] = p_xy * (tx - local_pos.pose.pose.position.x);
    vel_track[1] = p_xy * (ty - local_pos.pose.pose.position.y);

    //速度限幅
    float vel_max = (fabs(vel_track[0])>=fabs(vel_track[1]))?fabs(vel_track[0]):fabs(vel_track[1]);
    if (vel_max > vel_track_max){
        for (int i = 0; i < 2; i++)
        {
            vel_track[i] = vel_track[i] * vel_track_max / vel_max;
        }
    }

    vel_collision[0]= 0;
    vel_collision[1]= 0;

    //4. 避障策略
    if(flag_collision_avoidance.data == true)
    {
        distance_cx = distance_c * cos(angle_c/180*3.1415926);
        distance_cy = distance_c * sin(angle_c/180*3.1415926);

        float F_c = 0;

        if (distance_c>R_inside && distance_c<R_outside){
        F_c =p_R*(R_outside-distance_c);
        if (F_c < 0.2f) {
        F_c = 0.2f; }
        
        }//小幅度抑制移动速度
        

        else if (distance_c<R_inside){
        F_c =p_r*(R_inside-distance_c)+p_R*(R_outside-R_inside);
        
        }//大幅度抑制移动速度
        

        //距离为 0 时"障碍物在哪个方向"没有意义，跳过除法，避免 0/0 = nan
        if (distance_c > 0.01f)
        {
            vel_collision[0] = vel_collision[0] - 0.9f*F_c * distance_cx / distance_c;
            vel_collision[1] = vel_collision[1] - 2.0f*F_c * distance_cy / distance_c;
        }
        float v_mag =sqrt(vel_collision[0]*vel_collision[0]+vel_collision[1]*vel_collision[1]);
        if(v_mag>vel_collision_max){
        vel_collision[0] = vel_collision[0]*vel_collision_max / v_mag;
        vel_collision[1] = vel_collision[1]*vel_collision_max / v_mag;}//避障速度限幅到设定最大值（需要等比例修改）
        

    }

    float vel_collision_ENU[2];
    const float use_yaw = std::isfinite(yaw) ? yaw : 0.0f;
    rotation_yaw(use_yaw, vel_collision, vel_collision_ENU);//坐标系转换
    

    vel_sp_ENU[0] = vel_track[0] + vel_collision_ENU[0];
    float raw_sp_y = vel_track[1] + vel_collision_ENU[1];
    static float last_sp_y = 0.0f;

    vel_sp_ENU[1] = 0.8f * last_sp_y + 0.2f * raw_sp_y;
    last_sp_y = vel_sp_ENU[1];


    float v_ENU =sqrt(vel_sp_ENU[0]*vel_sp_ENU[0]+vel_sp_ENU[1]*vel_sp_ENU[1]);
    if(v_ENU>vel_sp_max){
    vel_sp_ENU[0] = vel_sp_ENU[0]*vel_sp_max/v_ENU;
    vel_sp_ENU[1] = vel_sp_ENU[1]*vel_sp_max/v_ENU;
    
    }
        // —— 贴脸保护：机体系判断，世界系执行 ——
    if (flag_collision_avoidance.data && distance_c < 0.15f)
    {
        float a = angle_c;
        if (a > 180.0f) a = 360.0f - a;

        if (a < 35.0f)
        {
            vel_sp_ENU[0] = -0.12f * std::cos(yaw);
            vel_sp_ENU[1] = -0.12f * std::sin(yaw);
        }
        else
        {
            float dodge = 0.20f;
            if (angle_c <= 180.0f)
            {
                vel_sp_ENU[0] +=  dodge * std::sin(yaw);
                vel_sp_ENU[1] += -dodge * std::cos(yaw);
            }
            else
            {
                vel_sp_ENU[0] += -dodge * std::sin(yaw);
                vel_sp_ENU[1] +=  dodge * std::cos(yaw);
            }
        }
    }
}//速度限幅
    



//接收处理三维点云（世界系 ENU）：
//   只保留与机体同高（"0 度平面"）这个水平切片里的点
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    distance_c = NO_OBSTACLE;  angle_c = 0.0f;
    distance_cx = distance_cy = 0.0f;  bin_valid = 0;
    for (int i = 0; i < BIN_NUM; i++) bin_range[i] = NO_OBSTACLE;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) return;

    int idx = -1;
for (size_t i = 0; i < g_models.name.size(); i++)
    if (g_models.name[i] == "iris") { idx = (int)i; break; }
if (idx < 0) return;

const auto& gp = g_models.pose[idx].position;
const auto& gq = g_models.pose[idx].orientation;
const float px = gp.x;
const float py = gp.y;
const float pz = gp.z;
const float yaw_deg = std::atan2(2.0f * (gq.w * gq.z + gq.x * gq.y),
                                 1.0f - 2.0f * (gq.y * gq.y + gq.z * gq.z)) * 180.0f / M_PI;  //jia

    float best_r = NO_OBSTACLE, best_b = 0.0f;
    int passed = 0;

    for (const auto& p : cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (p.z < 0.2f || p.z > 1.5f) continue; 

        const float dx = p.x - px;
        const float dy = p.y - py;
        const float r  = std::sqrt(dx*dx + dy*dy);
        if (r < min_obstacle_range || r > max_obstacle_range) continue;
        passed++;

        float b = std::atan2(dy, dx) * 180.0f / M_PI - yaw_deg;
        while (b <    0.0f) b += 360.0f;
        while (b >= 360.0f) b -= 360.0f;

        int bin = static_cast<int>(b);
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;
        if (r < bin_range[bin]) bin_range[bin] = r;
        if (r < best_r) { best_r = r; best_b = b; }
    }

    for (int i = 0; i < BIN_NUM; i++)
        if (bin_range[i] < NO_OBSTACLE) bin_valid++;

    
    if (best_r < NO_OBSTACLE) {
        distance_c = best_r;
        angle_c    = best_b;
        const float rad = best_b * M_PI / 180.0f;
        distance_cx = distance_c * std::cos(rad);
        distance_cy = distance_c * std::sin(rad);
    }

    // —— 近场兜底：雷达看不到 0.8 m 内的柱子，用 Gazebo 真值补 ——
    for (size_t i = 0; i < g_models.name.size(); i++)
    {
        const std::string& nm = g_models.name[i];
bool isPost = (nm.compare(0, 6, "pillar") == 0) ||
              (nm.compare(0, 4, "door")   == 0);
if (!isPost) continue;

        const auto& pp = g_models.pose[i].position;
        float bdx = pp.x - px;
        float bdy = pp.y - py;
        float br  = std::sqrt(bdx*bdx + bdy*bdy) - 0.35f;
        if (br < 0.05f) br = 0.05f;
        if (br >= distance_c) continue;

        float bb = std::atan2(bdy, bdx) * 180.0f / M_PI - yaw_deg;
        while (bb <    0.0f) bb += 360.0f;
        while (bb >= 360.0f) bb -= 360.0f;

        distance_c  = br;
        angle_c     = bb;
        distance_cx = distance_c * std::cos(bb * M_PI / 180.0f);
        distance_cy = distance_c * std::sin(bb * M_PI / 180.0f);
    }
        // —— 围墙兜底：4 面墙按线段算距离 ——
    {
        const float WALL[4][4] = {
            { -10.05f,   0.05f,   7.05f,   0.05f },
            { -10.05f,  -8.05f,   7.05f,  -8.05f },
            { -10.05f,   0.05f, -10.05f,  -8.05f },
            {   7.05f,   0.05f,   7.05f,  -8.05f },
        };

        for (int k = 0; k < 4; k++)
        {
            const float ax = WALL[k][0], ay = WALL[k][1];
            const float bx = WALL[k][2], by = WALL[k][3];

            const float vx = bx - ax, vy = by - ay;
            const float wx = px - ax,   wy = py - ay;
            const float L2 = vx*vx + vy*vy;

            float t = (L2 > 1e-6f) ? (wx*vx + wy*vy) / L2 : 0.0f;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;

            const float cxw = ax + t*vx;
            const float cyw = ay + t*vy;

            float d = std::sqrt((px-cxw)*(px-cxw) + (py-cyw)*(py-cyw)) - 0.35f;
            if (d < 0.05f) d = 0.05f;
            if (d >= distance_c) continue;

            float bb = std::atan2(cyw - py, cxw - px) * 180.0f / M_PI - yaw_deg;
            while (bb <    0.0f) bb += 360.0f;
            while (bb >= 360.0f) bb -= 360.0f;

            distance_c  = d;
            angle_c     = bb;
            distance_cx = distance_c * std::cos(bb * M_PI / 180.0f);
            distance_cy = distance_c * std::sin(bb * M_PI / 180.0f);
        }
    }
    ROS_INFO_THROTTLE(1.0, "[cloud] n=%zu passed=%d dist=%.2f ang=%.0f pz=%.2f",
                      cloud->size(), passed, distance_c, angle_c, pz);
}
