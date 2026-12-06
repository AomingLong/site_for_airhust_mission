#pragma once
// ============================================================================
//  栅格避障规划器  (ROS1 / Noetic)
//
//  分层结构：
//    ① 点云 -> 占据栅格    把"这一帧看到什么"变成"世界长什么样"，累积、不失忆
//    ② 距离场 + 膨胀       按机体尺寸把障碍加粗，过窄的缝自动消失
//    ③ A*                  绕开凹形障碍，避免人工势场法的局部极小
//    ④ 视线捷径 + 纯跟踪   输出速度，按前方净空与目标距离限速
//    ⑤ 看门狗              点云断流 / 贴脸时独立于规划器兜底
//
//  与地图无关的设计要点：
//    - 膨胀量只取决于飞行器尺寸（inflation_radius），不取决于障碍布局
//    - "能不能过"由膨胀后的自由空间决定，而不是距离阈值
//    - 地图是累积的：看过一次的障碍不会因为下一帧没扫到而消失
//    - 所有距离阈值都有物理含义，不依赖具体地图调参
// ============================================================================

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <queue>
#include <vector>

// ============================================================================
//  一、栅格常量
//    20 m x 20 m、0.1 m 分辨率。整个任务区（约 0~7 m）在这张图里绰绰有余。
//    分辨率决定"最窄能分辨多窄的缝"：0.1 m 足够，代价是 A* 要搜 4 万个格子。
// ============================================================================
#define G_W 200
#define G_H 200
#define G_N (G_W * G_H)

const float G_RES = 0.10f;    // [m/格]
float g_ox = -8.0f;           // 格 (0,0) 中心对应的世界坐标
float g_oy = -8.0f;

static unsigned char g_occ[G_N];   // 1 = 占据（累积，不清零）
static float         g_dist[G_N];  // 到最近占据格的距离 [m]
static bool          g_map_dirty = true;
static std::mutex    g_grid_mtx;

static double g_last_cloud_t = -1.0;   // 最近一帧点云的时间戳 [s]
static bool   g_have_cloud   = false;

// ============================================================================
//  二、可调参数（由 avoidance.cpp 从 yaml 读入，这里给安全默认值）
// ============================================================================
// —— 飞行器相关：这两个是唯一"跟着飞机走"的参数，换机型只改它们 ——
float inflation_radius  = 0.75f;   // 障碍膨胀半径 = 机体外接圆半径 + 刹车余量 [m]
float self_filter_radius = 0.50f;  // 自机点过滤半径（机臂半径）[m]

// —— 规划相关 ——
float comfort_dist   = 1.20f;      // A* 的"舒适净空"，越大越往中间走 [m]
float lookahead_dist = 0.60f;      // 纯跟踪前视距离 [m]
float replan_period  = 0.20f;      // 重规划周期 [s]
float goal_tolerance = 0.30f;      // 认为"到了"的半径 [m]

// —— 感知相关 ——
float z_below       = 0.90f;       // 高度带：低于 (当前高度 - z_below) 的点丢弃 [m]
float z_above       = 1.50f;       // 高于 (当前高度 + z_above) 的点丢弃 [m]
float max_obstacle_range = 8.0f;

// 坐标系偏移：world -> mavros（5 关起飞点在 world (-9.5,-4)，所以差 +9.5,+4）
float frame_offset_x = 9.5f;
float frame_offset_y = 4.0f;   // 超过这个水平距离的点不建图 [m]

// —— 速度 ——
float vel_sp_max = 0.55f;          // 最大水平速度 [m/s]
float blind_forward_speed = 0.35f; // 从未收到点云时沿 +x 盲飞速度 [m/s]

// —— 看门狗 ——
float watchdog_cloud_timeout = 0.60f;  // 点云超过这么久没更新就悬停 [s]
float watchdog_min_dist      = 0.45f;  // 真实距离小于这个值就后退 [m]

// ============================================================================
//  三、调试量（printf 用）
// ============================================================================
float distance_c  = 100.0f;    // 到最近障碍的水平距离 [m]
float angle_c     = 0.0f;      // 最近障碍的机体系方位 [度]
int   points_used = 0;         // 本帧实际入图的点数
int   path_cells  = 0;         // 当前路径的格子数

float vel_sp_ENU[2] = {0.0f, 0.0f};   // 输出的世界系水平速度 [m/s]

// ============================================================================
//  四、坐标换算
// ============================================================================
inline int   gidx(int cx, int cy)            { return cy * G_W + cx; }
inline bool  gvalid(int cx, int cy)          { return cx >= 0 && cx < G_W && cy >= 0 && cy < G_H; }
inline int   toCX(float x)                   { return (int)floorf((x - g_ox) / G_RES); }
inline int   toCY(float y)                   { return (int)floorf((y - g_oy) / G_RES); }
inline float toWX(int cx)                    { return g_ox + (cx + 0.5f) * G_RES; }
inline float toWY(int cy)                    { return g_oy + (cy + 0.5f) * G_RES; }

// ============================================================================
//  五、① 点云 -> 占据栅格
//
//  关键点：
//   - 累积而不是覆盖：一帧没扫到，不代表障碍消失了。
//   - 自机点必须滤掉：仿真雷达的射线从机体中心 0.1 m 处开始打，会打到自己的机臂，
//     留下一圈随飞机移动的"幽灵障碍"。用 self_filter_radius 把它们挡掉。
//   - 高度带用"相对当前高度"而不是绝对高度，换飞行高度也不用改参数。
// ============================================================================
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    // 5关：点云是 Gazebo 世界系，odom 是 mavros 系，平移 (9.5, 4)
    for (auto &p : cloud.points) { p.x += frame_offset_x; p.y += frame_offset_y; }

    const float px = local_pos.pose.pose.position.x;
    const float py = local_pos.pose.pose.position.y;
    const float pz = local_pos.pose.pose.position.z;

    // 起飞前 z 还在 0 附近，此时用标称高度当参考，避免把地面当成障碍
    const float zref = (pz > 1.0f) ? pz : 1.4f;
    const float z_lo = zref - z_below;
    const float z_hi = zref + z_above;

    const float self_r2 = self_filter_radius * self_filter_radius;
    const float max_r2  = max_obstacle_range * max_obstacle_range;

    int used = 0;
    {
        std::lock_guard<std::mutex> lk(g_grid_mtx);

        const int n = static_cast<int>(cloud.points.size());
        for (int i = 0; i < n; i++)
        {
            const float x = cloud.points[i].x;
            const float y = cloud.points[i].y;
            const float z = cloud.points[i].z;
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

            // 高度带
            if (z < z_lo || z > z_hi) continue;

            // 自机点 + 过远点
            const float dx = x - px, dy = y - py;
            const float r2 = dx * dx + dy * dy;
            if (r2 < self_r2) continue;
            if (r2 > max_r2)  continue;

            const int cx = toCX(x), cy = toCY(y);
            if (!gvalid(cx, cy)) continue;

            const int i_cell = gidx(cx, cy);
            if (!g_occ[i_cell])
            {
                g_occ[i_cell] = 1;
                g_map_dirty   = true;
            }
            used++;
        }

        g_last_cloud_t = ros::Time::now().toSec();
        g_have_cloud   = true;
    }
    points_used = used;
}

// ============================================================================
//  六、② 距离场（两遍 chamfer 变换，近似欧氏距离）
//
//  输入：g_occ（0/1）
//  输出：g_dist[i] = 该格到最近占据格的近似距离 [m]
//
//  这一步是"膨胀"的基础：只要 g_dist >= inflation_radius 就是可通行，
//  等价于把障碍物按 inflation_radius 加粗。窄缝会被自动封死，不需要额外判断。
// ============================================================================
void build_distance_field()
{
    const float BIG = 1e6f;
    const float D1 = G_RES;
    const float D2 = 1.41421356f * G_RES;

    for (int i = 0; i < G_N; i++) g_dist[i] = g_occ[i] ? 0.0f : BIG;

    // 前向
    for (int y = 0; y < G_H; y++)
    {
        for (int x = 0; x < G_W; x++)
        {
            const int i = gidx(x, y);
            float d = g_dist[i];
            if (d <= 0.0f) continue;
            if (x > 0)                d = std::fmin(d, g_dist[i - 1] + D1);
            if (y > 0)                d = std::fmin(d, g_dist[i - G_W] + D1);
            if (x > 0 && y > 0)       d = std::fmin(d, g_dist[i - G_W - 1] + D2);
            if (x < G_W - 1 && y > 0) d = std::fmin(d, g_dist[i - G_W + 1] + D2);
            g_dist[i] = d;
        }
    }
    // 后向
    for (int y = G_H - 1; y >= 0; y--)
    {
        for (int x = G_W - 1; x >= 0; x--)
        {
            const int i = gidx(x, y);
            float d = g_dist[i];
            if (d <= 0.0f) continue;
            if (x < G_W - 1) d = std::fmin(d, g_dist[i + 1] + D1);
            if (y < G_H - 1) d = std::fmin(d, g_dist[i + G_W] + D1);
            if (x < G_W - 1 && y < G_H - 1) d = std::fmin(d, g_dist[i + G_W + 1] + D2);
            if (x > 0 && y < G_H - 1)       d = std::fmin(d, g_dist[i + G_W - 1] + D2);
            g_dist[i] = d;
        }
    }
}

// 该格是否可通行（膨胀后的自由空间）
inline bool cell_free(int cx, int cy)
{
    return gvalid(cx, cy) && (g_dist[gidx(cx, cy)] >= inflation_radius);
}

// 从 (cx,cy) 向外螺旋找最近的可行格；自身陷进膨胀区时用
bool nearest_free(int& cx, int& cy, int max_r = 40)
{
    if (cell_free(cx, cy)) return true;
    for (int r = 1; r <= max_r; r++)
    {
        for (int dy = -r; dy <= r; dy++)
        {
            for (int dx = -r; dx <= r; dx++)
            {
                if (std::abs(dx) != r && std::abs(dy) != r) continue;
                if (cell_free(cx + dx, cy + dy))
                {
                    cx += dx;
                    cy += dy;
                    return true;
                }
            }
        }
    }
    return false;
}

// ============================================================================
//  七、③ A*
// ============================================================================
struct QNode
{
    float f;
    int   i;
    bool operator<(const QNode& o) const { return f > o.f; }   // 小根堆
};

std::vector<int> g_path;             // 平滑后的路径（栅格索引，从起点到目标）
double           g_path_stamp = -1.0;
int              g_path_goal  = -1;  // 规划时使用的终点格

// Bresenham 直线是否全程可通行（用于视线捷径）
bool line_free(int x0, int y0, int x1, int y1)
{
    int dx = std::abs(x1 - x0), dy = std::abs(y1 - y0);
    const int sx = (x0 < x1) ? 1 : -1;
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    int x = x0, y = y0;
    for (int guard = 0; guard < 4000; guard++)
    {
        if (!cell_free(x, y)) return false;
        if (x == x1 && y == y1) return true;
        const int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 <  dy) { err += dx; y += sy; }
    }
    return false;
}

bool plan_path(float sx_w, float sy_w, float gx_w, float gy_w)
{
    int scx = toCX(sx_w), scy = toCY(sy_w);
    int gcx = toCX(gx_w), gcy = toCY(gy_w);

    if (!nearest_free(scx, scy)) return false;
    if (!nearest_free(gcx, gcy)) return false;

    static std::vector<float> gsc;
    static std::vector<int>   came;
    static std::vector<char>  closed;
    if ((int)gsc.size() != G_N)
    {
        gsc.assign(G_N, 0.0f);
        came.assign(G_N, -1);
        closed.assign(G_N, 0);
    }
    const float INF = 1e9f;
    std::fill(gsc.begin(), gsc.end(), INF);
    std::fill(came.begin(), came.end(), -1);
    std::fill(closed.begin(), closed.end(), 0);

    // 八方向 octile 距离
    auto heuristic = [gcx, gcy](int cx, int cy)
    {
        const int dx = std::abs(cx - gcx), dy = std::abs(cy - gcy);
        const int lo = (dx < dy) ? dx : dy;
        const int hi = (dx < dy) ? dy : dx;
        return lo * 1.41421f + (hi - lo);
    };

    const int start = gidx(scx, scy);
    const int goal  = gidx(gcx, gcy);
    if (start == goal)
    {
        g_path.assign(1, start);
        g_path_stamp = ros::Time::now().toSec();
        g_path_goal  = goal;
        return true;
    }

    std::priority_queue<QNode> open;
    gsc[start] = 0.0f;
    open.push(QNode{heuristic(scx, scy), start});

    static const int NBR[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    bool found = false;

    while (!open.empty())
    {
        const QNode cur = open.top();
        open.pop();
        if (closed[cur.i]) continue;
        closed[cur.i] = 1;
        if (cur.i == goal) { found = true; break; }

        const int cx = cur.i % G_W;
        const int cy = cur.i / G_W;

        for (int k = 0; k < 8; k++)
        {
            const int nx = cx + NBR[k][0];
            const int ny = cy + NBR[k][1];
            if (!cell_free(nx, ny)) continue;

            // 不许贴角穿过（两个相邻正交格都必须可走）
            const bool diagonal = (NBR[k][0] != 0 && NBR[k][1] != 0);
            if (diagonal && (!cell_free(cx + NBR[k][0], cy) || !cell_free(cx, cy + NBR[k][1])))
                continue;

            const float step = diagonal ? 1.41421f : 1.0f;
            const int   ni   = gidx(nx, ny);

            // 离障碍越近代价越高：路径自然会走中间，而不是贴着膨胀边界蹭过去
            const float clear   = g_dist[ni];
            const float penalty = 2.0f * std::fmax(0.0f, (comfort_dist - clear) / comfort_dist);
            const float ng      = gsc[cur.i] + step * (1.0f + penalty);

            if (ng < gsc[ni])
            {
                gsc[ni]  = ng;
                came[ni] = cur.i;
                open.push(QNode{ng + heuristic(nx, ny), ni});
            }
        }
    }
    if (!found) return false;

    // 回溯
    std::vector<int> raw;
    raw.reserve(512);
    int cur = goal;
    while (cur != -1 && raw.size() < (size_t)G_N)
    {
        raw.push_back(cur);
        if (cur == start) break;
        cur = came[cur];
    }
    if (raw.empty() || raw.back() != start) return false;
    std::reverse(raw.begin(), raw.end());

    // 视线捷径：能直线走就不走格子
    g_path.clear();
    size_t i = 0;
    while (i < raw.size())
    {
        size_t j = raw.size() - 1;
        for (; j > i + 1; j--)
        {
            if (line_free(raw[i] % G_W, raw[i] / G_W, raw[j] % G_W, raw[j] / G_W)) break;
        }
        g_path.push_back(raw[i]);
        if (j <= i) break;
        i = j;
    }
    if (!g_path.empty() && g_path.back() != raw.back()) g_path.push_back(raw.back());

    g_path_stamp = ros::Time::now().toSec();
    g_path_goal  = goal;
    return true;
}

// ============================================================================
//  八、⑤ 看门狗（独立于规划器，任何时候都先判断）
// ============================================================================
bool watchdog(const float px, const float py)
{
    const double now = ros::Time::now().toSec();
    if (!g_have_cloud || (now - g_last_cloud_t) > watchdog_cloud_timeout)
    {
        if (!g_have_cloud)
        {
            // Livox 插件没加载时点云从一开始就断。原地悬停只会等 60s 超时，
            // 然后把飞机留在起飞区交给下个阶段，反而更容易撞起飞区的墙。
            // 沿任务区中心线 y=0 低速前进是这里最稳的兜底。
            vel_sp_ENU[0] = blind_forward_speed;
            vel_sp_ENU[1] = 0.0f;
            ROS_WARN_THROTTLE(1.0, "[WATCHDOG] 从未收到点云 -> 沿 +x 盲飞 %.2f m/s",
                              blind_forward_speed);
        }
        else
        {
            vel_sp_ENU[0] = 0.0f;
            vel_sp_ENU[1] = 0.0f;
            ROS_WARN_THROTTLE(1.0, "[WATCHDOG] 点云超时 %.2fs -> 悬停",
                              now - g_last_cloud_t);
        }
        return true;
    }
    if (distance_c < watchdog_min_dist)
    {
        const float a = (angle_c + yaw * 180.0f / (float)M_PI) * (float)M_PI / 180.0f;
        vel_sp_ENU[0] = -0.30f * cosf(a);
        vel_sp_ENU[1] = -0.30f * sinf(a);
        ROS_WARN_THROTTLE(1.0, "[WATCHDOG] 贴脸 %.2fm -> 后退", distance_c);
        return true;
    }
    (void)px; (void)py;
    return false;
}

// ============================================================================
//  九、④ 主入口：规划 + 跟踪
// ============================================================================
void avoidance_plan(float target_x, float target_y)
{
    const float px = local_pos.pose.pose.position.x;
    const float py = local_pos.pose.pose.position.y;

    std::lock_guard<std::mutex> lk(g_grid_mtx);

    if (g_map_dirty)
    {
        build_distance_field();
        g_map_dirty = false;
    }

    // ---- 调试量：最近的占据格 ----
    {
        const int cx = toCX(px), cy = toCY(py);
        const int R = 30;   // 只看 ±3 m
        distance_c = 100.0f;
        for (int dy = -R; dy <= R; dy++)
        {
            for (int dx = -R; dx <= R; dx++)
            {
                const int x = cx + dx, y = cy + dy;
                if (!gvalid(x, y) || !g_occ[gidx(x, y)]) continue;
                const float ddx = toWX(x) - px, ddy = toWY(y) - py;
                const float d   = sqrtf(ddx * ddx + ddy * ddy);
                if (d < distance_c)
                {
                    distance_c = d;
                    const float bearing_world = atan2f(ddy, ddx) * 180.0f / (float)M_PI;
                    angle_c = bearing_world - yaw * 180.0f / (float)M_PI;
                }
            }
        }
        if (distance_c > 99.0f) angle_c = 0.0f;
        if (angle_c < 0)      angle_c += 360.0f;
        if (angle_c >= 360.0f) angle_c -= 360.0f;
    }

    if (watchdog(px, py)) { path_cells = 0; return; }

    // ---- 什么时候重规划 ----
    const double now = ros::Time::now().toSec();
    bool need = g_path.empty() || (now - g_path_stamp) > replan_period;

    // 走偏了也要重规划：当前所在格离路径起点太远
    if (!need && !g_path.empty())
    {
        const int cur = gidx(toCX(px), toCY(py));
        if (gvalid(cur % G_W, cur / G_W))
        {
            float best = 1e9f;
            for (size_t k = 0; k < g_path.size() && k < 12; k++)
            {
                const float wx = toWX(g_path[k] % G_W), wy = toWY(g_path[k] / G_W);
                const float d  = sqrtf((wx - px) * (wx - px) + (wy - py) * (wy - py));
                if (d < best) best = d;
            }
            if (best > 1.0f) need = true;
        }
    }

    if (need)
    {
        if (!plan_path(px, py, target_x, target_y))
        {
            vel_sp_ENU[0] = 0.0f;
            vel_sp_ENU[1] = 0.0f;
            path_cells = 0;
            ROS_WARN_THROTTLE(1.0, "[PLAN] A* 无解 -> 悬停");
            return;
        }
    }
    path_cells = (int)g_path.size();
    if (g_path.empty()) { vel_sp_ENU[0] = vel_sp_ENU[1] = 0.0f; return; }

    // ---- 纯跟踪：从离自己最近的路径点往后找前视点 ----
    size_t nearest_k = 0;
    {
        float best = 1e9f;
        for (size_t k = 0; k < g_path.size(); k++)
        {
            const float wx = toWX(g_path[k] % G_W), wy = toWY(g_path[k] / G_W);
            const float d  = sqrtf((wx - px) * (wx - px) + (wy - py) * (wy - py));
            if (d < best) { best = d; nearest_k = k; }
        }
    }
    float tx = toWX(g_path.back() % G_W);
    float ty = toWY(g_path.back() / G_W);
    for (size_t k = nearest_k; k < g_path.size(); k++)
    {
        const float wx = toWX(g_path[k] % G_W), wy = toWY(g_path[k] / G_W);
        const float d  = sqrtf((wx - px) * (wx - px) + (wy - py) * (wy - py));
        if (d >= lookahead_dist) { tx = wx; ty = wy; break; }
    }

    float vx = tx - px, vy = ty - py;
    const float norm = sqrtf(vx * vx + vy * vy);
    if (norm < 1e-3f) { vel_sp_ENU[0] = vel_sp_ENU[1] = 0.0f; return; }
    vx /= norm;
    vy /= norm;

    // ---- 限速：看前视点方向的净空 + 离目标距离 ----
    const int lcx = toCX(px + vx * 0.8f), lcy = toCY(py + vy * 0.8f);
    float ahead = cell_free(lcx, lcy) ? g_dist[gidx(lcx, lcy)] : 0.0f;
    const float cap = comfort_dist * 1.5f;
    if (ahead > cap) ahead = cap;

    float ratio = (ahead - 0.15f) / 0.45f;   // 多出 1 m 净空就全速
    ratio = std::fmax(0.35f, std::fmin(1.0f, ratio));

    const float dgoal = sqrtf((target_x - px) * (target_x - px) + (target_y - py) * (target_y - py));
    if (dgoal < 1.0f) ratio = std::fmin(ratio, std::fmax(0.30f, dgoal));

    const float speed = vel_sp_max * ratio;
    vel_sp_ENU[0] = speed * vx;
    vel_sp_ENU[1] = speed * vy;
}
