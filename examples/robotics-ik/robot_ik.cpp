// Real-Time 6-DOF Jacobian Damped-Least-Squares IK + Obstacle Avoidance + 3D LiDAR Scanner (C++23)
// Compiled DIRECTLY to a standalone zero-dependency .so by `ftlc-plugins -shared`!
// Runs 1,000 Hz control loops 100% OFF the .NET GC heap with zero allocations.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

__import("RobotModels.cs");

struct [[dotnet::interop]] [[dotnet::namespace("RoboticsIk.Interop")]] [[dotnet::library("robotik")]] RobotMeta {
    std::int32_t dof;
    float reach_m;
};

namespace {

struct V3 {
    float x, y, z;
};
inline V3 v3(float x, float y, float z) { return {x, y, z}; }
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float len(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 norm(V3 a) {
    float l = len(a);
    return l > 1e-9f ? a * (1.0f / l) : v3(0.0f, 1.0f, 0.0f);
}
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

struct Mat3 {
    float m[3][3];
};

inline Mat3 mat3_id() { return {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }

inline Mat3 rot_x(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
}
inline Mat3 rot_y(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}
inline Mat3 rot_z(float a) {
    float c = std::cos(a), s = std::sin(a);
    return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}
inline Mat3 mul(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
inline V3 mulv(const Mat3& a, V3 v) {
    return {
        a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
        a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
        a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z,
    };
}

// 6-DOF industrial robot geometry (meters): Base -> Shoulder -> Elbow -> Forearm -> Wrist -> Tool Tip
constexpr float kBaseH = 0.55f;
constexpr float kL1 = 1.15f;
constexpr float kL2 = 0.98f;
constexpr float kL3 = 0.48f;
constexpr float kTool = 0.28f;

struct FkPose {
    V3 joints[7];   // 0=base floor, 1=shoulder, 2=elbow, 3=forearm, 4=wrist, 5=flange, 6=tool tip
    V3 axes[6];     // world rotation axis of each of the 6 revolute joints
    V3 tip_x, tip_y, tip_z;
};

inline FkPose compute_fk(const float q[6]) {
    FkPose fk{};
    Mat3 R = mat3_id();
    V3 p = v3(0.0f, 0.0f, 0.0f);
    fk.joints[0] = p;

    // J0: Base yaw around Y
    p = p + v3(0.0f, kBaseH, 0.0f);
    fk.joints[1] = p;
    fk.axes[0] = v3(0.0f, 1.0f, 0.0f);
    R = mul(R, rot_y(q[0]));

    // J1: Shoulder pitch around local Z
    fk.axes[1] = mulv(R, v3(0.0f, 0.0f, 1.0f));
    R = mul(R, rot_z(q[1]));
    p = p + mulv(R, v3(0.0f, kL1, 0.0f));
    fk.joints[2] = p;

    // J2: Elbow pitch around local Z
    fk.axes[2] = mulv(R, v3(0.0f, 0.0f, 1.0f));
    R = mul(R, rot_z(q[2]));
    p = p + mulv(R, v3(kL2 * 0.5f, 0.0f, 0.0f));
    fk.joints[3] = p;

    // J3: Forearm roll around local X
    fk.axes[3] = mulv(R, v3(1.0f, 0.0f, 0.0f));
    R = mul(R, rot_x(q[3]));
    p = p + mulv(R, v3(kL2 * 0.5f, 0.0f, 0.0f));
    fk.joints[4] = p;

    // J4: Wrist pitch around local Z
    fk.axes[4] = mulv(R, v3(0.0f, 0.0f, 1.0f));
    R = mul(R, rot_z(q[4]));
    p = p + mulv(R, v3(kL3, 0.0f, 0.0f));
    fk.joints[5] = p;

    // J5: Tool roll around local X
    fk.axes[5] = mulv(R, v3(1.0f, 0.0f, 0.0f));
    R = mul(R, rot_x(q[5]));
    p = p + mulv(R, v3(kTool, 0.0f, 0.0f));
    fk.joints[6] = p;

    fk.tip_x = mulv(R, v3(1.0f, 0.0f, 0.0f));
    fk.tip_y = mulv(R, v3(0.0f, 1.0f, 0.0f));
    fk.tip_z = mulv(R, v3(0.0f, 0.0f, 1.0f));
    return fk;
}

// Solve 3x3 symmetric positive-definite linear system A*x = b (for Damped Least-Squares J*J^T + lam^2*I)
inline V3 solve3x3(const float A[3][3], V3 b) {
    float a00 = A[0][0], a01 = A[0][1], a02 = A[0][2];
    float a10 = A[1][0], a11 = A[1][1], a12 = A[1][2];
    float a20 = A[2][0], a21 = A[2][1], a22 = A[2][2];
    float det = a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) + a02 * (a10 * a21 - a11 * a20);
    if (std::fabs(det) < 1e-10f) return v3(0.0f, 0.0f, 0.0f);
    float inv = 1.0f / det;
    float x0 = (b.x * (a11 * a22 - a12 * a21) - a01 * (b.y * a22 - a12 * b.z) + a02 * (b.y * a21 - a11 * b.z)) * inv;
    float x1 = (a00 * (b.y * a22 - a12 * b.z) - b.x * (a10 * a22 - a12 * a20) + a02 * (a10 * b.z - b.y * a20)) * inv;
    float x2 = (a00 * (a11 * b.z - b.y * a21) - a01 * (a10 * b.z - b.y * a20) + b.x * (a10 * a21 - a11 * a20)) * inv;
    return v3(x0, x1, x2);
}

// Closest point on segment [a, b] to point c
inline V3 closest_on_seg(V3 a, V3 b, V3 c, float& t_out) {
    V3 ab = b - a;
    float d2 = dot(ab, ab);
    t_out = d2 > 1e-8f ? clampf(dot(c - a, ab) / d2, 0.0f, 1.0f) : 0.0f;
    return a + ab * t_out;
}

}

// Stateful Off-Heap C++23 6-DOF Robot Controller -> C# `public sealed class RobotController : IDisposable`
class [[dotnet::handle]] RobotController {
    float q_[6] = {0.25f, -0.35f, -0.85f, 0.0f, 0.45f, 0.0f};
    std::vector<Obstacle> obstacles_;
    float scan_angle_ = 0.0f;

public:
    RobotController() {
        // Default industrial workcell obstacles
        obstacles_.push_back({1.05f, 1.25f, 0.35f, 0.32f});
        obstacles_.push_back({-0.75f, 1.05f, 0.95f, 0.28f});
        obstacles_.push_back({0.55f, 0.65f, -0.95f, 0.30f});
    }

    void reset_pose() {
        q_[0] = 0.25f; q_[1] = -0.35f; q_[2] = -0.85f;
        q_[3] = 0.0f;  q_[4] = 0.45f;  q_[5] = 0.0f;
    }

    JointState get_joints() const { return {q_[0], q_[1], q_[2], q_[3], q_[4], q_[5]}; }

    void set_joints(const JointState* js) {
        q_[0] = js->Q0; q_[1] = js->Q1; q_[2] = js->Q2;
        q_[3] = js->Q3; q_[4] = js->Q4; q_[5] = js->Q5;
    }

    void clear_obstacles() { obstacles_.clear(); }
    void add_obstacle(const Obstacle* o) { obstacles_.push_back(*o); }
    std::int32_t obstacle_count() const { return static_cast<std::int32_t>(obstacles_.size()); }

    std::int32_t copy_obstacles(Obstacle* out_obs, std::int32_t out_count) const {
        int n = std::min(static_cast<int>(obstacles_.size()), out_count);
        for (int i = 0; i < n; ++i) out_obs[i] = obstacles_[i];
        return n;
    }

    // Export the 7 world-space 3D joint positions (base -> tool tip) for WebGL rendering
    std::int32_t copy_joint_positions(Vec3* out_pts, std::int32_t out_count) const {
        FkPose fk = compute_fk(q_);
        int n = std::min(7, out_count);
        for (int i = 0; i < n; ++i) out_pts[i] = {fk.joints[i].x, fk.joints[i].y, fk.joints[i].z};
        return n;
    }

    // ========================================================================
    // REAL-TIME 1,000 Hz CONTROL STEP (Editable live in C++23 with Cmd/Ctrl+S!)
    // ========================================================================
    ControlStats step_control(const ControlParams* cp_ptr) {
        const ControlParams cp = *cp_ptr;
        const int steps = std::clamp(cp.Substeps, 1, 2000);
        const float dt = clampf(cp.Dt, 0.0002f, 0.02f);
        const float lam2 = cp.Damping * cp.Damping + 1e-4f;
        const float max_v = clampf(cp.MaxJointVel, 0.5f, 12.0f);
        const V3 target = v3(cp.TargetX, std::max(0.18f, cp.TargetY), cp.TargetZ);

        // Joint limits (radians)
        constexpr float qmin[6] = {-3.14f, -1.65f, -2.55f, -3.14f, -2.10f, -3.14f};
        constexpr float qmax[6] = { 3.14f,  1.65f,  2.55f,  3.14f,  2.10f,  3.14f};
        constexpr float q_home[6] = {0.0f, -0.35f, -0.95f, 0.0f, 0.55f, 0.0f};

        float min_clear = 99.0f;
        float max_spd = 0.0f;
        float end_err = 0.0f;

        for (int s = 0; s < steps; ++s) {
            FkPose fk = compute_fk(q_);
            V3 tip = fk.joints[6];
            V3 err = target - tip;
            end_err = len(err);

            // 1. Build 3x6 geometric position Jacobian J_i = axis_i x (tip - joint_i)
            V3 J[6];
            const int j_origin[6] = {1, 1, 2, 3, 4, 5};
            for (int i = 0; i < 6; ++i) J[i] = cross(fk.axes[i], tip - fk.joints[j_origin[i]]);

            // 2. Damped Least-Squares (Levenberg-Marquardt): dq = J^T * (J*J^T + lam^2*I)^-1 * (gain * err)
            float JJt[3][3] = {};
            for (int i = 0; i < 6; ++i) {
                float v[3] = {J[i].x, J[i].y, J[i].z};
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) JJt[r][c] += v[r] * v[c];
            }
            JJt[0][0] += lam2; JJt[1][1] += lam2; JJt[2][2] += lam2;

            V3 task_vel = err * cp.StepGain;
            float tv_len = len(task_vel);
            if (tv_len > 3.5f) task_vel = task_vel * (3.5f / tv_len);
            V3 y = solve3x3(JJt, task_vel);

            float dq[6];
            for (int i = 0; i < 6; ++i) {
                // Task tracking + gentle posture centering bias
                dq[i] = dot(J[i], y) + (q_home[i] - q_[i]) * 0.18f;
            }

            // 3. Real-time Artificial Potential Field (APF) Obstacle Avoidance on every arm link!
            min_clear = 99.0f;
            const float link_r = 0.085f;
            for (int seg = 1; seg <= 5; ++seg) {
                V3 sa = fk.joints[seg], sb = fk.joints[seg + 1];
                for (const Obstacle& ob : obstacles_) {
                    V3 oc = v3(ob.X, ob.Y, ob.Z);
                    float t_seg = 0.0f;
                    V3 cp_arm = closest_on_seg(sa, sb, oc, t_seg);
                    V3 away = cp_arm - oc;
                    float d = len(away);
                    float clearance = d - ob.Radius - link_r;
                    if (clearance < min_clear) min_clear = clearance;

                    if (clearance < cp.SafeDist && d > 1e-5f) {
                        // Smooth repulsive velocity proportional to (1/clearance - 1/safe_dist)
                        float pen = clampf(1.0f - clearance / cp.SafeDist, 0.0f, 1.5f);
                        V3 push = (away * (1.0f / d)) * (cp.RepulseGain * pen * pen * 4.5f);
                        // Project repulsive force onto all upstream joints via local Jacobian J_c^T * push!
                        for (int j = 0; j < seg && j < 6; ++j) {
                            V3 Jc = cross(fk.axes[j], cp_arm - fk.joints[j_origin[j]]);
                            dq[j] += dot(Jc, push);
                        }
                    }
                }
                // Floor clearance guard (y >= 0.14m)
                if (sb.y < 0.16f) {
                    V3 up_push = v3(0.0f, (0.16f - sb.y) * 14.0f, 0.0f);
                    for (int j = 0; j < seg && j < 6; ++j) {
                        V3 Jc = cross(fk.axes[j], sb - fk.joints[j_origin[j]]);
                        dq[j] += dot(Jc, up_push);
                    }
                }
            }

            // 4. Integrate joints with velocity clamping & joint limits
            for (int i = 0; i < 6; ++i) {
                float v = clampf(dq[i], -max_v, max_v);
                if (std::fabs(v) > max_spd) max_spd = std::fabs(v);
                q_[i] = clampf(q_[i] + v * dt, qmin[i], qmax[i]);
            }
            scan_angle_ += dt * 3.5f;
        }

        return {end_err, min_clear, max_spd, steps, min_clear < cp.SafeDist * 0.75f ? 1 : 0};
    }

    // Cast live 3D LiDAR rays from the robot's wrist sensor to detect nearby obstacles!
    std::int32_t scan_lidar(LidarBeam* out_beams, std::int32_t out_count) const {
        FkPose fk = compute_fk(q_);
        V3 origin = fk.joints[4];  // Wrist-mounted 360° solid-state LiDAR ring!
        const int n = std::min(64, out_count);
        const float max_range = 3.2f;

        for (int i = 0; i < n; ++i) {
            int ring = i & 1;
            float ang = scan_angle_ + (float(i) / float(n)) * 6.2831853f;
            float elev = ring == 0 ? 0.0f : -0.22f;
            float ce = std::cos(elev), se = std::sin(elev);
            V3 rd = norm(v3(std::cos(ang) * ce, se, std::sin(ang) * ce));

            float best_t = max_range;
            int hit = 0;

            // Intersect obstacles
            for (const Obstacle& ob : obstacles_) {
                V3 oc = origin - v3(ob.X, ob.Y, ob.Z);
                float b = dot(oc, rd);
                float c = dot(oc, oc) - ob.Radius * ob.Radius;
                float disc = b * b - c;
                if (disc > 0.0f) {
                    float t = -b - std::sqrt(disc);
                    if (t > 0.05f && t < best_t) {
                        best_t = t;
                        hit = 1;
                    }
                }
            }
            // Intersect floor plane y = 0
            if (rd.y < -1e-4f) {
                float tf = -origin.y / rd.y;
                if (tf > 0.05f && tf < best_t) {
                    best_t = tf;
                    hit = 2;
                }
            }
            V3 hp = origin + rd * best_t;
            out_beams[i] = {origin.x, origin.y, origin.z, hp.x, hp.y, hp.z, best_t, hit};
        }
        return n;
    }
};
