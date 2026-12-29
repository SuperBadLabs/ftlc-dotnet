// Real-Time 2D SPH Fluid Simulator (Clavet Double-Density Relaxation + Flat Spatial Hash Grid)
// Compiled DIRECTLY to a standalone zero-dependency .so by `ftlc-plugins -shared`!
// All spatial hash cells, neighbor scratch buffers, and particle physics live 100% OFF the .NET GC heap.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

__import("FluidModels.cs");

// Configures C# namespace & native library name
struct [[dotnet::interop]] [[dotnet::namespace("FluidSim.Interop")]] [[dotnet::library("fluidsim")]] FluidMeta {
    float domain_w;
    float domain_h;
    std::int32_t max_particles;
};

namespace {

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

inline std::uint32_t lcg(std::uint32_t& s) {
    s = s * 1664525u + 1013904223u;
    return s;
}

inline float rand01(std::uint32_t& s) {
    return float(lcg(s) >> 8) * (1.0f / 16777216.0f);
}

}

// Stateful off-heap C++23 SPH Fluid World -> C# `public sealed class FluidWorld : IDisposable`
class [[dotnet::handle]] FluidWorld {
    float w_ = 16.0f;
    float h_ = 9.0f;
    int max_p_ = 12000;
    std::uint32_t rng_ = 0xC0FFEE42u;

    std::vector<Particle> p_;
    std::vector<float> px_, py_;       // previous positions for velocity update
    std::vector<float> dx_, dy_;       // accumulated position displacements

    // Flat O(N) counting-sort spatial hash grid (zero heap alloc per step!)
    int gx_ = 64, gy_ = 36;
    float cell_ = 0.25f;
    std::vector<int> cell_count_;
    std::vector<int> cell_start_;
    std::vector<int> cell_cursor_;
    std::vector<int> sorted_idx_;
    std::vector<int> p_cell_;

    // Pre-allocated neighbor scratch per particle? Even simpler: 1-pass spatial lookup!
    std::int64_t last_pairs_ = 0;

    void _rebuild_grid(float h) {
        cell_ = h > 0.08f ? h : 0.25f;
        gx_ = std::max(4, static_cast<int>(std::ceil(w_ / cell_)));
        gy_ = std::max(4, static_cast<int>(std::ceil(h_ / cell_)));
        const int num_cells = gx_ * gy_;
        const int n = static_cast<int>(p_.size());

        cell_count_.assign(num_cells, 0);
        cell_start_.resize(num_cells + 1);
        cell_cursor_.resize(num_cells);
        sorted_idx_.resize(n);
        p_cell_.resize(n);

        const float inv_c = 1.0f / cell_;
        for (int i = 0; i < n; ++i) {
            int cx = clampf(p_[i].X * inv_c, 0.0f, float(gx_ - 1));
            int cy = clampf(p_[i].Y * inv_c, 0.0f, float(gy_ - 1));
            int cid = cy * gx_ + cx;
            p_cell_[i] = cid;
            ++cell_count_[cid];
        }
        int sum = 0;
        for (int c = 0; c < num_cells; ++c) {
            cell_start_[c] = sum;
            cell_cursor_[c] = sum;
            sum += cell_count_[c];
        }
        cell_start_[num_cells] = sum;
        for (int i = 0; i < n; ++i) {
            int cid = p_cell_[i];
            sorted_idx_[cell_cursor_[cid]++] = i;
        }
    }

public:
    FluidWorld() = default;

    void init_dam_break(float domain_w, float domain_h, std::int32_t count) {
        w_ = domain_w > 1.0f ? domain_w : 16.0f;
        h_ = domain_h > 1.0f ? domain_h : 9.0f;
        int n = count > 100 ? (count > max_p_ ? max_p_ : count) : 3000;
        p_.clear();
        p_.reserve(max_p_);

        // Spawn a crisp dam-break column on the left + a smaller pool on the right
        int cols = static_cast<int>(std::sqrt(float(n) * 0.72f));
        float spacing = 0.145f;
        float x0 = 0.45f;
        float y0 = 0.45f;
        for (int i = 0; i < n; ++i) {
            int col = i % cols;
            int row = i / cols;
            float jx = (rand01(rng_) - 0.5f) * 0.03f;
            float jy = (rand01(rng_) - 0.5f) * 0.03f;
            float x = clampf(x0 + col * spacing + jx, 0.15f, w_ - 0.15f);
            float y = clampf(y0 + row * spacing + jy, 0.15f, h_ - 0.15f);
            p_.push_back({x, y, 0.0f, 0.0f, 0.0f, 0.0f});
        }
        px_.resize(p_.size());
        py_.resize(p_.size());
        dx_.resize(p_.size());
        dy_.resize(p_.size());
    }

    std::int32_t particle_count() const { return static_cast<std::int32_t>(p_.size()); }

    // Used for stateful hot-reload: copy live particles out before swapping .so!
    std::int32_t export_particles(Particle* out_buf, std::int32_t out_count) const {
        int n = std::min(static_cast<int>(p_.size()), out_count);
        for (int i = 0; i < n; ++i) out_buf[i] = p_[i];
        return n;
    }

    void import_particles(float domain_w, float domain_h, const Particle* in_buf, std::int32_t in_count) {
        w_ = domain_w > 1.0f ? domain_w : 16.0f;
        h_ = domain_h > 1.0f ? domain_h : 9.0f;
        int n = std::min(in_count, max_p_);
        p_.assign(in_buf, in_buf + n);
        px_.resize(n);
        py_.resize(n);
        dx_.resize(n);
        dy_.resize(n);
    }

    SimStats step(const SimParams* sp) {
        const float dt = clampf(sp->Dt, 0.001f, 0.025f);
        const float h = clampf(sp->SmoothRadius, 0.15f, 0.8f);
        const float h2 = h * h;
        const float inv_h = 1.0f / h;

        // Pour mode: emit fresh liquid droplets under mouse cursor!
        if (sp->MouseMode == 4 && static_cast<int>(p_.size()) < max_p_ - 12) {
            for (int k = 0; k < 12; ++k) {
                float ox = (rand01(rng_) - 0.5f) * 0.45f;
                float oy = (rand01(rng_) - 0.5f) * 0.45f;
                float x = clampf(sp->MouseX + ox, 0.15f, w_ - 0.15f);
                float y = clampf(sp->MouseY + oy, 0.15f, h_ - 0.15f);
                p_.push_back({x, y, sp->MouseVx * 0.35f + ox * 2.0f, sp->MouseVy * 0.35f + 1.5f, 0.0f, 0.0f});
            }
        }

        const int n = static_cast<int>(p_.size());
        if (n == 0) return {0, 0.0f, 0.0f, 0};
        if (static_cast<int>(px_.size()) < n) {
            px_.resize(n);
            py_.resize(n);
            dx_.resize(n);
            dy_.resize(n);
        }

        // 1. Apply gravity + interactive mouse forces (stir / vortex / repel)
        const float mr = sp->MouseRadius > 0.1f ? sp->MouseRadius : 1.8f;
        const float mr2 = mr * mr;
        for (int i = 0; i < n; ++i) {
            p_[i].Vx += sp->GravityX * dt;
            p_[i].Vy += sp->GravityY * dt;

            if (sp->MouseMode >= 1 && sp->MouseMode <= 3) {
                float rx = p_[i].X - sp->MouseX;
                float ry = p_[i].Y - sp->MouseY;
                float d2 = rx * rx + ry * ry;
                if (d2 < mr2 && d2 > 1e-5f) {
                    float d = std::sqrt(d2);
                    float w = 1.0f - d / mr;
                    float nx = rx / d, ny = ry / d;
                    if (sp->MouseMode == 1) {
                        // Stir: drag fluid along mouse velocity
                        p_[i].Vx += (sp->MouseVx - p_[i].Vx) * clampf(w * 0.38f * sp->MouseStrength, 0.0f, 0.6f);
                        p_[i].Vy += (sp->MouseVy - p_[i].Vy) * clampf(w * 0.38f * sp->MouseStrength, 0.0f, 0.6f);
                    } else if (sp->MouseMode == 2) {
                        // Vortex: tangential swirl + gentle inward pull
                        float tx = -ny, ty = nx;
                        p_[i].Vx += (tx * 22.0f - nx * 6.0f) * w * sp->MouseStrength * dt;
                        p_[i].Vy += (ty * 22.0f - ny * 6.0f) * w * sp->MouseStrength * dt;
                    } else if (sp->MouseMode == 3) {
                        // Repel: explosive radial push
                        p_[i].Vx += nx * 36.0f * w * sp->MouseStrength * dt;
                        p_[i].Vy += ny * 36.0f * w * sp->MouseStrength * dt;
                    }
                }
            }
        }

        // 2. Build spatial hash grid for viscosity pass
        _rebuild_grid(h);

        // 3. Viscosity impulse (Clavet linear + quadratic)
        const float visc = clampf(sp->Viscosity, 0.0f, 2.0f);
        if (visc > 1e-4f) {
            const float inv_c = 1.0f / cell_;
            for (int i = 0; i < n; ++i) {
                int cx = clampf(p_[i].X * inv_c, 0.0f, float(gx_ - 1));
                int cy = clampf(p_[i].Y * inv_c, 0.0f, float(gy_ - 1));
                for (int oy = -1; oy <= 1; ++oy) {
                    int ny = cy + oy;
                    if (ny < 0 || ny >= gy_) continue;
                    for (int ox = -1; ox <= 1; ++ox) {
                        int nx = cx + ox;
                        if (nx < 0 || nx >= gx_) continue;
                        int cid = ny * gx_ + nx;
                        int b = cell_start_[cid], e = cell_start_[cid + 1];
                        for (int k = b; k < e; ++k) {
                            int j = sorted_idx_[k];
                            if (j <= i) continue;
                            float rx = p_[j].X - p_[i].X;
                            float ry = p_[j].Y - p_[i].Y;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= h2 || d2 < 1e-8f) continue;
                            float d = std::sqrt(d2);
                            float q = d * inv_h;
                            float nxv = rx / d, nyv = ry / d;
                            float u = (p_[i].Vx - p_[j].Vx) * nxv + (p_[i].Vy - p_[j].Vy) * nyv;
                            if (u > 0.0f) {
                                float imp = dt * (1.0f - q) * (visc * u + 0.15f * visc * u * u) * 0.5f;
                                float ix = imp * nxv, iy = imp * nyv;
                                p_[i].Vx -= ix;
                                p_[i].Vy -= iy;
                                p_[j].Vx += ix;
                                p_[j].Vy += iy;
                            }
                        }
                    }
                }
            }
        }

        // 4. Advance predicted positions
        for (int i = 0; i < n; ++i) {
            px_[i] = p_[i].X;
            py_[i] = p_[i].Y;
            p_[i].X += p_[i].Vx * dt;
            p_[i].Y += p_[i].Vy * dt;
            dx_[i] = 0.0f;
            dy_[i] = 0.0f;
        }

        // 5. Rebuild grid on predicted positions & run Double-Density Relaxation
        _rebuild_grid(h);
        std::int64_t pairs = 0;
        const float inv_c = 1.0f / cell_;
        const float dt2 = dt * dt;

        // First accumulate density & near-density
        for (int i = 0; i < n; ++i) {
            float rho = 0.0f, rho_near = 0.0f;
            int cx = clampf(p_[i].X * inv_c, 0.0f, float(gx_ - 1));
            int cy = clampf(p_[i].Y * inv_c, 0.0f, float(gy_ - 1));
            for (int oy = -1; oy <= 1; ++oy) {
                int ny = cy + oy;
                if (ny < 0 || ny >= gy_) continue;
                for (int ox = -1; ox <= 1; ++ox) {
                    int nx = cx + ox;
                    if (nx < 0 || nx >= gx_) continue;
                    int cid = ny * gx_ + nx;
                    int b = cell_start_[cid], e = cell_start_[cid + 1];
                    for (int k = b; k < e; ++k) {
                        int j = sorted_idx_[k];
                        if (j == i) continue;
                        float rx = p_[j].X - p_[i].X;
                        float ry = p_[j].Y - p_[i].Y;
                        float d2 = rx * rx + ry * ry;
                        if (d2 >= h2) continue;
                        float q = 1.0f - std::sqrt(d2) * inv_h;
                        float q2 = q * q;
                        rho += q2;
                        rho_near += q2 * q;
                        ++pairs;
                    }
                }
            }
            p_[i].Density = rho;
            p_[i].NearDensity = rho_near;
        }

        // Apply pressure displacements
        for (int i = 0; i < n; ++i) {
            float press = sp->Stiffness * (p_[i].Density - sp->RestDensity);
            float press_near = sp->NearStiffness * p_[i].NearDensity;
            float dxi = 0.0f, dyi = 0.0f;
            int cx = clampf(p_[i].X * inv_c, 0.0f, float(gx_ - 1));
            int cy = clampf(p_[i].Y * inv_c, 0.0f, float(gy_ - 1));
            for (int oy = -1; oy <= 1; ++oy) {
                int ny = cy + oy;
                if (ny < 0 || ny >= gy_) continue;
                for (int ox = -1; ox <= 1; ++ox) {
                    int nx = cx + ox;
                    if (nx < 0 || nx >= gx_) continue;
                    int cid = ny * gx_ + nx;
                    int b = cell_start_[cid], e = cell_start_[cid + 1];
                    for (int k = b; k < e; ++k) {
                        int j = sorted_idx_[k];
                        if (j == i) continue;
                        float rx = p_[j].X - p_[i].X;
                        float ry = p_[j].Y - p_[i].Y;
                        float d2 = rx * rx + ry * ry;
                        if (d2 >= h2 || d2 < 1e-8f) continue;
                        float d = std::sqrt(d2);
                        float q = 1.0f - d * inv_h;
                        float disp = dt2 * (press * q + press_near * q * q);
                        float ux = (rx / d) * disp * 0.5f;
                        float uy = (ry / d) * disp * 0.5f;
                        dx_[j] += ux;
                        dy_[j] += uy;
                        dxi -= ux;
                        dyi -= uy;
                    }
                }
            }
            dx_[i] += dxi;
            dy_[i] += dyi;
        }

        // 6. Apply displacements, resolve tank walls + central circular pillar, recompute velocities
        const float pillar_x = w_ * 0.56f, pillar_y = h_ * 0.62f, pillar_r = 1.05f;
        const float inv_dt = 1.0f / dt;
        float max_spd = 0.0f;
        double rho_sum = 0.0;
        const float pad = 0.14f;

        for (int i = 0; i < n; ++i) {
            float x = p_[i].X + dx_[i];
            float y = p_[i].Y + dy_[i];

            // Circular obstacle pillar in tank
            float ox = x - pillar_x, oy = y - pillar_y;
            float od2 = ox * ox + oy * oy;
            if (od2 < pillar_r * pillar_r && od2 > 1e-6f) {
                float od = std::sqrt(od2);
                x = pillar_x + (ox / od) * pillar_r;
                y = pillar_y + (oy / od) * pillar_r;
            }

            // Tank walls
            if (x < pad) x = pad;
            else if (x > w_ - pad) x = w_ - pad;
            if (y < pad) y = pad;
            else if (y > h_ - pad) y = h_ - pad;

            float vx = (x - px_[i]) * inv_dt;
            float vy = (y - py_[i]) * inv_dt;
            // Gentle speed clamp for unconditional stability during wild live edits
            float spd2 = vx * vx + vy * vy;
            if (spd2 > 900.0f) {
                float s = 30.0f / std::sqrt(spd2);
                vx *= s;
                vy *= s;
            }
            float spd = std::sqrt(vx * vx + vy * vy);
            if (spd > max_spd) max_spd = spd;
            rho_sum += p_[i].Density;

            p_[i].X = x;
            p_[i].Y = y;
            p_[i].Vx = vx;
            p_[i].Vy = vy;
        }

        last_pairs_ = pairs;
        return {n, max_spd, static_cast<float>(rho_sum / double(n)), pairs};
    }

    // High-speed metaball / smooth fluid field renderer (C# Parallel.For drives scanline bands!)
    void render_band(std::int32_t W, std::int32_t H, std::int32_t y_start, std::int32_t y_end,
                     Rgba32* pixels, std::int32_t count) const {
        if (W <= 0 || H <= 0 || count < W * H) return;
        const int y0 = y_start < 0 ? 0 : y_start;
        const int y1 = y_end > H ? H : y_end;

        const float sx = w_ / float(W);
        const float sy = h_ / float(H);
        const float inv_c = 1.0f / cell_;
        const float r_vis = cell_ * 0.92f;
        const float r2 = r_vis * r_vis;
        const float inv_r2 = 1.0f / r2;
        const float pillar_x = w_ * 0.56f, pillar_y = h_ * 0.62f, pillar_r = 1.00f;

        for (int py = y0; py < y1; ++py) {
            float wy = (float(py) + 0.5f) * sy;
            int cy = clampf(wy * inv_c, 0.0f, float(gy_ - 1));
            for (int px = 0; px < W; ++px) {
                float wx = (float(px) + 0.5f) * sx;

                // Draw metallic circular obstacle pillar
                float ox = wx - pillar_x, oy = wy - pillar_y;
                float od2 = ox * ox + oy * oy;
                if (od2 < pillar_r * pillar_r) {
                    float edge = std::sqrt(od2) / pillar_r;
                    float light = clampf(0.45f - 0.35f * (ox + oy) / pillar_r, 0.12f, 0.95f);
                    float rim = edge > 0.90f ? (edge - 0.90f) * 8.0f : 0.0f;
                    pixels[py * W + px] = {
                        static_cast<std::uint8_t>(clampf(0.16f * light + rim * 0.30f, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(0.20f * light + rim * 0.55f, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(0.28f * light + rim * 0.80f, 0.0f, 1.0f) * 255.0f),
                        255,
                    };
                    continue;
                }

                // Accumulate smooth fluid metaball field + speed from nearby spatial cells
                int cx = clampf(wx * inv_c, 0.0f, float(gx_ - 1));
                float field = 0.0f;
                float spd_acc = 0.0f;
                float dens_acc = 0.0f;
                for (int dy = -1; dy <= 1; ++dy) {
                    int ny = cy + dy;
                    if (ny < 0 || ny >= gy_) continue;
                    for (int dx = -1; dx <= 1; ++dx) {
                        int nx = cx + dx;
                        if (nx < 0 || nx >= gx_) continue;
                        int cid = ny * gx_ + nx;
                        int b = cell_start_[cid], e = cell_start_[cid + 1];
                        for (int k = b; k < e; ++k) {
                            const Particle& pt = p_[sorted_idx_[k]];
                            float rx = pt.X - wx;
                            float ry = pt.Y - wy;
                            float d2 = rx * rx + ry * ry;
                            if (d2 >= r2) continue;
                            float t = 1.0f - d2 * inv_r2;
                            float w = t * t;
                            field += w;
                            spd_acc += w * std::sqrt(pt.Vx * pt.Vx + pt.Vy * pt.Vy);
                            dens_acc += w * pt.Density;
                        }
                    }
                }

                // Subtle blueprint background grid
                float grid_line = (std::fabs(std::fmod(wx, 1.0f)) < 0.018f || std::fabs(std::fmod(wy, 1.0f)) < 0.018f)
                                      ? 0.035f
                                      : 0.0f;
                float bg_r = 0.035f + grid_line;
                float bg_g = 0.048f + grid_line * 1.3f;
                float bg_b = 0.085f + grid_line * 2.0f;

                if (field < 0.28f) {
                    // Faint cyan caustic halo just outside droplets
                    float halo = clampf(field * 0.45f, 0.0f, 0.12f);
                    pixels[py * W + px] = {
                        static_cast<std::uint8_t>(clampf(bg_r + halo * 0.1f, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(bg_g + halo * 0.5f, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(bg_b + halo * 0.9f, 0.0f, 1.0f) * 255.0f),
                        255,
                    };
                } else {
                    float spd = spd_acc / (field + 1e-5f);
                    float foam = clampf((spd - 3.2f) * 0.13f, 0.0f, 1.0f);
                    float depth = clampf((field - 0.28f) * 0.28f, 0.0f, 1.0f);
                    float crest = clampf((0.68f - field) * 1.9f, 0.0f, 1.0f);  // specular surface highlight!

                    // Deep ocean sapphire -> bright turquoise -> white foam crests!
                    float r = 0.03f + 0.12f * (1.0f - depth) + 0.85f * foam + 0.28f * crest;
                    float g = 0.26f + 0.46f * (1.0f - depth) + 0.60f * foam + 0.34f * crest;
                    float b = 0.62f + 0.35f * (1.0f - depth) + 0.35f * foam + 0.22f * crest;

                    float alpha = clampf((field - 0.28f) * 4.5f, 0.0f, 1.0f);
                    r = bg_r * (1.0f - alpha) + clampf(r, 0.0f, 1.0f) * alpha;
                    g = bg_g * (1.0f - alpha) + clampf(g, 0.0f, 1.0f) * alpha;
                    b = bg_b * (1.0f - alpha) + clampf(b, 0.0f, 1.0f) * alpha;

                    pixels[py * W + px] = {
                        static_cast<std::uint8_t>(clampf(r, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(g, 0.0f, 1.0f) * 255.0f),
                        static_cast<std::uint8_t>(clampf(b, 0.0f, 1.0f) * 255.0f),
                        255,
                    };
                }
            }
        }
    }
};
