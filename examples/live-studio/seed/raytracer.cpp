// Zero-boilerplate C++23 3D Ray Tracer & Procedural Fractal Shader
// Compiled DIRECTLY to a standalone zero-dependency .so by `ftlc-plugins -shared` during `dotnet run`!

#include <cmath>
#include <cstdint>
#include <vector>

__import("GfxModels.cs");

// Configure C# namespace & library name via a tiny metadata struct
struct [[dotnet::interop]] [[dotnet::namespace("GfxInterop.Native")]] [[dotnet::library("gfxengine")]] ShaderParams {
    float center_x;
    float center_y;
    float zoom;
    float time;
    std::int32_t width;
    std::int32_t height;
    std::int32_t max_iter;
};

namespace {

struct V3 {
    float x, y, z;
};

inline V3 v3(float x, float y, float z) { return {x, y, z}; }
inline V3 from_m(const Vec3& a) { return {a.X, a.Y, a.Z}; }
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline V3 operator*(V3 a, V3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline V3 norm(V3 a) {
    float inv = 1.0f / std::sqrt(dot(a, a) + 1e-12f);
    return a * inv;
}
inline V3 reflect(V3 d, V3 n) { return d - n * (2.0f * dot(d, n)); }
inline float clamp01(float x) { return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x); }

// ACES Filmic Tone Mapping + sRGB gamma
inline std::uint8_t to_srgb(float x) {
    float a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    float mapped = clamp01((x * (a * x + b)) / (x * (c * x + d) + e));
    float gamma = std::pow(mapped, 1.0f / 2.2f);
    return static_cast<std::uint8_t>(clamp01(gamma) * 255.0f + 0.5f);
}

inline std::uint32_t wang_hash(std::uint32_t s) {
    s = (s ^ 61u) ^ (s >> 16);
    s *= 9u;
    s = s ^ (s >> 4);
    s *= 0x27d4eb2du;
    return s ^ (s >> 15);
}

inline float rand01(std::uint32_t& rng) {
    rng = wang_hash(rng);
    return float(rng & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

struct Hit {
    float t;
    V3 pos;
    V3 normal;
    V3 color;
    float roughness;
    MaterialKind mat;
    bool hit;
};

}

// Stateful C++23 3D Ray Tracing Engine -> automatically exposed as C# `public sealed class RayScene : IDisposable`!
class [[dotnet::handle]] RayScene {
    std::vector<Sphere> spheres_;

public:
    RayScene() = default;

    void clear() { spheres_.clear(); }
    void add_sphere(const Sphere* s) { spheres_.push_back(*s); }
    std::int32_t sphere_count() const { return static_cast<std::int32_t>(spheres_.size()); }

    RenderStats render_frame(const Camera* cam, Rgba32* pixels, std::int32_t count) const {
        return render_band(cam, 0, cam->Height, pixels, count);
    }

    // Tile/scanline-band renderer: lets C# Parallel.For drive all CPU cores with zero C++ threads/TLS!
    RenderStats render_band(const Camera* cam, std::int32_t y_start, std::int32_t y_end, Rgba32* pixels,
                            std::int32_t count) const {
        const int W = cam->Width;
        const int H = cam->Height;
        const int spp = cam->SamplesPerPixel > 0 ? cam->SamplesPerPixel : 1;
        if (W <= 0 || H <= 0 || count < W * H) return {0, 0, 0, 0.0f};
        const int y0 = y_start < 0 ? 0 : y_start;
        const int y1 = y_end > H ? H : y_end;

        V3 eye = from_m(cam->Eye);
        V3 forward = norm(from_m(cam->Target) - eye);
        V3 right = norm(cross(forward, v3(0.0f, 1.0f, 0.0f)));
        V3 up = cross(right, forward);
        float half_h = std::tan(cam->FovDeg * (3.14159265f / 360.0f));
        float half_w = half_h * (float(W) / float(H));

        V3 sun_dir = norm(v3(0.55f, 0.72f, -0.42f));
        V3 sun_col = v3(1.65f, 1.48f, 1.32f);
        V3 rim_dir = norm(v3(-0.75f, 0.35f, 0.55f));
        V3 rim_col = v3(0.35f, 0.55f, 1.10f);

        auto intersect_scene = [&](V3 ro, V3 rd, std::int64_t& rays) -> Hit {
            ++rays;
            Hit best{};
            best.t = 1e30f;
            best.hit = false;

            // Infinite glossy checkered studio floor at y = 0
            if (rd.y < -1e-5f) {
                float tf = -ro.y / rd.y;
                if (tf > 1e-3f && tf < best.t) {
                    V3 p = ro + rd * tf;
                    if (p.x * p.x + p.z * p.z < 900.0f) {
                        int cx = static_cast<int>(std::floor(p.x * 1.15f));
                        int cz = static_cast<int>(std::floor(p.z * 1.15f));
                        bool dark = ((cx + cz) & 1) != 0;
                        float dist_fade = std::exp(-0.0045f * (p.x * p.x + p.z * p.z));
                        V3 tile = dark ? v3(0.03f, 0.035f, 0.055f) : v3(0.16f, 0.18f, 0.24f);
                        best.t = tf;
                        best.pos = p;
                        best.normal = v3(0.0f, 1.0f, 0.0f);
                        best.color = tile * dist_fade + v3(0.02f, 0.025f, 0.05f) * (1.0f - dist_fade);
                        best.roughness = dark ? 0.06f : 0.18f;
                        best.mat = MaterialKind::Metal;
                        best.hit = true;
                    }
                }
            }

            // Spheres
            for (const Sphere& s : spheres_) {
                V3 oc = ro - from_m(s.Center);
                float b = dot(oc, rd);
                float c = dot(oc, oc) - s.Radius * s.Radius;
                float disc = b * b - c;
                if (disc > 0.0f) {
                    float t = -b - std::sqrt(disc);
                    if (t < 1e-3f) t = -b + std::sqrt(disc);
                    if (t > 1e-3f && t < best.t) {
                        best.t = t;
                        best.pos = ro + rd * t;
                        best.normal = norm(best.pos - from_m(s.Center));
                        best.color = from_m(s.Color);
                        best.roughness = s.Roughness;
                        best.mat = s.Material;
                        best.hit = true;
                    }
                }
            }
            return best;
        };

        auto sky_color = [&](V3 rd) -> V3 {
            float t = clamp01(0.5f * (rd.y + 1.0f));
            V3 horizon = v3(0.06f, 0.08f, 0.16f);
            V3 zenith = v3(0.01f, 0.012f, 0.04f);
            V3 base = horizon * (1.0f - t) + zenith * t;
            float sun_glow = std::pow(clamp01(dot(rd, sun_dir)), 128.0f);
            float halo = std::pow(clamp01(dot(rd, sun_dir)), 10.0f);
            return base + v3(0.22f, 0.12f, 0.35f) * (halo * 0.4f) + sun_col * (sun_glow * 1.1f);
        };

        std::int64_t rays = 0;
        double lum_sum = 0.0;
        const int grid = spp >= 4 ? 2 : 1;
        const int actual_spp = grid * grid;
        const float inv_spp = 1.0f / float(actual_spp);

        for (int y = y0; y < y1; ++y) {
            for (int x = 0; x < W; ++x) {
                V3 acc = v3(0.0f, 0.0f, 0.0f);
                std::uint32_t rng = static_cast<std::uint32_t>(y * 1973 + x * 9277 + 1337);

                for (int sy = 0; sy < grid; ++sy) {
                    for (int sx = 0; sx < grid; ++sx) {
                        float jx = (float(sx) + 0.5f) / float(grid);
                        float jy = (float(sy) + 0.5f) / float(grid);
                        float u = ((float(x) + jx) / float(W)) * 2.0f - 1.0f;
                        float v = 1.0f - ((float(y) + jy) / float(H)) * 2.0f;
                        V3 ro = eye;
                        V3 rd = norm(forward + right * (u * half_w) + up * (v * half_h));
                        V3 throughput = v3(1.0f, 1.0f, 1.0f);
                        V3 col = v3(0.0f, 0.0f, 0.0f);

                        for (int bounce = 0; bounce < 4; ++bounce) {
                            Hit h = intersect_scene(ro, rd, rays);
                            if (!h.hit) {
                                col = col + throughput * sky_color(rd);
                                break;
                            }
                            if (h.mat == MaterialKind::Emissive) {
                                col = col + throughput * (h.color * 2.2f);
                                break;
                            }

                            // Direct sun light + hard/soft shadow ray
                            float ndl = clamp01(dot(h.normal, sun_dir));
                            float shadow = 1.0f;
                            if (ndl > 0.0f) {
                                V3 sdir = norm(sun_dir + v3((rand01(rng) - 0.5f) * 0.04f,
                                                            (rand01(rng) - 0.5f) * 0.04f,
                                                            (rand01(rng) - 0.5f) * 0.04f));
                                Hit sh = intersect_scene(h.pos + h.normal * 2e-3f, sdir, rays);
                                if (sh.hit && sh.mat != MaterialKind::Emissive) shadow = 0.08f;
                            }

                            // Emissive sphere area-light contribution
                            V3 glow = v3(0.0f, 0.0f, 0.0f);
                            for (const Sphere& s : spheres_) {
                                if (s.Material != MaterialKind::Emissive) continue;
                                V3 to_l = from_m(s.Center) - h.pos;
                                float d2 = dot(to_l, to_l);
                                float dist = std::sqrt(d2);
                                V3 ldir = to_l * (1.0f / dist);
                                float lnd = clamp01(dot(h.normal, ldir));
                                if (lnd > 0.0f) {
                                    Hit sh = intersect_scene(h.pos + h.normal * 2e-3f, ldir, rays);
                                    if (!sh.hit || sh.t >= dist - s.Radius - 0.02f) {
                                        float atten = 2.1f / (1.0f + 0.45f * d2);
                                        glow = glow + from_m(s.Color) * (lnd * atten);
                                    }
                                }
                            }

                            float ndr = clamp01(dot(h.normal, rim_dir));
                            V3 ambient = v3(0.08f, 0.10f, 0.16f) * (0.5f + 0.5f * h.normal.y);

                            // Specular highlight
                            V3 half_v = norm(sun_dir - rd);
                            float spec_pow = h.mat == MaterialKind::Metal ? 96.0f : 28.0f;
                            float spec = std::pow(clamp01(dot(h.normal, half_v)), spec_pow) * shadow;

                            // Fresnel factor
                            float fresnel = 0.04f + 0.96f * std::pow(1.0f - clamp01(dot(h.normal, rd * -1.0f)), 5.0f);
                            float refl_w = h.mat == MaterialKind::Metal
                                               ? (1.0f - h.roughness) * (0.35f + 0.65f * fresnel)
                                               : fresnel * 0.45f;

                            V3 direct = h.color * (sun_col * (ndl * shadow * 0.55f) + rim_col * (ndr * 0.35f) + glow + ambient)
                                        + sun_col * (spec * (h.mat == MaterialKind::Metal ? 0.9f : 0.3f));

                            // Subtle distance fog blending into studio backdrop
                            float fog = std::exp(-0.0022f * h.t * h.t);
                            col = col + throughput * (direct * (1.0f - refl_w) * fog + sky_color(rd) * (1.0f - fog));

                            if (refl_w < 0.05f) break;
                            throughput = throughput * (h.mat == MaterialKind::Metal ? h.color * refl_w : v3(refl_w, refl_w, refl_w));
                            ro = h.pos + h.normal * 2e-3f;
                            rd = reflect(rd, h.normal);
                        }
                        acc = acc + col;
                    }
                }

                acc = acc * inv_spp;
                lum_sum += 0.2126 * acc.x + 0.7152 * acc.y + 0.0722 * acc.z;
                pixels[y * W + x] = {to_srgb(acc.x), to_srgb(acc.y), to_srgb(acc.z), 255};
            }
        }

        return {rays, W, H, static_cast<float>(lum_sum / double(W * H))};
    }
};

extern "C" {

// Procedural Smooth-Shaded Julia Fractal + Deep Cosmic Palette Shader (supports scanline banding!)
[[dotnet::interop]] std::int64_t render_julia_band(const ShaderParams* p, std::int32_t y_start, std::int32_t y_end,
                                                   Rgba32* pixels, std::int32_t count) {
    const int W = p->width;
    const int H = p->height;
    if (W <= 0 || H <= 0 || count < W * H) return 0;
    const int y0 = y_start < 0 ? 0 : y_start;
    const int y1 = y_end > H ? H : y_end;

    const float aspect = float(W) / float(H);
    const float inv_w = 2.0f / float(W);
    const float inv_h = 2.0f / float(H);
    const float scale = 1.35f / p->zoom;
    const float cr = -0.74543f + 0.015f * std::cos(p->time);
    const float ci = 0.11301f + 0.015f * std::sin(p->time);
    const int max_it = p->max_iter;
    std::int64_t total_iters = 0;

    for (int y = y0; y < y1; ++y) {
        float y0c = (float(y) * inv_h - 1.0f) * scale + p->center_y;
        for (int x = 0; x < W; ++x) {
            float x0c = (float(x) * inv_w - 1.0f) * aspect * scale + p->center_x;
            float zx = x0c, zy = y0c;
            float mag2 = 0.0f;
            int it = 0;
            while (it < max_it) {
                float xx = zx * zx;
                float yy = zy * zy;
                mag2 = xx + yy;
                if (mag2 > 256.0f) break;
                zy = 2.0f * zx * zy + ci;
                zx = xx - yy + cr;
                ++it;
            }
            total_iters += it;
            if (it == max_it) {
                pixels[y * W + x] = {5, 7, 14, 255};
            } else {
                float smooth = float(it) + 1.0f - std::log2(std::log2(mag2) * 0.5f);
                float norm_s = clamp01(smooth / 42.0f);
                float t = smooth * 0.065f + 0.58f;
                // Deep midnight blue exterior -> electric cyan -> neon violet -> molten gold filaments
                float r = 0.50f + 0.50f * std::cos(6.28318f * (t + 0.00f));
                float g = 0.50f + 0.50f * std::cos(6.28318f * (t + 0.15f));
                float b = 0.55f + 0.45f * std::cos(6.28318f * (t + 0.32f));
                float glow = 0.14f + 0.92f * std::pow(norm_s, 0.55f);
                pixels[y * W + x] = {
                    static_cast<std::uint8_t>(clamp01(r * glow) * 255.0f),
                    static_cast<std::uint8_t>(clamp01(g * glow) * 255.0f),
                    static_cast<std::uint8_t>(clamp01(b * glow + (1.0f - norm_s) * 0.10f) * 255.0f),
                    255,
                };
            }
        }
    }
    return total_iters;
}

[[dotnet::interop]] std::int64_t render_julia_shader(const ShaderParams* p, Rgba32* pixels, std::int32_t count) {
    return render_julia_band(p, 0, p->height, pixels, count);
}

}
