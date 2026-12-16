// Fast C++17 Z-buffer Two-Sided Blinn-Phong Binary STL Rasterizer with Screen-Space CAD Edges.
// Writes binary P6 PPM images at supersampled resolution for crisp Pillow LANCZOS downsampling.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

struct Vec3 {
    float x, y, z;
};

static inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }

static inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static inline Vec3 normalize(Vec3 v) {
    float len = std::sqrt(dot(v, v));
    if (len < 1e-12f) return {0.0f, 0.0f, 1.0f};
    float inv = 1.0f / len;
    return {v.x * inv, v.y * inv, v.z * inv};
}

struct Tri {
    Vec3 v0, v1, v2;
    Vec3 n;
    Vec3 albedo;
    int part_id;
};

static bool load_binary_stl(const std::string& path, Vec3 color, Vec3 offset, int part_id, std::vector<Tri>& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        std::fprintf(stderr, "ERROR: Failed to open STL: %s\n", path.c_str());
        return false;
    }
    char hdr[80];
    ifs.read(hdr, 80);
    uint32_t count = 0;
    ifs.read(reinterpret_cast<char*>(&count), 4);
    if (!ifs) {
        std::fprintf(stderr, "ERROR: Invalid STL header: %s\n", path.c_str());
        return false;
    }
    out.reserve(out.size() + count);
    for (uint32_t i = 0; i < count; ++i) {
        float buf[12];
        uint16_t attr = 0;
        ifs.read(reinterpret_cast<char*>(buf), 48);
        ifs.read(reinterpret_cast<char*>(&attr), 2);
        if (!ifs) break;
        Vec3 v0{buf[3] + offset.x, buf[4] + offset.y, buf[5] + offset.z};
        Vec3 v1{buf[6] + offset.x, buf[7] + offset.y, buf[8] + offset.z};
        Vec3 v2{buf[9] + offset.x, buf[10] + offset.y, buf[11] + offset.z};
        Vec3 gn = cross(v1 - v0, v2 - v0);
        float gl = std::sqrt(dot(gn, gn));
        Vec3 n = (gl > 1e-10f) ? gn * (1.0f / gl) : normalize({buf[0], buf[1], buf[2]});
        out.push_back({v0, v1, v2, n, color, part_id});
    }
    return true;
}

int main(int argc, char** argv) {
    std::string out_path = "render.ppm";
    int W = 2400;
    int H = 1600;
    Vec3 eye{160.0f, 80.0f, -240.0f};
    Vec3 target{0.0f, -20.0f, 16.0f};
    Vec3 up{0.0f, 1.0f, 0.0f};
    float fov_deg = 32.0f;
    bool use_clip_y = false;
    float clip_y_max = 1e9f;

    struct PartSpec {
        std::string path;
        Vec3 color;
        Vec3 offset;
    };
    std::vector<PartSpec> parts;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--out" && i + 1 < argc) {
            out_path = argv[++i];
        } else if (arg == "--width" && i + 1 < argc) {
            W = std::atoi(argv[++i]);
        } else if (arg == "--height" && i + 1 < argc) {
            H = std::atoi(argv[++i]);
        } else if (arg == "--fov" && i + 1 < argc) {
            fov_deg = std::strtof(argv[++i], nullptr);
        } else if (arg == "--eye" && i + 3 < argc) {
            eye = {std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr)};
        } else if (arg == "--target" && i + 3 < argc) {
            target = {std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr)};
        } else if (arg == "--up" && i + 3 < argc) {
            up = {std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr), std::strtof(argv[++i], nullptr)};
        } else if (arg == "--clip-y-max" && i + 1 < argc) {
            use_clip_y = true;
            clip_y_max = std::strtof(argv[++i], nullptr);
        } else if (arg == "--part" && i + 7 < argc) {
            std::string p = argv[++i];
            float r = std::strtof(argv[++i], nullptr) / 255.0f;
            float g = std::strtof(argv[++i], nullptr) / 255.0f;
            float b = std::strtof(argv[++i], nullptr) / 255.0f;
            float ox = std::strtof(argv[++i], nullptr);
            float oy = std::strtof(argv[++i], nullptr);
            float oz = std::strtof(argv[++i], nullptr);
            parts.push_back({p, {r, g, b}, {ox, oy, oz}});
        } else {
            std::fprintf(stderr, "Unknown or incomplete arg: %s\n", arg.c_str());
            return 2;
        }
    }

    std::vector<Tri> tris;
    for (int pid = 0; pid < static_cast<int>(parts.size()); ++pid) {
        if (!load_binary_stl(parts[pid].path, parts[pid].color, parts[pid].offset, pid + 1, tris)) {
            return 1;
        }
    }

    Vec3 forward = normalize(target - eye);
    Vec3 right = normalize(cross(forward, up));
    Vec3 cam_up = cross(right, forward);

    float fov_rad = fov_deg * 3.14159265358979323846f / 180.0f;
    float f = 1.0f / std::tan(fov_rad * 0.5f);
    float aspect = static_cast<float>(W) / static_cast<float>(H);
    float fx = f / aspect;
    float fy = f;

    // Directional studio lights in world space relative to camera
    Vec3 L1 = normalize(right * 0.45f + cam_up * 0.72f - forward * 0.52f);
    Vec3 L2 = normalize(right * -0.78f + cam_up * 0.25f - forward * 0.57f);
    Vec3 L3 = normalize(cam_up * -0.55f + forward * 0.83f);

    const size_t N = static_cast<size_t>(W) * static_cast<size_t>(H);
    std::vector<float> zbuf(N, 1e30f);
    std::vector<int32_t> idbuf(N, 0);
    std::vector<Vec3> nbuf(N, {0.0f, 0.0f, 0.0f});
    std::vector<Vec3> cbuf(N, {0.0f, 0.0f, 0.0f});

    // Fill crisp vertical studio background gradient
    for (int y = 0; y < H; ++y) {
        float t = static_cast<float>(y) / static_cast<float>(std::max(1, H - 1));
        Vec3 bg{
            0.945f * (1.0f - t) + 0.845f * t,
            0.960f * (1.0f - t) + 0.880f * t,
            0.980f * (1.0f - t) + 0.925f * t
        };
        for (int x = 0; x < W; ++x) {
            cbuf[static_cast<size_t>(y) * W + x] = bg;
        }
    }

    auto project = [&](Vec3 p, float& sx, float& sy, float& zc) -> bool {
        Vec3 d = p - eye;
        float xc = dot(d, right);
        float yc = dot(d, cam_up);
        zc = dot(d, forward);
        if (zc <= 0.5f) return false;
        sx = (xc * fx / zc * 0.5f + 0.5f) * static_cast<float>(W);
        sy = (0.5f - yc * fy / zc * 0.5f) * static_cast<float>(H);
        return true;
    };

    auto edge_fn = [](float ax, float ay, float bx, float by, float cx, float cy) -> float {
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    };

    for (const Tri& tri : tris) {
        if (use_clip_y && tri.v0.y > clip_y_max && tri.v1.y > clip_y_max && tri.v2.y > clip_y_max) {
            continue;
        }
        float x0, y0, z0, x1, y1, z1, x2, y2, z2;
        if (!project(tri.v0, x0, y0, z0)) continue;
        if (!project(tri.v1, x1, y1, z1)) continue;
        if (!project(tri.v2, x2, y2, z2)) continue;

        float area = edge_fn(x0, y0, x1, y1, x2, y2);
        if (std::fabs(area) < 1e-4f) continue;

        int min_x = std::max(0, static_cast<int>(std::floor(std::min({x0, x1, x2}))));
        int max_x = std::min(W - 1, static_cast<int>(std::ceil(std::max({x0, x1, x2}))));
        int min_y = std::max(0, static_cast<int>(std::floor(std::min({y0, y1, y2}))));
        int max_y = std::min(H - 1, static_cast<int>(std::ceil(std::max({y0, y1, y2}))));
        if (min_x > max_x || min_y > max_y) continue;

        float inv_area = 1.0f / area;
        float iz0 = 1.0f / z0, iz1 = 1.0f / z1, iz2 = 1.0f / z2;
        Vec3 w0_z = tri.v0 * iz0, w1_z = tri.v1 * iz1, w2_z = tri.v2 * iz2;

        for (int py = min_y; py <= max_y; ++py) {
            float cy_p = static_cast<float>(py) + 0.5f;
            for (int px = min_x; px <= max_x; ++px) {
                float cx_p = static_cast<float>(px) + 0.5f;
                float b0 = edge_fn(x1, y1, x2, y2, cx_p, cy_p) * inv_area;
                float b1 = edge_fn(x2, y2, x0, y0, cx_p, cy_p) * inv_area;
                float b2 = edge_fn(x0, y0, x1, y1, cx_p, cy_p) * inv_area;
                if (b0 < -1e-5f || b1 < -1e-5f || b2 < -1e-5f) continue;

                float iz = b0 * iz0 + b1 * iz1 + b2 * iz2;
                if (iz <= 1e-6f) continue;
                float zc = 1.0f / iz;
                size_t idx = static_cast<size_t>(py) * W + px;
                if (zc >= zbuf[idx]) continue;

                Vec3 wp = (w0_z * b0 + w1_z * b1 + w2_z * b2) * zc;
                if (use_clip_y && wp.y > clip_y_max) continue;

                zbuf[idx] = zc;
                idbuf[idx] = tri.part_id;

                Vec3 V = normalize(eye - wp);
                Vec3 N = tri.n;
                bool backface = (dot(N, V) < 0.0f);
                if (backface) N = N * -1.0f;
                nbuf[idx] = N;

                float diff1 = std::max(0.0f, dot(N, L1));
                float diff2 = std::max(0.0f, dot(N, L2));
                float diff3 = std::max(0.0f, dot(N, L3));
                Vec3 H1 = normalize(L1 + V);
                float spec1 = std::pow(std::max(0.0f, dot(N, H1)), 38.0f);

                float shade = 0.24f + 0.68f * diff1 + 0.26f * diff2 + 0.14f * diff3;
                if (backface) shade *= 0.78f;

                Vec3 base = tri.albedo;
                if (backface && use_clip_y) {
                    // Subtle warm steel inner cavity tint when clipped
                    base = {base.x * 0.80f + 0.10f, base.y * 0.75f + 0.05f, base.z * 0.75f + 0.04f};
                }
                Vec3 lit = base * shade + Vec3{0.26f, 0.26f, 0.28f} * spec1;
                cbuf[idx] = {
                    std::min(1.0f, std::max(0.0f, lit.x)),
                    std::min(1.0f, std::max(0.0f, lit.y)),
                    std::min(1.0f, std::max(0.0f, lit.z))
                };
            }
        }
    }

    // Screen-space CAD silhouette & crease edge pass
    std::vector<Vec3> final_buf = cbuf;
    const Vec3 edge_col{0.07f, 0.11f, 0.17f};
    for (int y = 0; y < H - 1; ++y) {
        for (int x = 0; x < W - 1; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            int id0 = idbuf[i];
            if (id0 == 0 && idbuf[i + 1] == 0 && idbuf[i + W] == 0) continue;

            float z0 = zbuf[i];
            Vec3 n0 = nbuf[i];
            bool sil = (id0 != idbuf[i + 1]) || (id0 != idbuf[i + W]);
            bool zjump = (id0 > 0 && idbuf[i + 1] > 0 && std::fabs(z0 - zbuf[i + 1]) > 0.016f * z0) ||
                         (id0 > 0 && idbuf[i + W] > 0 && std::fabs(z0 - zbuf[i + W]) > 0.016f * z0);
            bool crease = (id0 > 0 && idbuf[i + 1] == id0 && dot(n0, nbuf[i + 1]) < 0.87f) ||
                          (id0 > 0 && idbuf[i + W] == id0 && dot(n0, nbuf[i + W]) < 0.87f);

            float alpha = 0.0f;
            if (sil || zjump) alpha = 0.62f;
            else if (crease) alpha = 0.34f;
            if (alpha > 0.0f) {
                Vec3 c = cbuf[i];
                final_buf[i] = c * (1.0f - alpha) + edge_col * alpha;
            }
        }
    }

    std::ofstream ofs(out_path, std::ios::binary);
    if (!ofs) {
        std::fprintf(stderr, "ERROR: Failed to write PPM: %s\n", out_path.c_str());
        return 1;
    }
    ofs << "P6\n" << W << " " << H << "\n255\n";
    std::vector<uint8_t> bytes(N * 3);
    for (size_t i = 0; i < N; ++i) {
        bytes[i * 3 + 0] = static_cast<uint8_t>(std::lround(final_buf[i].x * 255.0f));
        bytes[i * 3 + 1] = static_cast<uint8_t>(std::lround(final_buf[i].y * 255.0f));
        bytes[i * 3 + 2] = static_cast<uint8_t>(std::lround(final_buf[i].z * 255.0f));
    }
    ofs.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    std::printf("Rasterized %zu triangles -> %s (%dx%d)\n", tris.size(), out_path.c_str(), W, H);
    return 0;
}
