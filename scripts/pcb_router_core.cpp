#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <vector>

namespace {

inline double point_to_seg_dist_sq(double px, double py, double x0, double y0, double x1, double y1) {
    double dx = x1 - x0;
    double dy = y1 - y0;
    double l2 = dx * dx + dy * dy;
    if (l2 <= 1e-12) {
        double ex = px - x0, ey = py - y0;
        return ex * ex + ey * ey;
    }
    double t = ((px - x0) * dx + (py - y0) * dy) / l2;
    if (t < 0.0) t = 0.0;
    else if (t > 1.0) t = 1.0;
    double rx = px - (x0 + t * dx);
    double ry = py - (y0 + t * dy);
    return rx * rx + ry * ry;
}

inline double point_to_seg_dist(double px, double py, double x0, double y0, double x1, double y1) {
    return std::sqrt(point_to_seg_dist_sq(px, py, x0, y0, x1, y1));
}

inline double seg_to_rect_dist(double x0, double y0, double x1, double y1,
                               double cx, double cy, double w, double h) {
    double hw = w * 0.5, hh = h * 0.5;
    double rx0 = cx - hw, rx1 = cx + hw;
    double ry0 = cy - hh, ry1 = cy + hh;

    auto pt_box = [&](double qx, double qy) -> double {
        double dx = std::max({rx0 - qx, 0.0, qx - rx1});
        double dy = std::max({ry0 - qy, 0.0, qy - ry1});
        return std::hypot(dx, dy);
    };

    double dx = x1 - x0, dy = y1 - y0;
    double p[4] = {-dx, dx, -dy, dy};
    double q[4] = {x0 - rx0, rx1 - x0, y0 - ry0, ry1 - y0};
    double u1 = 0.0, u2 = 1.0;
    bool hit = true;
    for (int i = 0; i < 4; ++i) {
        if (std::abs(p[i]) < 1e-12) {
            if (q[i] < 0.0) { hit = false; break; }
        } else {
            double t = q[i] / p[i];
            if (p[i] < 0.0) {
                if (t > u2) { hit = false; break; }
                if (t > u1) u1 = t;
            } else {
                if (t < u1) { hit = false; break; }
                if (t < u2) u2 = t;
            }
        }
    }
    if (hit && u1 <= u2) return 0.0;

    double best = std::min(pt_box(x0, y0), pt_box(x1, y1));
    if (std::abs(dx) > 1e-9) {
        for (double bx : {rx0, rx1}) {
            double t = (bx - x0) / dx;
            if (t > 0.0 && t < 1.0) best = std::min(best, pt_box(x0 + t * dx, y0 + t * dy));
        }
    }
    if (std::abs(dy) > 1e-9) {
        for (double by : {ry0, ry1}) {
            double t = (by - y0) / dy;
            if (t > 0.0 && t < 1.0) best = std::min(best, pt_box(x0 + t * dx, y0 + t * dy));
        }
    }
    return best;
}

inline double seg_to_seg_dist(double a0x, double a0y, double a1x, double a1y,
                              double b0x, double b0y, double b1x, double b1y) {
    if (!(std::max(a0x, a1x) < std::min(b0x, b1x) || std::max(b0x, b1x) < std::min(a0x, a1x) ||
          std::max(a0y, a1y) < std::min(b0y, b1y) || std::max(b0y, b1y) < std::min(a0y, a1y))) {
        double d1 = (b1x - b0x) * (a0y - b0y) - (b1y - b0y) * (a0x - b0x);
        double d2 = (b1x - b0x) * (a1y - b0y) - (b1y - b0y) * (a1x - b0x);
        double d3 = (a1x - a0x) * (b0y - a0y) - (a1y - a0y) * (b0x - a0x);
        double d4 = (a1x - a0x) * (b1y - a0y) - (a1y - a0y) * (b1x - a0x);
        if (((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) &&
            ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))) {
            return 0.0;
        }
    }
    return std::min({
        point_to_seg_dist(a0x, a0y, b0x, b0y, b1x, b1y),
        point_to_seg_dist(a1x, a1y, b0x, b0y, b1x, b1y),
        point_to_seg_dist(b0x, b0y, a0x, a0y, a1x, a1y),
        point_to_seg_dist(b1x, b1y, a0x, a0y, a1x, a1y)
    });
}

struct HeapNode {
    double f;
    double g;
    int32_t k;
    bool operator>(const HeapNode& o) const {
        return f > o.f;
    }
};

} // namespace

extern "C" {

void rasterize_blocked(
    int32_t nx, int32_t ny, double step, double edge_margin,
    double trace_w, double clearance, double via_size,
    // Pads
    int32_t n_pads,
    const double* p_x, const double* p_y, const double* p_w, const double* p_h,
    const uint8_t* p_is_foreign, const uint8_t* p_is_smd, const uint8_t* p_is_npth,
    const uint8_t* p_lmask, // bit0 = F.Cu, bit1 = B.Cu
    const uint8_t* p_is_fine, const uint8_t* p_skip_halo,
    const double* p_ux, const double* p_uy,
    // Foreign tracks
    int32_t n_tracks,
    const double* t_x0, const double* t_y0, const double* t_x1, const double* t_y1,
    const double* t_w, const uint8_t* t_lyr,
    // Foreign vias
    int32_t n_vias,
    const double* v_x, const double* v_y, const double* v_sz,
    // Outputs
    uint8_t* blk0, uint8_t* blk1, uint8_t* via_blk
) {
    const int32_t n = nx * ny;
    std::fill(blk0, blk0 + n, 0);
    std::fill(blk1, blk1 + n, 0);
    std::fill(via_blk, via_blk + n, 0);

    const double eff_clr = std::max(0.132, clearance) + step * 0.25;
    const double r_extra = eff_clr + trace_w * 0.5;
    const double v_extra = eff_clr + via_size * 0.5;
    const double r_extra_sq = r_extra * r_extra;
    const double v_extra_sq = v_extra * v_extra;

    const int32_t em_cells = static_cast<int32_t>(std::ceil((edge_margin + trace_w * 0.5 + 0.04) / step));
    const int32_t em_via = static_cast<int32_t>(std::ceil((edge_margin + via_size * 0.5 + 0.06) / step));

    for (int32_t iy = 0; iy < ny; ++iy) {
        const int32_t base = iy * nx;
        if (iy < em_cells || iy >= ny - em_cells) {
            std::fill(blk0 + base, blk0 + base + nx, 1);
            std::fill(blk1 + base, blk1 + base + nx, 1);
        } else {
            for (int32_t ix = 0; ix < em_cells; ++ix) {
                blk0[base + ix] = blk1[base + ix] = 1;
                blk0[base + nx - 1 - ix] = blk1[base + nx - 1 - ix] = 1;
            }
        }
        if (iy < em_via || iy >= ny - em_via) {
            std::fill(via_blk + base, via_blk + base + nx, 1);
        } else {
            for (int32_t ix = 0; ix < em_via; ++ix) {
                via_blk[base + ix] = via_blk[base + nx - 1 - ix] = 1;
            }
        }
    }

    // Pads
    for (int32_t i = 0; i < n_pads; ++i) {
        const double px = p_x[i], py = p_y[i], pw = p_w[i], ph = p_h[i];
        const double hpw = pw * 0.5, hph = ph * 0.5;
        if (!p_is_foreign[i]) {
            if (p_is_smd[i] && pw * ph < 2.2) {
                const double hw = hpw + 0.16, hh = hph + 0.16;
                int32_t ix0 = std::max(0, (int32_t)std::floor((px - hw) / step));
                int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((px + hw) / step));
                int32_t iy0 = std::max(0, (int32_t)std::floor((py - hh) / step));
                int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((py + hh) / step));
                for (int32_t iy = iy0; iy <= iy1; ++iy) {
                    int32_t base = iy * nx;
                    for (int32_t ix = ix0; ix <= ix1; ++ix) via_blk[base + ix] = 1;
                }
            }
            continue;
        }

        const uint8_t lmask = p_lmask[i];
        {
            const double hw = hpw + r_extra, hh = hph + r_extra;
            int32_t ix0 = std::max(0, (int32_t)std::floor((px - hw) / step));
            int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((px + hw) / step));
            int32_t iy0 = std::max(0, (int32_t)std::floor((py - hh) / step));
            int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((py + hh) / step));
            for (int32_t iy = iy0; iy <= iy1; ++iy) {
                double dy = std::max(std::abs(iy * step - py) - hph, 0.0);
                double dy2 = dy * dy;
                int32_t base = iy * nx;
                for (int32_t ix = ix0; ix <= ix1; ++ix) {
                    double dx = std::max(std::abs(ix * step - px) - hpw, 0.0);
                    if (dx * dx + dy2 < r_extra_sq) {
                        if (lmask & 1) blk0[base + ix] = 1;
                        if (lmask & 2) blk1[base + ix] = 1;
                    }
                }
            }
        }
        {
            const double hw = hpw + v_extra, hh = hph + v_extra;
            int32_t ix0 = std::max(0, (int32_t)std::floor((px - hw) / step));
            int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((px + hw) / step));
            int32_t iy0 = std::max(0, (int32_t)std::floor((py - hh) / step));
            int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((py + hh) / step));
            for (int32_t iy = iy0; iy <= iy1; ++iy) {
                double dy = std::max(std::abs(iy * step - py) - hph, 0.0);
                double dy2 = dy * dy;
                int32_t base = iy * nx;
                for (int32_t ix = ix0; ix <= ix1; ++ix) {
                    double dx = std::max(std::abs(ix * step - px) - hpw, 0.0);
                    if (dx * dx + dy2 < v_extra_sq) {
                        via_blk[base + ix] = 1;
                    }
                }
            }
        }

        // Stage 1 deterministic fanout commits explicit breakout copper before A*,
        // so real foreign tracks/pads provide exact Euclidean clearance here.
    }

    // Foreign tracks (tight bbox along actual segment — exact Euclidean distance)
    for (int32_t i = 0; i < n_tracks; ++i) {
        const double x0 = t_x0[i], y0 = t_y0[i], x1 = t_x1[i], y1 = t_y1[i], tw = t_w[i];
        uint8_t* b_lyr = (t_lyr[i] == 0) ? blk0 : blk1;
        const double pad_r = tw * 0.5 + r_extra;
        const double via_r = tw * 0.5 + v_extra;
        const double pad_r_sq = pad_r * pad_r;
        const double via_r_sq = via_r * via_r;
        const double max_r = std::max(pad_r, via_r);
        int32_t ix0 = std::max(0, (int32_t)std::floor((std::min(x0, x1) - max_r) / step));
        int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((std::max(x0, x1) + max_r) / step));
        int32_t iy0 = std::max(0, (int32_t)std::floor((std::min(y0, y1) - max_r) / step));
        int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((std::max(y0, y1) + max_r) / step));
        for (int32_t iy = iy0; iy <= iy1; ++iy) {
            const double wy = iy * step;
            const int32_t base = iy * nx;
            for (int32_t ix = ix0; ix <= ix1; ++ix) {
                double d2 = point_to_seg_dist_sq(ix * step, wy, x0, y0, x1, y1);
                if (d2 < pad_r_sq) b_lyr[base + ix] = 1;
                if (d2 < via_r_sq) via_blk[base + ix] = 1;
            }
        }
    }

    // Foreign vias
    for (int32_t i = 0; i < n_vias; ++i) {
        const double vx = v_x[i], vy = v_y[i], vr = v_sz[i] * 0.5;
        const double pad_r = vr + r_extra;
        const double via_r = vr + v_extra;
        const double pad_r_sq = pad_r * pad_r;
        const double via_r_sq = via_r * via_r;
        const double max_r = std::max(pad_r, via_r);
        int32_t ix0 = std::max(0, (int32_t)std::floor((vx - max_r) / step));
        int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((vx + max_r) / step));
        int32_t iy0 = std::max(0, (int32_t)std::floor((vy - max_r) / step));
        int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((vy + max_r) / step));
        for (int32_t iy = iy0; iy <= iy1; ++iy) {
            const double dy = iy * step - vy;
            const double dy2 = dy * dy;
            const int32_t base = iy * nx;
            for (int32_t ix = ix0; ix <= ix1; ++ix) {
                double dx = ix * step - vx;
                double d2 = dx * dx + dy2;
                if (d2 < pad_r_sq) {
                    blk0[base + ix] = 1;
                    blk1[base + ix] = 1;
                }
                if (d2 < via_r_sq) {
                    via_blk[base + ix] = 1;
                }
            }
        }
    }
}

int32_t astar_search(
    int32_t nx, int32_t ny,
    int32_t sk, const uint8_t* is_target,
    int32_t tx_g, int32_t ty_g,
    const uint8_t* blk0, const uint8_t* blk1, const uint8_t* via_blk,
    const uint16_t* congestion,
    int32_t prefer_layer,
    int32_t x0_lim, int32_t x1_lim, int32_t y0_lim, int32_t y1_lim,
    int32_t max_iters, double h_weight, double via_cost,
    int32_t* out_path, int32_t max_path_len
) {
    const int32_t layer_stride = nx * ny;
    const int32_t total_nodes = 2 * layer_stride;

    static std::vector<double> g_arr;
    static std::vector<int32_t> parent;
    static std::vector<uint32_t> stamp;
    static uint32_t gen = 0;

    if ((int32_t)g_arr.size() < total_nodes) {
        g_arr.assign(total_nodes, 0.0);
        parent.assign(total_nodes, -1);
        stamp.assign(total_nodes, 0);
    }
    ++gen;
    if (gen == 0) {
        std::fill(stamp.begin(), stamp.end(), 0);
        gen = 1;
    }

    static const int8_t dx_arr[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int8_t dy_arr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const double sc_arr[8] = {1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356};

    std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>> pq;
    stamp[sk] = gen;
    g_arr[sk] = 0.0;
    parent[sk] = -1;
    int32_t s_rem = (sk < layer_stride) ? sk : (sk - layer_stride);
    double h0 = std::abs(tx_g - (s_rem % nx)) + std::abs(ty_g - (s_rem / nx));
    pq.push({h0 * h_weight, 0.0, sk});

    int32_t iters = 0;
    int32_t found = -1;
    while (!pq.empty() && iters < max_iters) {
        ++iters;
        HeapNode cur = pq.top();
        pq.pop();
        if (stamp[cur.k] == gen && cur.g > g_arr[cur.k] + 1e-6) continue;
        if (is_target[cur.k]) {
            found = cur.k;
            break;
        }

        const int32_t cl = (cur.k < layer_stride) ? 0 : 1;
        const int32_t rem = (cl == 0) ? cur.k : (cur.k - layer_stride);
        const int32_t cx = rem % nx;
        const int32_t cy = rem / nx;
        const double l_pen = (cl == prefer_layer) ? 0.0 : 0.14;
        const uint8_t* b_cur = (cl == 0) ? blk0 : blk1;
        const int32_t base_off = (cl == 0) ? 0 : layer_stride;

        for (int dir = 0; dir < 8; ++dir) {
            const int32_t dx = dx_arr[dir];
            const int32_t dy = dy_arr[dir];
            const int32_t nx_ = cx + dx;
            const int32_t ny_ = cy + dy;
            if (nx_ < x0_lim || nx_ > x1_lim || ny_ < y0_lim || ny_ > y1_lim) continue;
            const int32_t c_idx = ny_ * nx + nx_;
            if (b_cur[c_idx]) continue;
            if (dx != 0 && dy != 0) {
                if (b_cur[cy * nx + nx_] || b_cur[ny_ * nx + cx]) continue;
            }
            const double dir_bias = ((cl == 0 && dy != 0 && dx == 0) || (cl == 1 && dx != 0 && dy == 0)) ? 0.65 : 0.0;
            const double cong = congestion ? (0.05 * congestion[c_idx]) : 0.0;
            const int32_t nk = base_off + c_idx;
            const double ng = cur.g + sc_arr[dir] * (1.0 + l_pen + dir_bias) + cong;
            if (stamp[nk] != gen || ng < g_arr[nk]) {
                stamp[nk] = gen;
                g_arr[nk] = ng;
                parent[nk] = cur.k;
                const int32_t adx = std::abs(tx_g - nx_);
                const int32_t ady = std::abs(ty_g - ny_);
                const double h_c = (adx + ady) + (0.41421356 - 1.0) * std::min(adx, ady);
                pq.push({ng + h_c * h_weight, ng, nk});
            }
        }

        const int32_t c_idx = cy * nx + cx;
        if (!via_blk[c_idx]) {
            const int32_t ol = 1 - cl;
            const uint8_t* b_oth = (ol == 0) ? blk0 : blk1;
            if (!b_oth[c_idx]) {
                const int32_t nk = ((ol == 0) ? 0 : layer_stride) + c_idx;
                const double cong = congestion ? (0.10 * congestion[c_idx]) : 0.0;
                const double ng = cur.g + via_cost + cong;
                if (stamp[nk] != gen || ng < g_arr[nk]) {
                    stamp[nk] = gen;
                    g_arr[nk] = ng;
                    parent[nk] = cur.k;
                    const int32_t adx = std::abs(tx_g - cx);
                    const int32_t ady = std::abs(ty_g - cy);
                    const double h_c = (adx + ady) + (0.41421356 - 1.0) * std::min(adx, ady);
                    pq.push({ng + h_c * h_weight, ng, nk});
                }
            }
        }
    }

    if (found < 0) return 0;

    int32_t len = 0;
    int32_t cur = found;
    while (cur >= 0) {
        if (len >= max_path_len) return -1;
        out_path[len++] = cur;
        if (cur == sk) break;
        cur = parent[cur];
    }
    std::reverse(out_path, out_path + len);
    return len;
}

int32_t check_seg_clear(
    double bw, double bh, double edge_margin,
    int32_t lyr, double x0, double y0, double x1, double y1,
    double trace_w, double min_clr,
    int32_t n_pads, const double* p_x, const double* p_y, const double* p_w, const double* p_h,
    const uint8_t* p_is_foreign, const uint8_t* p_is_npth, const uint8_t* p_lmask,
    int32_t n_tracks, const double* t_x0, const double* t_y0, const double* t_x1, const double* t_y1,
    const double* t_w, const uint8_t* t_lyr,
    int32_t n_vias, const double* v_x, const double* v_y, const double* v_sz
) {
    const double em = edge_margin * 0.5;
    if (std::min(x0, x1) < em || std::max(x0, x1) > bw - em ||
        std::min(y0, y1) < em || std::max(y0, y1) > bh - em) {
        return 0;
    }
    const double hw_tr = trace_w * 0.5;
    const uint8_t bit = (lyr == 0) ? 1 : 2;
    for (int32_t i = 0; i < n_pads; ++i) {
        if (!p_is_foreign[i] && !p_is_npth[i]) continue;
        if (!(p_lmask[i] & bit) && !p_is_npth[i]) continue;
        double d = seg_to_rect_dist(x0, y0, x1, y1, p_x[i], p_y[i], p_w[i], p_h[i]) - hw_tr;
        if (d < min_clr) return 0;
    }
    for (int32_t i = 0; i < n_tracks; ++i) {
        if (t_lyr[i] != lyr) continue;
        double d = seg_to_seg_dist(x0, y0, x1, y1, t_x0[i], t_y0[i], t_x1[i], t_y1[i]) - (trace_w + t_w[i]) * 0.5;
        if (d < min_clr) return 0;
    }
    for (int32_t i = 0; i < n_vias; ++i) {
        double d = point_to_seg_dist(v_x[i], v_y[i], x0, y0, x1, y1) - v_sz[i] * 0.5 - hw_tr;
        if (d < min_clr) return 0;
    }
    return 1;
}

void rasterize_soft_tracks(
    int32_t nx, int32_t ny, double step,
    double trace_w, double clearance, double via_size,
    int32_t n_tracks,
    const double* t_x0, const double* t_y0, const double* t_x1, const double* t_y1,
    const double* t_w, const uint8_t* t_lyr,
    int32_t n_vias,
    const double* v_x, const double* v_y, const double* v_sz,
    uint16_t* soft0, uint16_t* soft1, uint16_t* soft_via
) {
    const int32_t n = nx * ny;
    std::fill(soft0, soft0 + n, 0);
    std::fill(soft1, soft1 + n, 0);
    std::fill(soft_via, soft_via + n, 0);

    const double eff_clr = std::max(0.132, clearance) + step * 0.25;
    const double r_extra = eff_clr + trace_w * 0.5;
    const double v_extra = eff_clr + via_size * 0.5;

    auto add_cap = [](uint16_t& dst, uint16_t amt) {
        uint32_t sum = static_cast<uint32_t>(dst) + static_cast<uint32_t>(amt);
        dst = static_cast<uint16_t>(sum > 30000U ? 30000U : sum);
    };

    for (int32_t i = 0; i < n_tracks; ++i) {
        const double x0 = t_x0[i], y0 = t_y0[i], x1 = t_x1[i], y1 = t_y1[i], tw = t_w[i];
        uint16_t* s_lyr = (t_lyr[i] == 0) ? soft0 : soft1;
        const double pad_r = tw * 0.5 + r_extra;
        const double via_r = tw * 0.5 + v_extra;
        const double pad_r_sq = pad_r * pad_r;
        const double via_r_sq = via_r * via_r;
        const double max_r = std::max(pad_r, via_r);
        int32_t ix0 = std::max(0, (int32_t)std::floor((std::min(x0, x1) - max_r) / step));
        int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((std::max(x0, x1) + max_r) / step));
        int32_t iy0 = std::max(0, (int32_t)std::floor((std::min(y0, y1) - max_r) / step));
        int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((std::max(y0, y1) + max_r) / step));
        for (int32_t iy = iy0; iy <= iy1; ++iy) {
            const double wy = iy * step;
            const int32_t base = iy * nx;
            for (int32_t ix = ix0; ix <= ix1; ++ix) {
                double d2 = point_to_seg_dist_sq(ix * step, wy, x0, y0, x1, y1);
                if (d2 < pad_r_sq) add_cap(s_lyr[base + ix], 30);
                if (d2 < via_r_sq) add_cap(soft_via[base + ix], 50);
            }
        }
    }

    for (int32_t i = 0; i < n_vias; ++i) {
        const double vx = v_x[i], vy = v_y[i], vr = v_sz[i] * 0.5;
        const double pad_r = vr + r_extra;
        const double via_r = vr + v_extra;
        const double pad_r_sq = pad_r * pad_r;
        const double via_r_sq = via_r * via_r;
        const double max_r = std::max(pad_r, via_r);
        int32_t ix0 = std::max(0, (int32_t)std::floor((vx - max_r) / step));
        int32_t ix1 = std::min(nx - 1, (int32_t)std::ceil((vx + max_r) / step));
        int32_t iy0 = std::max(0, (int32_t)std::floor((vy - max_r) / step));
        int32_t iy1 = std::min(ny - 1, (int32_t)std::ceil((vy + max_r) / step));
        for (int32_t iy = iy0; iy <= iy1; ++iy) {
            const double dy = iy * step - vy;
            const double dy2 = dy * dy;
            const int32_t base = iy * nx;
            for (int32_t ix = ix0; ix <= ix1; ++ix) {
                double dx = ix * step - vx;
                double d2 = dx * dx + dy2;
                if (d2 < pad_r_sq) {
                    add_cap(soft0[base + ix], 30);
                    add_cap(soft1[base + ix], 30);
                }
                if (d2 < via_r_sq) {
                    add_cap(soft_via[base + ix], 50);
                }
            }
        }
    }
}

int32_t astar_soft_search(
    int32_t nx, int32_t ny,
    int32_t sk, const uint8_t* is_target,
    int32_t tx_g, int32_t ty_g,
    const uint8_t* blk0, const uint8_t* blk1, const uint8_t* via_blk,
    const uint16_t* soft0, const uint16_t* soft1, const uint16_t* soft_via,
    const uint16_t* congestion,
    int32_t prefer_layer,
    int32_t x0_lim, int32_t x1_lim, int32_t y0_lim, int32_t y1_lim,
    int32_t max_iters, double h_weight, double via_cost,
    int32_t* out_path, int32_t max_path_len
) {
    const int32_t layer_stride = nx * ny;
    const int32_t total_nodes = 2 * layer_stride;

    static std::vector<double> g_arr;
    static std::vector<int32_t> parent;
    static std::vector<uint32_t> stamp;
    static uint32_t gen = 0;

    if ((int32_t)g_arr.size() < total_nodes) {
        g_arr.assign(total_nodes, 0.0);
        parent.assign(total_nodes, -1);
        stamp.assign(total_nodes, 0);
    }
    ++gen;
    if (gen == 0) {
        std::fill(stamp.begin(), stamp.end(), 0);
        gen = 1;
    }

    static const int8_t dx_arr[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int8_t dy_arr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const double sc_arr[8] = {1.0, 1.0, 1.0, 1.0, 1.41421356, 1.41421356, 1.41421356, 1.41421356};

    std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>> pq;
    stamp[sk] = gen;
    g_arr[sk] = 0.0;
    parent[sk] = -1;
    int32_t s_rem = (sk < layer_stride) ? sk : (sk - layer_stride);
    double h0 = std::abs(tx_g - (s_rem % nx)) + std::abs(ty_g - (s_rem / nx));
    pq.push({h0 * h_weight, 0.0, sk});

    int32_t iters = 0;
    int32_t found = -1;
    while (!pq.empty() && iters < max_iters) {
        ++iters;
        HeapNode cur = pq.top();
        pq.pop();
        if (stamp[cur.k] == gen && cur.g > g_arr[cur.k] + 1e-6) continue;
        if (is_target[cur.k]) {
            found = cur.k;
            break;
        }

        const int32_t cl = (cur.k < layer_stride) ? 0 : 1;
        const int32_t rem = (cl == 0) ? cur.k : (cur.k - layer_stride);
        const int32_t cx = rem % nx;
        const int32_t cy = rem / nx;
        const double l_pen = (cl == prefer_layer) ? 0.0 : 0.14;
        const uint8_t* b_cur = (cl == 0) ? blk0 : blk1;
        const uint16_t* s_cur = (cl == 0) ? soft0 : soft1;
        const int32_t base_off = (cl == 0) ? 0 : layer_stride;

        for (int dir = 0; dir < 8; ++dir) {
            const int32_t dx = dx_arr[dir];
            const int32_t dy = dy_arr[dir];
            const int32_t nx_ = cx + dx;
            const int32_t ny_ = cy + dy;
            if (nx_ < x0_lim || nx_ > x1_lim || ny_ < y0_lim || ny_ > y1_lim) continue;
            const int32_t c_idx = ny_ * nx + nx_;
            if (b_cur[c_idx]) continue;
            if (dx != 0 && dy != 0) {
                if (b_cur[cy * nx + nx_] || b_cur[ny_ * nx + cx]) continue;
            }
            const double dir_bias = ((cl == 0 && dy != 0 && dx == 0) || (cl == 1 && dx != 0 && dy == 0)) ? 0.65 : 0.0;
            const double cong = congestion ? (0.05 * congestion[c_idx]) : 0.0;
            const double soft_p = s_cur ? static_cast<double>(s_cur[c_idx]) : 0.0;
            const int32_t nk = base_off + c_idx;
            const double ng = cur.g + sc_arr[dir] * (1.0 + l_pen + dir_bias) + cong + soft_p;
            if (stamp[nk] != gen || ng < g_arr[nk]) {
                stamp[nk] = gen;
                g_arr[nk] = ng;
                parent[nk] = cur.k;
                const int32_t adx = std::abs(tx_g - nx_);
                const int32_t ady = std::abs(ty_g - ny_);
                const double h_c = (adx + ady) + (0.41421356 - 1.0) * std::min(adx, ady);
                pq.push({ng + h_c * h_weight, ng, nk});
            }
        }

        const int32_t c_idx = cy * nx + cx;
        if (!via_blk[c_idx]) {
            const int32_t ol = 1 - cl;
            const uint8_t* b_oth = (ol == 0) ? blk0 : blk1;
            if (!b_oth[c_idx]) {
                const int32_t nk = ((ol == 0) ? 0 : layer_stride) + c_idx;
                const double cong = congestion ? (0.10 * congestion[c_idx]) : 0.0;
                const double soft_vp = soft_via ? static_cast<double>(soft_via[c_idx]) : 0.0;
                const double ng = cur.g + via_cost + cong + soft_vp;
                if (stamp[nk] != gen || ng < g_arr[nk]) {
                    stamp[nk] = gen;
                    g_arr[nk] = ng;
                    parent[nk] = cur.k;
                    const int32_t adx = std::abs(tx_g - cx);
                    const int32_t ady = std::abs(ty_g - cy);
                    const double h_c = (adx + ady) + (0.41421356 - 1.0) * std::min(adx, ady);
                    pq.push({ng + h_c * h_weight, ng, nk});
                }
            }
        }
    }

    if (found < 0) return 0;

    int32_t len = 0;
    int32_t cur = found;
    while (cur >= 0) {
        if (len >= max_path_len) return -1;
        out_path[len++] = cur;
        if (cur == sk) break;
        cur = parent[cur];
    }
    std::reverse(out_path, out_path + len);
    return len;
}

} // extern "C"
