// Zero-dependency C++23 Off-Heap HNSW Approximate Nearest Neighbor Vector Search Engine
// Compiled directly to a standalone, zero-libc/zero-libstdc++ Linux .so by `ftlc-plugins -shared`!

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

__import("VectorModels.cs");

// Configure C# namespace & native library name
struct [[dotnet::interop]] [[dotnet::namespace("VectorSearch.Interop")]] [[dotnet::library("vectorindex")]] SearchConfig {
    std::int32_t dim;
    std::int32_t m;
    std::int32_t ef_construction;
    std::int32_t ef_search;
};

namespace {

inline float dot_f32(const float* a, const float* b, int dim) {
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    int i = 0;
    for (; i + 4 <= dim; i += 4) {
        s0 += a[i + 0] * b[i + 0];
        s1 += a[i + 1] * b[i + 1];
        s2 += a[i + 2] * b[i + 2];
        s3 += a[i + 3] * b[i + 3];
    }
    float s = (s0 + s1) + (s2 + s3);
    for (; i < dim; ++i) s += a[i] * b[i];
    return s;
}

inline std::uint64_t splitmix64(std::uint64_t& x) {
    x += 0x9e3779b97f4a7c15ULL;
    std::uint64_t z = x;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

struct Cand {
    int node;
    float dist;  // cosine distance = 1 - dot(a, b)
};

}

// Stateful off-heap HNSW index -> automatically wrapped as C# `public sealed class VectorIndex : IDisposable`!
// Holds 100% of vectors & multi-layer graph edges completely OFF the .NET GC heap.
class [[dotnet::handle]] VectorIndex {
    int dim_ = 0;
    int m_ = 16;
    int m_max0_ = 32;
    int ef_construction_ = 64;
    int entry_point_ = -1;
    int max_level_ = -1;
    float mult_ = 0.0f;
    std::uint64_t rng_ = 0x123456789abcdef0ULL;

    std::vector<float> vectors_;                      // flat contiguous arena: N * dim_
    std::vector<std::int64_t> ids_;                   // external document IDs
    std::vector<int> levels_;                         // max layer per node
    std::vector<std::vector<std::vector<int>>> adj_;  // adj_[node][layer] = neighbor indices

    // Scratch buffers reused across searches/inserts (zero per-query mallocs!)
    mutable std::vector<std::uint32_t> visited_tag_;
    mutable std::uint32_t cur_tag_ = 1;
    mutable std::vector<float> norm_query_;

    const float* _vec_ptr(int node) const { return vectors_.data() + std::size_t(node) * std::size_t(dim_); }

    float _dist_to_query(int node, const float* q) const {
        return 1.0f - dot_f32(_vec_ptr(node), q, dim_);
    }

    int _next_level() {
        double u = double((splitmix64(rng_) >> 11) + 1) * (1.0 / double(1ULL << 53));
        int lvl = static_cast<int>(-std::log(u) * mult_);
        return lvl > 12 ? 12 : lvl;
    }

    void _next_visit_epoch() const {
        ++cur_tag_;
        if (cur_tag_ == 0) {
            std::fill(visited_tag_.begin(), visited_tag_.end(), 0u);
            cur_tag_ = 1;
        }
        if (visited_tag_.size() < ids_.size()) visited_tag_.resize(ids_.size(), 0u);
    }

    // Search a single layer `lc`, returning up to `ef` closest candidates sorted ascending by distance.
    std::vector<Cand> _search_layer(const float* q, int ep, int ef, int lc) const {
        _next_visit_epoch();
        const std::uint32_t tag = cur_tag_;
        visited_tag_[ep] = tag;

        float d_ep = _dist_to_query(ep, q);
        // Min-heap of unexplored candidates (smallest dist on top)
        std::vector<Cand> candidates;
        candidates.reserve(ef * 2);
        candidates.push_back({ep, d_ep});

        // Max-heap of top-ef results (largest dist on top for O(1) worst-element pruning)
        std::vector<Cand> results;
        results.reserve(ef + 1);
        results.push_back({ep, d_ep});

        auto min_cmp = [](const Cand& a, const Cand& b) { return a.dist > b.dist; };
        auto max_cmp = [](const Cand& a, const Cand& b) { return a.dist < b.dist; };

        while (!candidates.empty()) {
            std::pop_heap(candidates.begin(), candidates.end(), min_cmp);
            Cand cur = candidates.back();
            candidates.pop_back();

            float worst = results.front().dist;
            if (cur.dist > worst && static_cast<int>(results.size()) >= ef) break;

            const auto& nbrs = adj_[cur.node][lc];
            for (int nb : nbrs) {
                if (visited_tag_[nb] == tag) continue;
                visited_tag_[nb] = tag;
                float d = _dist_to_query(nb, q);
                if (static_cast<int>(results.size()) < ef || d < results.front().dist) {
                    candidates.push_back({nb, d});
                    std::push_heap(candidates.begin(), candidates.end(), min_cmp);
                    results.push_back({nb, d});
                    std::push_heap(results.begin(), results.end(), max_cmp);
                    if (static_cast<int>(results.size()) > ef) {
                        std::pop_heap(results.begin(), results.end(), max_cmp);
                        results.pop_back();
                    }
                }
            }
        }

        std::sort(results.begin(), results.end(), [](const Cand& a, const Cand& b) { return a.dist < b.dist; });
        return results;
    }

public:
    VectorIndex() = default;

    void configure(std::int32_t dim, std::int32_t m, std::int32_t ef_construction, std::int32_t reserve_count) {
        dim_ = dim;
        m_ = m > 2 ? m : 16;
        m_max0_ = m_ * 2;
        ef_construction_ = ef_construction > m_ ? ef_construction : m_ * 2;
        mult_ = 1.0f / std::log(float(m_));
        entry_point_ = -1;
        max_level_ = -1;
        vectors_.clear();
        ids_.clear();
        levels_.clear();
        adj_.clear();
        if (reserve_count > 0) {
            vectors_.reserve(std::size_t(reserve_count) * std::size_t(dim_));
            ids_.reserve(std::size_t(reserve_count));
            levels_.reserve(std::size_t(reserve_count));
            adj_.reserve(std::size_t(reserve_count));
            visited_tag_.reserve(std::size_t(reserve_count));
        }
        norm_query_.resize(std::size_t(dim_));
    }

    void add(std::int64_t id, const float* vec, std::int32_t count) {
        if (dim_ <= 0 || count < dim_) return;
        const int node = static_cast<int>(ids_.size());
        const int lvl = _next_level();

        // L2-normalize into contiguous off-heap vector arena
        float norm2 = dot_f32(vec, vec, dim_);
        float inv_norm = norm2 > 1e-12f ? (1.0f / std::sqrt(norm2)) : 0.0f;
        std::size_t base = vectors_.size();
        vectors_.resize(base + std::size_t(dim_));
        for (int i = 0; i < dim_; ++i) vectors_[base + i] = vec[i] * inv_norm;

        ids_.push_back(id);
        levels_.push_back(lvl);
        adj_.emplace_back(std::size_t(lvl + 1));

        if (entry_point_ < 0) {
            entry_point_ = node;
            max_level_ = lvl;
            return;
        }

        const float* q = _vec_ptr(node);
        int curr = entry_point_;
        float curr_dist = _dist_to_query(curr, q);

        // Greedy descent on upper layers > lvl
        for (int lc = max_level_; lc > lvl; --lc) {
            bool changed = true;
            while (changed) {
                changed = false;
                for (int nb : adj_[curr][lc]) {
                    float d = _dist_to_query(nb, q);
                    if (d < curr_dist) {
                        curr_dist = d;
                        curr = nb;
                        changed = true;
                    }
                }
            }
        }

        // Connect neighbors on layers min(lvl, max_level_) down to 0
        int top = lvl < max_level_ ? lvl : max_level_;
        for (int lc = top; lc >= 0; --lc) {
            auto found = _search_layer(q, curr, ef_construction_, lc);
            if (!found.empty()) curr = found[0].node;
            int max_conn = lc == 0 ? m_max0_ : m_;
            int take = static_cast<int>(found.size()) < max_conn ? static_cast<int>(found.size()) : max_conn;

            auto& my_nbrs = adj_[node][lc];
            my_nbrs.reserve(max_conn);
            for (int i = 0; i < take; ++i) {
                int nb = found[i].node;
                if (nb == node) continue;
                my_nbrs.push_back(nb);
                auto& back_nbrs = adj_[nb][lc];
                back_nbrs.push_back(node);
                if (static_cast<int>(back_nbrs.size()) > max_conn) {
                    const float* nb_vec = _vec_ptr(nb);
                    std::sort(back_nbrs.begin(), back_nbrs.end(), [&](int a, int b) {
                        return dot_f32(_vec_ptr(a), nb_vec, dim_) > dot_f32(_vec_ptr(b), nb_vec, dim_);
                    });
                    back_nbrs.resize(max_conn);
                }
            }
        }

        if (lvl > max_level_) {
            max_level_ = lvl;
            entry_point_ = node;
        }
    }

    // Zero-allocation HNSW search: writes top-k SearchHit directly into C#'s Span<SearchHit>!
    std::int32_t search(const float* query, std::int32_t query_len, std::int32_t k, std::int32_t ef_search,
                        SearchHit* out_hits, std::int32_t out_count) const {
        if (entry_point_ < 0 || query_len != dim_ || k <= 0 || out_count <= 0) return 0;
        if (k > out_count) k = out_count;
        if (ef_search < k) ef_search = k;

        float norm2 = dot_f32(query, query, dim_);
        float inv_norm = norm2 > 1e-12f ? (1.0f / std::sqrt(norm2)) : 0.0f;
        for (int i = 0; i < dim_; ++i) norm_query_[i] = query[i] * inv_norm;
        const float* q = norm_query_.data();

        int curr = entry_point_;
        float curr_dist = _dist_to_query(curr, q);
        for (int lc = max_level_; lc > 0; --lc) {
            bool changed = true;
            while (changed) {
                changed = false;
                for (int nb : adj_[curr][lc]) {
                    float d = _dist_to_query(nb, q);
                    if (d < curr_dist) {
                        curr_dist = d;
                        curr = nb;
                        changed = true;
                    }
                }
            }
        }

        auto found = _search_layer(q, curr, ef_search, 0);
        int n = static_cast<int>(found.size()) < k ? static_cast<int>(found.size()) : k;
        for (int i = 0; i < n; ++i) {
            out_hits[i] = {ids_[found[i].node], 1.0f - found[i].dist};
        }
        return n;
    }

    // Exact brute-force cosine search (used to verify Recall@K!)
    std::int32_t exact_search(const float* query, std::int32_t query_len, std::int32_t k,
                              SearchHit* out_hits, std::int32_t out_count) const {
        if (ids_.empty() || query_len != dim_ || k <= 0 || out_count <= 0) return 0;
        if (k > out_count) k = out_count;

        float norm2 = dot_f32(query, query, dim_);
        float inv_norm = norm2 > 1e-12f ? (1.0f / std::sqrt(norm2)) : 0.0f;
        for (int i = 0; i < dim_; ++i) norm_query_[i] = query[i] * inv_norm;
        const float* q = norm_query_.data();

        std::vector<Cand> best;
        best.reserve(k + 1);
        auto max_cmp = [](const Cand& a, const Cand& b) { return a.dist < b.dist; };
        const int n_all = static_cast<int>(ids_.size());
        for (int i = 0; i < n_all; ++i) {
            float d = _dist_to_query(i, q);
            if (static_cast<int>(best.size()) < k || d < best.front().dist) {
                best.push_back({i, d});
                std::push_heap(best.begin(), best.end(), max_cmp);
                if (static_cast<int>(best.size()) > k) {
                    std::pop_heap(best.begin(), best.end(), max_cmp);
                    best.pop_back();
                }
            }
        }
        std::sort(best.begin(), best.end(), [](const Cand& a, const Cand& b) { return a.dist < b.dist; });
        int n = static_cast<int>(best.size());
        for (int i = 0; i < n; ++i) out_hits[i] = {ids_[best[i].node], 1.0f - best[i].dist};
        return n;
    }

    IndexStats stats() const {
        std::int64_t bytes = std::int64_t(vectors_.capacity() * sizeof(float) +
                                          ids_.capacity() * sizeof(std::int64_t) +
                                          levels_.capacity() * sizeof(int));
        for (const auto& layers : adj_)
            for (const auto& nbrs : layers) bytes += std::int64_t(nbrs.capacity() * sizeof(int));
        return {static_cast<std::int64_t>(ids_.size()), dim_, bytes, max_level_};
    }
};
