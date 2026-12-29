using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.InteropServices;
using VectorSearch.Interop;
using VectorSearch.Models;

// 1. Verify C# VectorModels.cs matches FTLC C++23 struct layouts byte-for-byte
Native.VerifyImportedLayouts();

bool smokeMode = args.Contains("--smoke");
int N = smokeMode ? 2_000 : 40_000;   // 40k x 384-dim = 61.4 MB raw vectors + HNSW graph!
const int DIM = 384;                  // Standard MiniLM / BGE-small embedding dimension
const int M = 16;
const int EF_BUILD = 48;
const int EF_SEARCH = 64;
const int K = 10;
int QUERIES = smokeMode ? 50 : 1_000;

Console.WriteLine($"=== Off-Heap Vector Search (HNSW): {N:N0} x {DIM}-dim embeddings ({N * (long)DIM * 4 / (1024.0 * 1024.0):F1} MB raw) ===");
Console.WriteLine($"Runtime: {RuntimeInformation.FrameworkDescription} | OS: {RuntimeInformation.OSDescription}");

// Generate clustered synthetic embeddings (realistic RAG structure!)
static float[] MakeClusteredVec(Random rng, float[][] centroids, int idx)
{
    var v = new float[DIM];
    float[] c = centroids[idx % centroids.Length];
    for (int d = 0; d < DIM; d++)
        v[d] = c[d] + (float)(rng.NextDouble() * 0.45 - 0.225);
    return v;
}

var rng = new Random(42);
var centroids = new float[64][];
for (int c = 0; c < centroids.Length; c++)
{
    centroids[c] = new float[DIM];
    for (int d = 0; d < DIM; d++) centroids[c][d] = (float)(rng.NextDouble() * 2.0 - 1.0);
}

var queryVecs = new float[QUERIES][];
for (int q = 0; q < QUERIES; q++) queryVecs[q] = MakeClusteredVec(rng, centroids, q * 13);

static double MeasureGen2PauseMs()
{
    var sw = Stopwatch.StartNew();
    GC.Collect(2, GCCollectionMode.Forced, blocking: true, compacting: true);
    sw.Stop();
    return sw.Elapsed.TotalMilliseconds;
}

// ============================================================================
// PART A: FTLC-DOTNET OFF-HEAP C++23 HNSW (0 MB ON .NET GC HEAP!)
// ============================================================================
GC.Collect(2, GCCollectionMode.Forced, true, true);
long heapBeforeFtlc = GC.GetTotalMemory(true);

using (var nativeIdx = new VectorIndex())
{
    nativeIdx.Configure(DIM, M, EF_BUILD, N);

    // Stream vectors through a single reusable scratch buffer (zero retained managed arrays!)
    var scratch = new float[DIM];
    var buildRng = new Random(12345);
    var sw = Stopwatch.StartNew();
    for (int i = 0; i < N; i++)
    {
        float[] c = centroids[i % centroids.Length];
        for (int d = 0; d < DIM; d++) scratch[d] = c[d] + (float)(buildRng.NextDouble() * 0.45 - 0.225);
        nativeIdx.Add(i, scratch);
    }
    sw.Stop();
    double ftlcBuildSec = sw.Elapsed.TotalSeconds;

    IndexStats st = nativeIdx.Stats();
    long heapAfterFtlc = GC.GetTotalMemory(true);
    double gen2FtlcMs = MeasureGen2PauseMs();

    // Benchmark 1,000 top-10 queries with pre-allocated Span<SearchHit> (0 B GC alloc!)
    var hits = new SearchHit[K];
    var exactHits = new SearchHit[K];
    // Warmup
    for (int q = 0; q < 20; q++) nativeIdx.Search(queryVecs[q], K, EF_SEARCH, hits);

    var latenciesUs = new double[QUERIES];
    long a0 = GC.GetAllocatedBytesForCurrentThread();
    var qsw = Stopwatch.StartNew();
    for (int q = 0; q < QUERIES; q++)
    {
        var t0 = Stopwatch.GetTimestamp();
        int got = nativeIdx.Search(queryVecs[q], K, EF_SEARCH, hits);
        latenciesUs[q] = Stopwatch.GetElapsedTime(t0).TotalMicroseconds;
        if (got != K) throw new Exception("unexpected hit count");
    }
    qsw.Stop();
    long a1 = GC.GetAllocatedBytesForCurrentThread();
    Array.Sort(latenciesUs);

    // Measure Recall@10 against exact brute force on first 40 queries
    int recallChecks = Math.Min(40, QUERIES);
    int matched = 0;
    for (int q = 0; q < recallChecks; q++)
    {
        nativeIdx.Search(queryVecs[q], K, EF_SEARCH, hits);
        nativeIdx.ExactSearch(queryVecs[q], K, exactHits);
        var exactSet = exactHits.Select(h => h.Id).ToHashSet();
        foreach (var h in hits) if (exactSet.Contains(h.Id)) matched++;
    }
    double recall = 100.0 * matched / (recallChecks * K);

    Console.WriteLine();
    Console.WriteLine("--- 1. FTLC-dotnet Off-Heap C++23 HNSW ([[dotnet::handle]] IDisposable) ---");
    Console.WriteLine($"Build time          : {ftlcBuildSec:F2} s ({N / ftlcBuildSec:N0} vecs/s)");
    Console.WriteLine($"Off-heap native RAM : {st.OffHeapBytes / (1024.0 * 1024.0):F1} MB (layers={st.MaxLevel + 1})");
    Console.WriteLine($".NET GC Heap delta  : {(heapAfterFtlc - heapBeforeFtlc) / (1024.0 * 1024.0):F2} MB");
    Console.WriteLine($"Gen 2 GC Pause      : {gen2FtlcMs:F2} ms");
    Console.WriteLine($"Query QPS / p50/p99 : {QUERIES / qsw.Elapsed.TotalSeconds:N0} QPS | p50={latenciesUs[QUERIES / 2]:F0} µs | p99={latenciesUs[(int)(QUERIES * 0.99)]:F0} µs");
    Console.WriteLine($"Per-query GC alloc  : {(a1 - a0) / (double)QUERIES:F1} B/query (total {a1 - a0} B for {QUERIES} queries)");
    Console.WriteLine($"Recall@{K}           : {recall:F1}%");

    if (smokeMode)
    {
        Console.WriteLine($"SMOKE_OK top0=(id={hits[0].Id}, score={hits[0].Score:F4})");
        return;
    }
}

// ============================================================================
// PART B: PURE MANAGED C# HNSW (CLASSIC OBJECT GRAPH ON THE .NET GC HEAP)
// ============================================================================
GC.Collect(2, GCCollectionMode.Forced, true, true);
long heapBeforeCs = GC.GetTotalMemory(true);

var managedIdx = new ManagedHnsw(DIM, M, EF_BUILD, N);
{
    var buildRng = new Random(12345);
    var sw = Stopwatch.StartNew();
    for (int i = 0; i < N; i++)
    {
        var v = new float[DIM];
        float[] c = centroids[i % centroids.Length];
        for (int d = 0; d < DIM; d++) v[d] = c[d] + (float)(buildRng.NextDouble() * 0.45 - 0.225);
        managedIdx.Add(i, v);
    }
    sw.Stop();
    double csBuildSec = sw.Elapsed.TotalSeconds;

    long heapAfterCs = GC.GetTotalMemory(true);
    // Measure Gen 2 GC pause while the managed HNSW graph is alive!
    double gen2CsMs = MeasureGen2PauseMs();
    GC.KeepAlive(managedIdx);

    // Warmup
    for (int q = 0; q < 20; q++) _ = managedIdx.Search(queryVecs[q], K, EF_SEARCH);

    var latenciesUs = new double[QUERIES];
    long a0 = GC.GetAllocatedBytesForCurrentThread();
    var qsw = Stopwatch.StartNew();
    for (int q = 0; q < QUERIES; q++)
    {
        var t0 = Stopwatch.GetTimestamp();
        var res = managedIdx.Search(queryVecs[q], K, EF_SEARCH);
        latenciesUs[q] = Stopwatch.GetElapsedTime(t0).TotalMicroseconds;
        if (res.Count != K) throw new Exception("unexpected hit count");
    }
    qsw.Stop();
    long a1 = GC.GetAllocatedBytesForCurrentThread();
    Array.Sort(latenciesUs);
    GC.KeepAlive(managedIdx);

    Console.WriteLine();
    Console.WriteLine("--- 2. Pure Managed C# HNSW (Node objects + float[] + List<int>[] on GC Heap) ---");
    Console.WriteLine($"Build time          : {csBuildSec:F2} s ({N / csBuildSec:N0} vecs/s)");
    Console.WriteLine($".NET GC Heap delta  : {(heapAfterCs - heapBeforeCs) / (1024.0 * 1024.0):F2} MB");
    Console.WriteLine($"Gen 2 GC Pause      : {gen2CsMs:F2} ms");
    Console.WriteLine($"Query QPS / p50/p99 : {QUERIES / qsw.Elapsed.TotalSeconds:N0} QPS | p50={latenciesUs[QUERIES / 2]:F0} µs | p99={latenciesUs[(int)(QUERIES * 0.99)]:F0} µs");
    Console.WriteLine($"Per-query GC alloc  : {(a1 - a0) / (double)QUERIES:N0} B/query (total {(a1 - a0) / (1024.0 * 1024.0):F1} MB for {QUERIES} queries)");
}

// Standard managed C# HNSW implementation (identical algorithm to C++23 above)
sealed class ManagedHnsw
{
    private sealed class Node
    {
        public long Id;
        public float[] Vec = null!;
        public List<int>[] Adj = null!;
    }

    private readonly int _dim, _m, _mMax0, _efBuild;
    private readonly float _mult;
    private readonly List<Node> _nodes;
    private int _entry = -1, _maxLevel = -1;
    private ulong _rng = 0x123456789abcdef0UL;
    private uint[] _visitedTag;
    private uint _curTag = 1;

    public ManagedHnsw(int dim, int m, int efBuild, int cap)
    {
        _dim = dim; _m = m; _mMax0 = m * 2; _efBuild = efBuild;
        _mult = 1.0f / MathF.Log(m);
        _nodes = new List<Node>(cap);
        _visitedTag = new uint[cap];
    }

    private static float Dot(float[] a, float[] b)
    {
        int i = 0, w = Vector<float>.Count;
        var acc = Vector<float>.Zero;
        for (; i <= a.Length - w; i += w) acc += new Vector<float>(a, i) * new Vector<float>(b, i);
        float s = Vector.Sum(acc);
        for (; i < a.Length; i++) s += a[i] * b[i];
        return s;
    }

    private static float[] Normalize(float[] v)
    {
        float inv = 1.0f / MathF.Sqrt(MathF.Max(Dot(v, v), 1e-12f));
        var o = new float[v.Length];
        for (int i = 0; i < v.Length; i++) o[i] = v[i] * inv;
        return o;
    }

    private int NextLevel()
    {
        _rng += 0x9e3779b97f4a7c15UL;
        ulong z = _rng;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9UL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebUL;
        z ^= z >> 31;
        double u = ((z >> 11) + 1) * (1.0 / (1UL << 53));
        return Math.Min(12, (int)(-Math.Log(u) * _mult));
    }

    private List<(int node, float dist)> SearchLayer(float[] q, int ep, int ef, int lc)
    {
        if (++_curTag == 0) { Array.Clear(_visitedTag); _curTag = 1; }
        if (_visitedTag.Length < _nodes.Count) Array.Resize(ref _visitedTag, _nodes.Count * 2);
        uint tag = _curTag;
        _visitedTag[ep] = tag;

        float dEp = 1.0f - Dot(_nodes[ep].Vec, q);
        var cands = new PriorityQueue<(int node, float dist), float>();
        var res = new PriorityQueue<(int node, float dist), float>();
        cands.Enqueue((ep, dEp), dEp);
        res.Enqueue((ep, dEp), -dEp);

        while (cands.Count > 0)
        {
            var cur = cands.Dequeue();
            if (cur.dist > res.Peek().dist && res.Count >= ef) break;
            foreach (int nb in _nodes[cur.node].Adj[lc])
            {
                if (_visitedTag[nb] == tag) continue;
                _visitedTag[nb] = tag;
                float d = 1.0f - Dot(_nodes[nb].Vec, q);
                if (res.Count < ef || d < res.Peek().dist)
                {
                    cands.Enqueue((nb, d), d);
                    res.Enqueue((nb, d), -d);
                    if (res.Count > ef) res.Dequeue();
                }
            }
        }
        var list = new List<(int node, float dist)>(res.Count);
        while (res.Count > 0) list.Add(res.Dequeue());
        list.Sort((a, b) => a.dist.CompareTo(b.dist));
        return list;
    }

    public void Add(long id, float[] vec)
    {
        int idx = _nodes.Count;
        int lvl = NextLevel();
        var adj = new List<int>[lvl + 1];
        for (int i = 0; i <= lvl; i++) adj[i] = new List<int>(i == 0 ? _mMax0 : _m);
        var nvec = Normalize(vec);
        _nodes.Add(new Node { Id = id, Vec = nvec, Adj = adj });
        if (_entry < 0) { _entry = idx; _maxLevel = lvl; return; }

        int curr = _entry;
        float currDist = 1.0f - Dot(_nodes[curr].Vec, nvec);
        for (int lc = _maxLevel; lc > lvl; lc--)
        {
            bool changed = true;
            while (changed)
            {
                changed = false;
                foreach (int nb in _nodes[curr].Adj[lc])
                {
                    float d = 1.0f - Dot(_nodes[nb].Vec, nvec);
                    if (d < currDist) { currDist = d; curr = nb; changed = true; }
                }
            }
        }

        for (int lc = Math.Min(lvl, _maxLevel); lc >= 0; lc--)
        {
            var found = SearchLayer(nvec, curr, _efBuild, lc);
            if (found.Count > 0) curr = found[0].node;
            int maxConn = lc == 0 ? _mMax0 : _m;
            int take = Math.Min(found.Count, maxConn);
            for (int i = 0; i < take; i++)
            {
                int nb = found[i].node;
                if (nb == idx) continue;
                adj[lc].Add(nb);
                var back = _nodes[nb].Adj[lc];
                back.Add(idx);
                if (back.Count > maxConn)
                {
                    float[] nbv = _nodes[nb].Vec;
                    back.Sort((a, b) => Dot(_nodes[b].Vec, nbv).CompareTo(Dot(_nodes[a].Vec, nbv)));
                    back.RemoveRange(maxConn, back.Count - maxConn);
                }
            }
        }
        if (lvl > _maxLevel) { _maxLevel = lvl; _entry = idx; }
    }

    public List<SearchHit> Search(float[] query, int k, int ef)
    {
        var q = Normalize(query);
        int curr = _entry;
        float currDist = 1.0f - Dot(_nodes[curr].Vec, q);
        for (int lc = _maxLevel; lc > 0; lc--)
        {
            bool changed = true;
            while (changed)
            {
                changed = false;
                foreach (int nb in _nodes[curr].Adj[lc])
                {
                    float d = 1.0f - Dot(_nodes[nb].Vec, q);
                    if (d < currDist) { currDist = d; curr = nb; changed = true; }
                }
            }
        }
        var found = SearchLayer(q, curr, Math.Max(ef, k), 0);
        int take = Math.Min(k, found.Count);
        var outList = new List<SearchHit>(take);
        for (int i = 0; i < take; i++) outList.Add(new SearchHit { Id = _nodes[found[i].node].Id, Score = 1.0f - found[i].dist });
        return outList;
    }
}
