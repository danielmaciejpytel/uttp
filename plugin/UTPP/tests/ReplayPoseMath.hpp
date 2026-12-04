// Shared by the replay pose tests: small vector maths on the replayed pose blocks and the header of the replay output.
#pragma once
#include <cmath>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace replaypose
{
struct V3
{
    double x = 0, y = 0, z = 0;
};
inline V3 Sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 Add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 Mul(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(V3 a) { return std::sqrt(Dot(a, a)); }
struct Q
{
    double x = 0, y = 0, z = 0, w = 1;
};
inline Q QMul(Q a, Q b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline Q QNorm(Q q)
{
    const double l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return l > 1e-12 ? Q{q.x / l, q.y / l, q.z / l, q.w / l} : Q{};
}
inline V3 QRot(Q q, V3 v)
{
    const V3 u{q.x, q.y, q.z};
    const V3 t = Mul(Cross(u, v), 2.0);
    return Add(Add(v, Mul(t, q.w)), Cross(u, t));
}

// model positions of the bones of one pose block (numBones x 7: px py pz qx qy qz qw, local), parents before children
inline std::vector<V3> Fk(const float* aPose, const std::vector<int>& aParents)
{
    const size_t n = aParents.size();
    std::vector<V3> p(n);
    std::vector<Q> q(n);
    for (size_t b = 0; b < n; ++b)
    {
        const float* v = aPose + b * 7;
        const V3 tl{v[0], v[1], v[2]};
        const Q ql = QNorm(Q{v[3], v[4], v[5], v[6]});
        const int par = aParents[b];
        if (par < 0)
            p[b] = tl, q[b] = ql;
        else
            p[b] = Add(p[size_t(par)], QRot(q[size_t(par)], tl)), q[b] = QMul(q[size_t(par)], ql);
    }
    return p;
}

// header of the replay output: meta column names and the bones
struct Header
{
    std::vector<std::string> names, meta;
    std::vector<int> parents;
    size_t metaN = 0;
    int BoneOf(const char* aName) const
    {
        for (size_t b = 0; b < names.size(); ++b)
            if (names[b] == aName)
                return int(b);
        return -1;
    }
    int MetaOf(const char* aName) const
    {
        for (size_t i = 0; i < meta.size(); ++i)
            if (meta[i] == aName)
                return int(i);
        return -1;
    }
    bool ParentsOrdered() const
    {
        bool ordered = true;
        for (size_t b = 0; b < parents.size(); ++b)
            ordered = ordered && parents[b] < int(b);
        return ordered;
    }
};

// aOther(key, rest of the line) gets every line that is neither "meta" nor "bone"
template <class Other>
Header ReadHeader(const std::string& aPath, Other aOther)
{
    Header h;
    std::ifstream txt(aPath);
    for (std::string ln; std::getline(txt, ln);)
    {
        std::istringstream ss(ln);
        std::string k;
        ss >> k;
        if (k == "meta")
        {
            ss >> h.metaN;
            for (std::string m; ss >> m;)
                h.meta.push_back(m);
        }
        else if (k == "bone")
        {
            int idx = 0, par = -1;
            std::string nm;
            ss >> idx >> nm >> par;
            h.names.push_back(nm);
            h.parents.push_back(par);
        }
        else
            aOther(k, ss);
    }
    return h;
}
} // namespace replaypose
