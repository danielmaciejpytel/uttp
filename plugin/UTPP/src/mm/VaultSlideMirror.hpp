#pragma once
// Vault slide side (option traversal.slideSide, default "Auto"). Header-only, no RED4ext / Windows types; unit-tested offline
// (tests/VaultSlideMirrorTest.cpp, rest poses of both motion databases).
//
// PROBLEM: a vault the motion layer does not plan is released to the game's own vault animation. The game has one slide clip per
// height / speed / equipped variant and no mirrored variant, so the legs always swing to the same side of V: into a wall beside the
// obstacle, or toward the windshield when V slides over a car hood from one side.
//
// FIX: the wanted leg side is decided once when the vault is released (motion driver, from the obstacle kind, the vehicle's forward axis
// and two lateral probes the script sends with the vault). The side the game's slide really uses is measured on the game's pose (feet
// relative to the hips) during the release. When that measurement is decisive and on the other side, the FK detour shows the mirror
// image of the game's pose across V's sagittal plane for the rest of the release (empty hands only):
//   - pairs are found by name (Left* / Right*, l_* / r_*, *_l_* / *_r_*, *_l / *_r and the same with capitals); a bone without a side
//     token is a centre bone and is reflected in place;
//   - the reflection is measured once on the rest pose, in the frame of the parent of Hips (the root frame): S x = x - 2 (n.x - d) n with
//     n the lateral axis (right -> left over the pairs) and d the plane offset; each bone carries N_i = R_mate_rest^T S R_i_rest, rounded
//     to a signed permutation (det -1). Mirrored model transform of bone i: rotation S R_mate N_i, position S(t_mate);
//   - Root, Trajectory and everything above Hips are not touched; bones the database does not carry (skin helpers) keep their locals
//     and are rebuilt by the skin helper recompute of the same FK call;
//   - fail closed: a sided bone without its mate, a rest pose that is not mirror-symmetric within tolerance, or no Hips -> no mirror.
//   - weight 0..1 with a kFadeSeconds fade in and out (nlerp / lerp of the locals); weight 0 leaves the pose bit-identical.
//   - the arm IK helpers (arm_*_ik*) are not in the database and are not mirrored: with an item in hand the game's hand IK would pull the
//     hands back to the unmirrored side, so the mirror runs with empty hands only.
//
// Runtime glue at the end (namespace rt): the motion driver builds the rig-order mirror (BuildGameOrder: database names and rest pose,
// game parents) and writes the side decision; MotionHost feeds the window and the weight next to the vault shoulder feed; FkHook.cpp
// ApplyMotionMatching runs FkPass right after the seated neck cut.

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

#include "AimOffset.hpp"
#include "GameIntegration.hpp"
#include "Inertializer.hpp"
#include "MMMath.hpp"
#include "VaultTorso.hpp"

namespace utpp::mm::slidemirror
{
inline constexpr uint32_t kMaxBones = 256; // bone slots; the database bones of the player rig sit near the start of the game rig
inline constexpr double kMaxRestAsymmetry = 0.01;  // largest |N - round(N)| accepted
inline constexpr double kMaxRestOffsetM = 0.01;    // largest distance of a reflected rest bone from its mate (m)
inline constexpr float kFadeSeconds = 0.10f;
inline constexpr float kMaxHoldSeconds = 0.50f;    // exit hold while the legs are still out to the side (see rt::Feed)
inline constexpr float kHoldLegLateralM = 0.12f;   // the hold lasts while the measured feet are this far from the hips, sideways
inline constexpr float kStaleSeconds = 0.25f;
inline constexpr float kLegStaleSeconds = 0.10f;
inline constexpr float kLatchLegLateralM = 0.09f; // the measured leg side of the game's slide decides from this distance (feet - hips)
inline constexpr int kDetailVault = 9;

// ------------------------------------------------------------------------------------------------ names

// Side of a bone name: +1 left, -1 right, 0 centre. aMate receives the name of the other side (unchanged for a centre bone).
inline int SideOfName(std::string_view aName, std::string& aMate)
{
    aMate.assign(aName.data(), aName.size());
    auto swapAt = [&](size_t aPos, size_t aLen, std::string_view aWith) { aMate.replace(aPos, aLen, aWith.data(), aWith.size()); };
    if (size_t p = aName.find("Left"); p != std::string_view::npos)
        return swapAt(p, 4, "Right"), 1;
    if (size_t p = aName.find("Right"); p != std::string_view::npos)
        return swapAt(p, 5, "Left"), -1;
    if (size_t p = aName.find("left"); p != std::string_view::npos)
        return swapAt(p, 4, "right"), 1;
    if (size_t p = aName.find("right"); p != std::string_view::npos)
        return swapAt(p, 5, "left"), -1;
    struct Token
    {
        std::string_view l, r;
    };
    static constexpr Token kInner[] = {{"_l_", "_r_"}, {"_L_", "_R_"}};
    for (const Token& t : kInner)
    {
        if (size_t p = aName.find(t.l); p != std::string_view::npos)
            return swapAt(p, 3, t.r), 1;
        if (size_t p = aName.find(t.r); p != std::string_view::npos)
            return swapAt(p, 3, t.l), -1;
    }
    static constexpr Token kPrefix[] = {{"l_", "r_"}, {"L_", "R_"}};
    for (const Token& t : kPrefix)
    {
        if (aName.size() > 2 && aName.substr(0, 2) == t.l)
            return swapAt(0, 2, t.r), 1;
        if (aName.size() > 2 && aName.substr(0, 2) == t.r)
            return swapAt(0, 2, t.l), -1;
    }
    static constexpr Token kSuffix[] = {{"_l", "_r"}, {"_L", "_R"}};
    for (const Token& t : kSuffix)
    {
        if (aName.size() > 2 && aName.substr(aName.size() - 2) == t.l)
            return swapAt(aName.size() - 2, 2, t.r), 1;
        if (aName.size() > 2 && aName.substr(aName.size() - 2) == t.r)
            return swapAt(aName.size() - 2, 2, t.l), -1;
    }
    return 0;
}

// ------------------------------------------------------------------------------------------------ small double math

struct M3
{
    double m[3][3]{};
};
inline M3 Identity3()
{
    M3 r;
    r.m[0][0] = r.m[1][1] = r.m[2][2] = 1.0;
    return r;
}
inline M3 Mul(const M3& a, const M3& b)
{
    M3 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
inline M3 Transpose(const M3& a)
{
    M3 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[j][i];
    return r;
}
struct V3d
{
    double x = 0.0, y = 0.0, z = 0.0;
};
inline V3d Apply3(const M3& a, V3d v)
{
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z, a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}
inline V3d Sub(V3d a, V3d b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3d Add(V3d a, V3d b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3d Scale(V3d a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V3d a, V3d b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline M3 FromQuat(const math::Quat& aQ)
{
    const double x = aQ.x, y = aQ.y, z = aQ.z, w = aQ.w;
    const double n = x * x + y * y + z * z + w * w;
    const double s = n > 0.0 ? 2.0 / n : 0.0;
    M3 r;
    r.m[0][0] = 1.0 - s * (y * y + z * z);
    r.m[0][1] = s * (x * y - z * w);
    r.m[0][2] = s * (x * z + y * w);
    r.m[1][0] = s * (x * y + z * w);
    r.m[1][1] = 1.0 - s * (x * x + z * z);
    r.m[1][2] = s * (y * z - x * w);
    r.m[2][0] = s * (x * z - y * w);
    r.m[2][1] = s * (y * z + x * w);
    r.m[2][2] = 1.0 - s * (x * x + y * y);
    return r;
}
inline math::Quat ToQuat(const M3& a)
{
    const auto& m = a.m;
    const double tr = m[0][0] + m[1][1] + m[2][2];
    double x, y, z, w;
    if (tr > 0.0)
    {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        w = 0.25 * s, x = (m[2][1] - m[1][2]) / s, y = (m[0][2] - m[2][0]) / s, z = (m[1][0] - m[0][1]) / s;
    }
    else if (m[0][0] > m[1][1] && m[0][0] > m[2][2])
    {
        const double s = std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0;
        w = (m[2][1] - m[1][2]) / s, x = 0.25 * s, y = (m[0][1] + m[1][0]) / s, z = (m[0][2] + m[2][0]) / s;
    }
    else if (m[1][1] > m[2][2])
    {
        const double s = std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0;
        w = (m[0][2] - m[2][0]) / s, x = (m[0][1] + m[1][0]) / s, y = 0.25 * s, z = (m[1][2] + m[2][1]) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0;
        w = (m[1][0] - m[0][1]) / s, x = (m[0][2] + m[2][0]) / s, y = (m[1][2] + m[2][1]) / s, z = 0.25 * s;
    }
    return math::QuatNormalize(math::Quat{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(w)});
}
struct Xd
{
    M3 r = Identity3();
    V3d t;
};
inline Xd Compose(const Xd& aParent, const Xd& aLocal) { return {Mul(aParent.r, aLocal.r), Add(Apply3(aParent.r, aLocal.t), aParent.t)}; }
inline Xd Inverse(const Xd& a)
{
    const M3 rt = Transpose(a.r);
    const V3d t = Apply3(rt, a.t);
    return {rt, {-t.x, -t.y, -t.z}};
}
inline Xd FromBone(const BoneTransform& b) { return {FromQuat(b.q), {b.p.x, b.p.y, b.p.z}}; }

// ------------------------------------------------------------------------------------------------ mirror

struct Mirror
{
    bool ok = false;
    const char* why = "not built"; // reason when !ok (static string)
    uint32_t count = 0;            // bone slots (bone order of the source, < kMaxBones)
    int32_t hips = -1;
    int32_t frame = -1;            // parent of Hips (-1: Hips is a root bone); the reflection lives in its frame
    int32_t leftFoot = -1, rightFoot = -1;
    uint32_t mirrored = 0;         // bones in order[]
    uint32_t pairs = 0;
    int16_t order[kMaxBones] = {};  // mirrored bones, parents first
    int16_t mate[kMaxBones] = {};   // -1 = not mirrored; self = centre bone
    int16_t parent[kMaxBones] = {};
    int8_t n[kMaxBones][9] = {};    // N_i, rounded signed permutation (row major)
    double s[3][3] = {};            // S = I - 2 n n^T
    double lateral[3] = {};         // n: right -> left (root frame)
    double planeD = 0.0;            // n . x of the mirror plane
    double restAsymmetry = 0.0;     // largest |N - round(N)| (diagnostics, tests)
    double restOffsetM = 0.0;       // largest distance of a reflected rest bone from its mate (diagnostics, tests)
    bool Valid() const { return ok; }
};

// aName(i) -> std::string_view (empty: the bone is not known, it is never mirrored); aParent(i) -> parent index (-1 root);
// aRest(i) -> const BoneTransform* local rest transform (nullptr: not known). Bone order is arbitrary (parents need not come first).
template<class NameFn, class ParentFn, class RestFn>
inline Mirror Build(uint32_t aCount, NameFn aName, ParentFn aParent, RestFn aRest)
{
    Mirror m;
    m.count = aCount < kMaxBones ? aCount : kMaxBones;
    const uint32_t cnt = m.count;
    for (uint32_t i = 0; i < kMaxBones; ++i)
        m.mate[i] = -1, m.parent[i] = -1;
    bool known[kMaxBones] = {};
    for (uint32_t i = 0; i < cnt; ++i)
    {
        const int32_t p = static_cast<int32_t>(aParent(i));
        m.parent[i] = static_cast<int16_t>(p >= 0 && p < static_cast<int32_t>(cnt) ? p : -1);
        known[i] = !std::string_view(aName(i)).empty() && aRest(i) != nullptr;
    }
    auto find = [&](std::string_view s) -> int32_t {
        for (uint32_t i = 0; i < cnt; ++i)
            if (known[i] && std::string_view(aName(i)) == s)
                return static_cast<int32_t>(i);
        return -1;
    };
    m.hips = find("Hips");
    if (m.hips < 0)
        return m.why = "no Hips", m;
    m.frame = m.parent[m.hips];
    m.leftFoot = find("LeftFoot");
    m.rightFoot = find("RightFoot");
    // mirrored set: known bones whose whole parent chain up to Hips is known; depth for the order
    int depth[kMaxBones];
    for (uint32_t i = 0; i < cnt; ++i)
    {
        depth[i] = -1;
        if (!known[i])
            continue;
        int d = 0;
        int32_t j = static_cast<int32_t>(i);
        bool under = false;
        for (int guard = 0; j >= 0 && guard < static_cast<int>(kMaxBones); ++guard, ++d)
        {
            if (!known[j])
                break;
            if (j == m.hips)
            {
                under = true;
                break;
            }
            j = m.parent[j];
        }
        if (under)
            depth[i] = d;
    }
    // pairs
    std::string mateName;
    for (uint32_t i = 0; i < cnt; ++i)
    {
        if (depth[i] < 0)
            continue;
        const int side = SideOfName(std::string_view(aName(i)), mateName);
        if (side == 0)
        {
            m.mate[i] = static_cast<int16_t>(i);
            continue;
        }
        const int32_t k = find(mateName);
        if (k < 0 || depth[k] < 0)
            return m.why = "a bone without its mirror bone", m;
        m.mate[i] = static_cast<int16_t>(k);
        if (side > 0)
            ++m.pairs;
    }
    if (m.pairs < 2)
        return m.why = "fewer than two bone pairs", m;
    // order: by depth (parents first)
    for (int d = 0; d < static_cast<int>(kMaxBones); ++d)
        for (uint32_t i = 0; i < cnt; ++i)
            if (depth[i] == d)
                m.order[m.mirrored++] = static_cast<int16_t>(i);
    // rest model in the root frame
    static thread_local Xd rest[kMaxBones];
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        const Xd local = FromBone(*aRest(static_cast<uint32_t>(i)));
        rest[i] = i == m.hips ? local : Compose(rest[m.parent[i]], local);
    }
    // lateral axis: sum over the pairs of (left - right)
    V3d lat;
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        if (m.mate[i] == i || SideOfName(std::string_view(aName(static_cast<uint32_t>(i))), mateName) < 0)
            continue;
        lat = Add(lat, Sub(rest[i].t, rest[m.mate[i]].t));
    }
    const double ll = std::sqrt(Dot(lat, lat));
    if (!(ll > 1e-3))
        return m.why = "no lateral axis", m;
    lat = Scale(lat, 1.0 / ll);
    double d = 0.0;
    uint32_t nd = 0;
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        if (m.mate[i] != i)
            d += 0.5 * (Dot(rest[i].t, lat) + Dot(rest[m.mate[i]].t, lat)), ++nd;
    }
    m.planeD = nd ? d / nd : 0.0;
    m.lateral[0] = lat.x, m.lateral[1] = lat.y, m.lateral[2] = lat.z;
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            m.s[a][b] = (a == b ? 1.0 : 0.0) - 2.0 * m.lateral[a] * m.lateral[b];
    M3 S;
    std::memcpy(S.m, m.s, sizeof S.m);
    double worst = 0.0, worstOff = 0.0;
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        const int j = m.mate[i];
        const M3 nf = Mul(Mul(Transpose(rest[j].r), S), rest[i].r);
        int nonzero = 0;
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
            {
                const double r = std::round(nf.m[a][b]);
                worst = std::fmax(worst, std::fabs(nf.m[a][b] - r));
                m.n[i][a * 3 + b] = static_cast<int8_t>(r > 1.0 ? 1 : (r < -1.0 ? -1 : r));
                nonzero += r != 0.0 ? 1 : 0;
            }
        if (nonzero != 3)
            return m.why = "rest pose is not mirror-symmetric (rotation)", m;
        const V3d pj = rest[j].t;
        const V3d refl = Sub(pj, Scale(lat, 2.0 * (Dot(pj, lat) - m.planeD)));
        const V3d e = Sub(refl, rest[i].t);
        worstOff = std::fmax(worstOff, std::sqrt(Dot(e, e)));
    }
    m.restAsymmetry = worst;
    m.restOffsetM = worstOff;
    if (worst > kMaxRestAsymmetry)
        return m.why = "rest pose is not mirror-symmetric (rotation)", m;
    if (worstOff > kMaxRestOffsetM)
        return m.why = "rest pose is not mirror-symmetric (position)", m;
    m.ok = true;
    m.why = "";
    return m;
}

// The mirror in GAME bone order (the runtime path): database names and rest pose, game parents. aGameIndexOfDb[j] = game slot of
// database bone j (-1: not in the game rig), aDbName(j) -> std::string_view, aDbRest(j) -> BoneTransform, aGameParent(g) -> parent slot
// (-1 root) for every g < aGameCount. Game slots at or above kMaxBones are never mirrored: a database bone there that has a side token
// or sits under Hips in the game rig fails the build (no partial mirror). aMaxIndex / aBeyond: diagnostics for the log.
template<class DbNameFn, class DbRestFn, class GameParentFn>
inline Mirror BuildGameOrder(uint32_t aGameCount, const int32_t* aGameIndexOfDb, uint32_t aDbCount, DbNameFn aDbName, DbRestFn aDbRest,
                             GameParentFn aGameParent, int32_t* aMaxIndex = nullptr, uint32_t* aBeyond = nullptr)
{
    const uint32_t count = aGameCount < kMaxBones ? aGameCount : kMaxBones;
    int32_t dbOf[kMaxBones];
    BoneTransform rest[kMaxBones];
    for (uint32_t i = 0; i < kMaxBones; ++i)
        dbOf[i] = -1;
    int32_t maxIndex = -1, hipsGame = -1;
    uint32_t beyond = 0;
    for (uint32_t j = 0; aGameIndexOfDb != nullptr && j < aDbCount; ++j)
    {
        const int32_t gi = aGameIndexOfDb[j];
        if (gi < 0 || static_cast<uint32_t>(gi) >= aGameCount)
            continue;
        maxIndex = gi > maxIndex ? gi : maxIndex;
        if (std::string_view(aDbName(j)) == "Hips")
            hipsGame = gi;
        if (static_cast<uint32_t>(gi) < count)
        {
            dbOf[gi] = static_cast<int32_t>(j);
            rest[gi] = aDbRest(j);
        }
    }
    bool beyondBlocks = false;
    for (uint32_t j = 0; aGameIndexOfDb != nullptr && j < aDbCount; ++j)
    {
        const int32_t gi = aGameIndexOfDb[j];
        if (gi < 0 || static_cast<uint32_t>(gi) >= aGameCount || static_cast<uint32_t>(gi) < count)
            continue;
        ++beyond;
        std::string mate;
        bool under = SideOfName(std::string_view(aDbName(j)), mate) != 0;
        int32_t g = gi;
        for (uint32_t guard = 0; !under && g >= 0 && guard < aGameCount; ++guard)
        {
            under = g == hipsGame;
            g = static_cast<int32_t>(aGameParent(static_cast<uint32_t>(g)));
            if (g >= 0 && static_cast<uint32_t>(g) >= aGameCount)
                break;
        }
        beyondBlocks = beyondBlocks || under;
    }
    if (aMaxIndex)
        *aMaxIndex = maxIndex;
    if (aBeyond)
        *aBeyond = beyond;
    if (beyondBlocks)
    {
        Mirror m;
        m.count = count;
        m.why = "a mirrored bone above the bone slot limit";
        return m;
    }
    return Build(
        count, [&](uint32_t i) { return dbOf[i] >= 0 ? std::string_view(aDbName(static_cast<uint32_t>(dbOf[i]))) : std::string_view{}; },
        [&](uint32_t i) { return static_cast<int32_t>(aGameParent(i)); },
        [&](uint32_t i) { return dbOf[i] >= 0 ? &rest[i] : static_cast<const BoneTransform*>(nullptr); });
}

// Mirrored locals of every mirrored bone (aOut[i] for i in order[]; other entries are copied from aPose). aPose: local transforms in the
// mirror's bone order, at least m.count entries.
inline bool MirroredLocals(const Mirror& aM, const BoneTransform* aPose, BoneTransform* aOut)
{
    if (!aM.ok || aPose == nullptr || aOut == nullptr)
        return false;
    static thread_local Xd model[kMaxBones], mir[kMaxBones]; // off the stack of the animation thread
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        const Xd local = FromBone(aPose[i]);
        model[i] = i == aM.hips ? local : Compose(model[aM.parent[i]], local);
    }
    M3 S;
    std::memcpy(S.m, aM.s, sizeof S.m);
    const V3d lat{aM.lateral[0], aM.lateral[1], aM.lateral[2]};
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        const int j = aM.mate[i];
        M3 n;
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
                n.m[a][b] = aM.n[i][a * 3 + b];
        mir[i].r = Mul(Mul(S, model[j].r), n);
        mir[i].t = Sub(model[j].t, Scale(lat, 2.0 * (Dot(model[j].t, lat) - aM.planeD)));
    }
    for (uint32_t i = 0; i < aM.count; ++i)
        aOut[i] = aPose[i];
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        const Xd local = i == aM.hips ? mir[i] : Compose(Inverse(mir[aM.parent[i]]), mir[i]);
        aOut[i].q = ToQuat(local.r);
        aOut[i].p = math::Vec3{static_cast<float>(local.t.x), static_cast<float>(local.t.y), static_cast<float>(local.t.z)};
        if (!math::IsFinite(aOut[i].q) || !math::IsFinite(aOut[i].p))
            return false;
    }
    return true;
}

// Blends the mirrored bones toward their mirror image with weight aW (0..1). aW <= 0: the pose is not touched. Returns true when edited.
inline bool Apply(const Mirror& aM, BoneTransform* aPose, float aW)
{
    if (!(aW > 0.0f) || !aM.ok || aPose == nullptr)
        return false;
    static thread_local BoneTransform target[kMaxBones];
    if (!MirroredLocals(aM, aPose, target))
        return false;
    const float w = aW < 1.0f ? aW : 1.0f;
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        if (w >= 1.0f)
            aPose[i] = target[i];
        else
        {
            aPose[i].q = math::QuatNlerpShortest(aPose[i].q, target[i].q, w);
            aPose[i].p = math::Lerp(aPose[i].p, target[i].p, w);
        }
    }
    return true;
}

// Sideways distance of the feet from the hips (m, + = toward V's left) in the root frame; false = no feet.
inline bool LegLateral(const Mirror& aM, const BoneTransform* aPose, float& aOut)
{
    if (!aM.ok || aPose == nullptr || aM.leftFoot < 0 || aM.rightFoot < 0 || aM.mate[aM.leftFoot] < 0 || aM.mate[aM.rightFoot] < 0)
        return false;
    static thread_local Xd model[kMaxBones];
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        const Xd local = FromBone(aPose[i]);
        model[i] = i == aM.hips ? local : Compose(model[aM.parent[i]], local);
    }
    const V3d lat{aM.lateral[0], aM.lateral[1], aM.lateral[2]};
    const V3d feet = Scale(Add(model[aM.leftFoot].t, model[aM.rightFoot].t), 0.5);
    aOut = static_cast<float>(Dot(Sub(feet, model[aM.hips].t), lat));
    return std::isfinite(aOut);
}

// ------------------------------------------------------------------------------------------------ side decision

enum class Mode : int32_t
{
    Game = 0, // the game's clip as it is (feature off)
    Auto = 1, // mirror when the legs of the game's slide go to the worse side
};

struct DecisionInput
{
    Mode mode = Mode::Game;
    bool itemInHand = false;       // any item in hand (ranged, melee, other): the arm IK helpers are not mirrored, so never mirrored
    int obstacleKind = 0;          // 0 static, 1 vehicle, 2 other entity
    double vaultDir[2] = {0, 1};   // horizontal direction V faces at the release (world xy): the mirror plane is V's own
    bool haveVehicle = false;
    double vehicleForward[2] = {0, 1}; // world xy
    bool haveProbe = false;
    bool blockedLeft = false, blockedRight = false; // V's left / right at the obstacle top
};
// The side the legs SHOULD swing to. The side the game's slide actually uses is not known here: the clip differs per height / speed /
// equipped variant and the animation graph adds a procedural leg offset. It is measured on the game's pose during the release
// (rt::Feed), and only a slide measured on the other side is mirrored.
struct Decision
{
    int want = 0;                  // +1 V's left, -1 V's right, 0 no preference (the game's side is kept)
    const char* reason = "off";
};
// Along the vehicle (|cos| below this between V's lateral axis and the vehicle forward axis) neither side is the front: keep the clip.
inline constexpr double kVehicleAlongCos = 0.25;

inline Decision Decide(const DecisionInput& aIn)
{
    if (aIn.mode != Mode::Auto)
        return {0, "off"};
    if (aIn.itemInHand)
        return {0, "item in hand"};
    double fx = aIn.vaultDir[0], fy = aIn.vaultDir[1];
    const double fl = std::hypot(fx, fy);
    if (!(fl > 1e-6))
        return {0, "no direction"};
    fx /= fl, fy /= fl;
    const double leftX = -fy, leftY = fx; // z up: V's left of the vault direction
    if (aIn.obstacleKind == 1)
    {
        // legs toward the vehicle's front, away from the windshield
        if (!aIn.haveVehicle)
            return {0, "no vehicle axis"};
        const double vx = aIn.vehicleForward[0], vy = aIn.vehicleForward[1];
        const double vl = std::hypot(vx, vy);
        if (!(vl > 1e-6))
            return {0, "no vehicle axis"};
        const double c = (leftX * vx + leftY * vy) / vl;
        if (std::fabs(c) < kVehicleAlongCos)
            return {0, "along the vehicle"};
        return c > 0.0 ? Decision{1, "vehicle front on V's left"} : Decision{-1, "vehicle front on V's right"};
    }
    // static obstacle: legs toward the free side when the other side is blocked
    if (!aIn.haveProbe)
        return {0, "no probe"};
    if (aIn.blockedLeft && !aIn.blockedRight)
        return {-1, "left blocked"};
    if (aIn.blockedRight && !aIn.blockedLeft)
        return {1, "right blocked"};
    return {0, aIn.blockedLeft ? "both sides blocked" : "both sides free"};
}

// ------------------------------------------------------------------------------------------------ fade

class Fade
{
public:
    void Reset() { m_lin = 0.0f, m_hold = 0.0f; }
    float Weight() const { return m_lin * m_lin * (3.0f - 2.0f * m_lin); }
    float Step(float aDt, bool aWanted, bool aHold)
    {
        const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > 0.1f ? 0.1f : aDt) : 0.0f;
        if (aWanted)
        {
            m_hold = 0.0f;
            m_lin = aim::Clampf(m_lin + dt / kFadeSeconds, 0.0f, 1.0f);
        }
        else if (aHold && m_lin > 0.0f && m_hold < kMaxHoldSeconds)
            m_hold += dt;
        else
            m_lin = aim::Clampf(m_lin - dt / kFadeSeconds, 0.0f, 1.0f);
        return Weight();
    }

private:
    float m_lin = 0.0f, m_hold = 0.0f;
};

// ------------------------------------------------------------------------------------------------ runtime glue

namespace rt
{
struct RigMsg
{
    Mirror mirror;
    uint64_t rigPtr = 0;
};

inline integ::SeqlockBuffer<RigMsg> g_rig;
// option traversal.slideSide (Mode), set by the native (default 1 = Auto)
inline std::atomic<int32_t> g_mode{1};
// Side decision of the current released vault (motion driver, at the plan of a vault it does not play; cleared with the episode):
// kDecisionNone, or the wanted leg side (Decision::want) encoded below. g_decisionGen changes with every written decision.
inline constexpr int32_t kDecisionNone = 0, kDecisionRight = 1, kDecisionKeep = 2, kDecisionLeft = 3;
inline int32_t EncodeDecision(int aWant) { return aWant > 0 ? kDecisionLeft : (aWant < 0 ? kDecisionRight : kDecisionKeep); }
inline int WantOf(int32_t aDecision) { return aDecision == kDecisionLeft ? 1 : (aDecision == kDecisionRight ? -1 : 0); }
inline std::atomic<int32_t> g_decision{kDecisionNone};
inline void SetDecision(int32_t aDecision) { g_decision.store(aDecision, std::memory_order_release); }
// game thread -> FK detour
inline std::atomic<float> g_weight{0.0f};
inline std::atomic<bool> g_window{false}; // a released vault while the option is on: the FK side measures the leg side (read only)
inline std::atomic<int64_t> g_pubTicks{0};
// FK detour -> game thread (measured on the game's pose, before the mirror)
inline std::atomic<float> g_legLatM{0.0f};
inline std::atomic<int64_t> g_legTicks{0};
inline std::atomic<float> g_legPeakM{0.0f}; // signed peak of the episode (+ = V's left)
// diagnostics
inline std::atomic<uint64_t> g_calls{0}, g_applied{0};

// Per-window latch (game thread): the first decisive measurement of the game's leg side decides for the rest of the window.
enum class Latch : int32_t
{
    Pending = 0, // no decisive measurement yet
    Mirror,      // measured on the side opposite to the wanted one
    Keep,        // measured on the wanted side
    NoSide,      // the decision has no wanted side: the game's slide as it is
    Item,        // an item is in hand: never mirrored (the arm IK helpers are not mirrored)
};
inline const char* LatchName(Latch aL)
{
    switch (aL)
    {
    case Latch::Mirror: return "mirror";
    case Latch::Keep: return "keep";
    case Latch::NoSide: return "no side";
    case Latch::Item: return "item in hand";
    default: return "pending";
    }
}
// game thread only (MotionHost Feed / OnDisarmed under its mutex)
struct State
{
    Fade fade;
    bool windowOn = false;
    bool episode = false;
    Latch latch = Latch::Pending;
    int want = 0;             // wanted leg side of the window (+1 left / -1 right / 0 none)
    float latchedLatM = 0.0f; // measured leg side when the latch decided
    int64_t windowTicks = 0;  // start of the window: older measurements never latch
};
inline State g_st;

// What one feed reports for the log (MotionHost).
struct FeedOut
{
    int edge = 0;           // +1 / -1 on the feeds that start / end the window (mirror or measurement), else 0
    bool latched = false;   // the latch decided on this feed
    Latch latch = Latch::Pending;
    int want = 0;
    float measuredM = 0.0f; // the measured leg side at the latch (+ = V's left)
    float weight = 0.0f;
};

inline double Seconds(int64_t aNew, int64_t aOld, int64_t aTps)
{
    return aTps > 0 ? static_cast<double>(aNew - aOld) / static_cast<double>(aTps) : 1e9;
}

inline void PublishRig(const Mirror& aMirror, void* aRig)
{
    RigMsg m;
    m.mirror = aMirror;
    m.rigPtr = reinterpret_cast<uint64_t>(aRig);
    g_rig.Publish(m);
}
inline void OnDisarmed()
{
    g_rig.Publish(RigMsg{});
    g_st = State{};
    g_weight.store(0.0f, std::memory_order_relaxed);
    g_window.store(false, std::memory_order_relaxed);
}

// Game thread, once per feed. Window: the released vault (travRelease, PSM Vault 9, on foot) while the option is on; the FK detour then
// measures the leg side of the game's pose. The mirror is wanted only when the decision has a wanted side, the first decisive
// measurement of this window (|lateral| >= kLatchLegLateralM) is on the opposite side and no item is in hand; the latch holds for the
// rest of the window (no flip-flop). After the release: held while the measured legs are still out to the side (at most
// kMaxHoldSeconds, plain locomotion only), then out in kFadeSeconds.
inline FeedOut Feed(const vaulttorso::GateInput& aGate, float aDt, int64_t aNowTicks, int64_t aTps)
{
    FeedOut out;
    State& st = g_st;
    const bool on = g_mode.load(std::memory_order_relaxed) == static_cast<int32_t>(Mode::Auto);
    const bool foot = vaulttorso::FootOnly(aGate);
    const bool release = on && foot && aGate.travRelease && aGate.psmDetail == kDetailVault;
    float w = 0.0f;
    if (!on || !foot)
    {
        st.fade.Reset();
        st.episode = false;
    }
    else
    {
        if (release && !st.windowOn)
        {
            st.latch = Latch::Pending; // a new window latches on its own measurements only
            st.want = 0;
            st.latchedLatM = 0.0f;
            st.windowTicks = aNowTicks;
        }
        if (release && st.latch == Latch::Pending)
        {
            const int32_t dec = g_decision.load(std::memory_order_acquire);
            st.want = WantOf(dec);
            const int64_t legTicks = g_legTicks.load(std::memory_order_relaxed);
            const float lat = g_legLatM.load(std::memory_order_relaxed);
            Latch next = Latch::Pending;
            if (aGate.weaponDrawn)
                next = Latch::Item;
            else if (dec == kDecisionKeep)
                next = Latch::NoSide;
            else if (st.want != 0 && legTicks > st.windowTicks && Seconds(aNowTicks, legTicks, aTps) <= kLegStaleSeconds &&
                     std::fabs(lat) >= kLatchLegLateralM)
            {
                next = (lat > 0.0f ? 1 : -1) == -st.want ? Latch::Mirror : Latch::Keep;
                st.latchedLatM = lat;
            }
            if (next != Latch::Pending)
            {
                st.latch = next;
                out.latched = true;
            }
        }
        if (aGate.weaponDrawn && st.latch == Latch::Mirror) // an item drawn later in the window ends the mirror (and its hold) at once
        {
            st.latch = Latch::Item;
            out.latched = true;
        }
        const bool wanted = release && st.latch == Latch::Mirror;
        if (wanted)
            st.episode = true;
        const int d = aGate.psmDetail;
        const bool plain = d == -1 || d == 1 || d == 2 || d == 4;
        const bool measured = Seconds(aNowTicks, g_legTicks.load(std::memory_order_relaxed), aTps) <= kLegStaleSeconds;
        const bool hold = !wanted && st.episode && st.latch == Latch::Mirror && plain && measured &&
                          std::fabs(g_legLatM.load(std::memory_order_relaxed)) > kHoldLegLateralM;
        w = st.fade.Step(aDt, wanted, hold);
        if (!(w > 0.0f))
            st.episode = false;
    }
    const bool window = release || w > 0.0f;
    if (!st.windowOn && window)
    {
        st.windowOn = true;
        out.edge = 1;
        g_legPeakM.store(0.0f, std::memory_order_relaxed);
        g_calls.store(0, std::memory_order_relaxed);
        g_applied.store(0, std::memory_order_relaxed);
    }
    else if (st.windowOn && !window)
    {
        st.windowOn = false;
        out.edge = -1;
    }
    out.latch = st.latch;
    out.want = st.want;
    out.measuredM = st.latchedLatM;
    out.weight = w;
    g_weight.store(w, std::memory_order_relaxed);
    g_window.store(window, std::memory_order_relaxed);
    g_pubTicks.store(aNowTicks, std::memory_order_relaxed);
    return out;
}

// FK detour: one snapshot of the window and the weight per FK call, so the skin helper recompute window and the pass use the same
// weight. One relaxed load while idle.
struct Snap
{
    bool active = false; // the window is open and fresh: the pass measures, and writes when the weight is above 0
    float weight = 0.0f;
    bool Writing() const { return active && weight > 0.0f; }
};
inline Snap Snapshot(int64_t aNowTicks, int64_t aTps)
{
    Snap s;
    if (!g_window.load(std::memory_order_relaxed) || Seconds(aNowTicks, g_pubTicks.load(std::memory_order_relaxed), aTps) > kStaleSeconds)
        return s;
    s.active = true;
    s.weight = g_weight.load(std::memory_order_relaxed);
    return s;
}

// FK detour (animation thread): measures the leg side of the game's pose (before the mirror) and blends the mirror in with the weight
// of the snapshot. No allocation, no locks, no logging. Returns true when bones were written.
inline bool FkPass(uint8_t* aBones, uint32_t aCount, void* aRig, const Snap& aSnap, int64_t aNowTicks, bool aPerspectiveAllows)
{
    if (!aPerspectiveAllows || !aBones || !aSnap.active)
        return false;
    static thread_local RigMsg t_msg;
    if (!g_rig.Read(t_msg) || !t_msg.mirror.ok || t_msg.rigPtr != reinterpret_cast<uint64_t>(aRig) || t_msg.mirror.count > aCount)
        return false;
    const Mirror& m = t_msg.mirror;
    g_calls.fetch_add(1, std::memory_order_relaxed);
    static thread_local BoneTransform pose[kMaxBones], before[kMaxBones]; // off the stack of the animation thread
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        const aim::Xf x = aim::ReadLocal(aBones, static_cast<uint32_t>(i));
        pose[i].p = x.p;
        pose[i].q = math::QuatNormalize(x.q);
        if (!math::IsFinite(pose[i].p) || !math::IsFinite(pose[i].q))
            return false;
    }
    float lat = 0.0f;
    if (LegLateral(m, pose, lat))
    {
        g_legLatM.store(lat, std::memory_order_relaxed);
        g_legTicks.store(aNowTicks, std::memory_order_relaxed);
        const float peak = g_legPeakM.load(std::memory_order_relaxed);
        if (std::fabs(lat) > std::fabs(peak))
            g_legPeakM.store(lat, std::memory_order_relaxed);
    }
    for (uint32_t k = 0; k < m.mirrored; ++k)
        before[m.order[k]] = pose[m.order[k]];
    if (!Apply(m, pose, aSnap.weight))
        return false;
    for (uint32_t k = 0; k < m.mirrored; ++k)
    {
        const int i = m.order[k];
        if (std::memcmp(&pose[i], &before[i], sizeof(BoneTransform)) == 0)
            continue;
        float* r = reinterpret_cast<float*>(aBones + size_t(i) * integ::kGameBoneStride);
        r[0] = pose[i].p.x;
        r[1] = pose[i].p.y;
        r[2] = pose[i].p.z;
        aim::WriteLocalRot(aBones, static_cast<uint32_t>(i), pose[i].q);
    }
    g_applied.fetch_add(1, std::memory_order_relaxed);
    return true;
}
} // namespace rt
} // namespace utpp::mm::slidemirror
