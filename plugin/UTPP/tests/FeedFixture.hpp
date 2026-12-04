// Reader of the recorded feed fixtures (text: a "# cols" header naming the columns, "@..." section lines, one data line per feed).
#pragma once
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
namespace feedfix
{
float Num(const std::string& aTok, float aDef = 0.0f) { return aTok == "-" ? aDef : std::strtof(aTok.c_str(), nullptr); }

// aAtLine(line): true = the line is consumed (a section start or an ignored line). aReady(): false = a data line is not allowed yet.
// aRow(at): one data line, at("<column>") gives its token ("-" for a column the fixture does not have).
// False: the file cannot be opened, a data line comes too early or its token count differs from the header.
template <class AtLine, class Ready, class OnRow>
bool Read(const char* aPath, bool aStripCr, AtLine aAtLine, Ready aReady, OnRow aRow)
{
    std::ifstream f(aPath);
    if (!f)
        return false;
    std::string line;
    std::vector<std::string> cols;
    while (std::getline(f, line))
    {
        if (aStripCr && !line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.rfind("# cols", 0) == 0)
        {
            std::istringstream is(line.substr(6));
            std::string c;
            cols.clear();
            while (is >> c)
                cols.push_back(c);
            continue;
        }
        if (line.empty() || line[0] == '#')
            continue;
        if (aAtLine(line))
            continue;
        if (!aReady() || cols.empty())
            return false;
        std::istringstream is(line);
        std::vector<std::string> tok;
        std::string t;
        while (is >> t)
            tok.push_back(t);
        if (tok.size() != cols.size())
            return false;
        auto at = [&](const char* aName) -> const std::string& {
            for (size_t i = 0; i < cols.size(); ++i)
                if (cols[i] == aName)
                    return tok[i];
            static const std::string kDash = "-";
            return kDash;
        };
        aRow(at);
    }
    return true;
}

// the motion feed columns common to the row types of the fixtures
template <class RowT, class At>
void MotionColumns(RowT& r, const At& at)
{
    r.t = std::strtod(at("t").c_str(), nullptr);
    r.dt = Num(at("dt"));
    r.vel[0] = Num(at("vx"));
    r.vel[1] = Num(at("vy"));
    r.vel[2] = Num(at("vz"));
    r.mv[0] = Num(at("mvx"));
    r.mv[1] = Num(at("mvy"));
    r.yaw = Num(at("yawDeg"));
    r.cam = Num(at("camDeg"));
    r.loco = static_cast<int>(Num(at("loco")));
    r.psm = static_cast<uint32_t>(std::strtoull(at("psm").c_str(), nullptr, 10));
    r.haveTarget = at("haveTarget") == "1";
    r.target = Num(at("targetYawDeg"));
    r.onGround = at("onGround") == "-" ? -1 : static_cast<int>(Num(at("onGround")));
    r.dist = Num(at("distGround"), -1.0f);
    r.fall = static_cast<int>(Num(at("psmFall")));
    r.walk = static_cast<int>(Num(at("walk")));
}

// a fixture without sections: every "@" line is ignored
template <class RowT>
bool LoadRows(const char* aPath, std::vector<RowT>& aOut)
{
    return Read(
               aPath, true, [](const std::string& line) { return line[0] == '@'; }, [] { return true; },
               [&](const auto& at) {
                   RowT r;
                   MotionColumns(r, at);
                   aOut.push_back(r);
               }) &&
           !aOut.empty();
}

// a fixture of "@slide <name>" sections (SectionT = {name, rows})
template <class SectionT>
bool LoadSlides(const char* aPath, std::vector<SectionT>& aOut)
{
    return Read(
               aPath, true,
               [&](const std::string& line) {
                   if (line.rfind("@slide ", 0) != 0)
                       return false;
                   std::string name = line.substr(7);
                   name = name.substr(0, name.find(' '));
                   aOut.push_back({name, {}});
                   return true;
               },
               [&] { return !aOut.empty(); },
               [&](const auto& at) {
                   typename decltype(SectionT::rows)::value_type r;
                   MotionColumns(r, at);
                   aOut.back().rows.push_back(r);
               }) &&
           !aOut.empty();
}
} // namespace feedfix
} // namespace
