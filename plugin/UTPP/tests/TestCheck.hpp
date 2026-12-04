// Check helpers shared by the test executables. Every flavour has its own counters and its own output format (mutation tests match
// the printed FAIL text); a test picks one with using-declarations. Everything has internal linkage: one test executable, one set.
#pragma once
#include <cstdio>
#include <string>

#include "TestFailFast.hpp"

namespace
{
namespace testcheck
{
// both outcomes counted in g_pass / g_fail, failures only printed: "FAIL: <what>"
namespace failonly
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat)
{
    if (aOk)
        ++g_pass;
    else
    {
        ++g_fail;
        std::printf("FAIL: %s\n", aWhat.c_str());
    }
}
} // namespace failonly

// every check printed: "PASS <what>" / "FAIL <what>"
namespace lines
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat)
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
}
} // namespace lines

// as lines, and a FAIL line is reported to the early stop of mutation tests
namespace linesstop
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat)
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
    if (!aOk)
        UtppFailFastNote(std::string("FAIL ") + aWhat);
}
} // namespace linesstop

// every check printed with an optional detail: "PASS <what> | <detail>"
namespace detail
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat, const std::string& aDetail = {})
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s%s%s\n", aOk ? "PASS" : "FAIL", aWhat.c_str(), aDetail.empty() ? "" : " | ", aDetail.c_str());
}
} // namespace detail

// as detail, and a FAIL line is reported to the early stop of mutation tests
namespace detailstop
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat, const std::string& aDetail = {})
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s%s%s\n", aOk ? "PASS" : "FAIL", aWhat.c_str(), aDetail.empty() ? "" : " | ", aDetail.c_str());
    if (!aOk)
        UtppFailFastNote(std::string("FAIL ") + aWhat + (aDetail.empty() ? "" : " | ") + aDetail);
}
} // namespace detailstop

// name first, counters passed / failed: "PASS <name>"
namespace named
{
int passed = 0, failed = 0;
void Check(const std::string& aName, bool aOk)
{
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aName.c_str());
    aOk ? ++passed : ++failed;
}
} // namespace named

// verdict first, counters passed / failed: "PASS <name>" with an optional " @Hz=<hz>"
namespace tallied
{
int passed = 0, failed = 0;
void Check(bool aOk, const std::string& aName, int aHz = 0)
{
    std::printf("%s %s%s%s\n", aOk ? "PASS" : "FAIL", aName.c_str(), aHz ? " @Hz=" : "", aHz ? std::to_string(aHz).c_str() : "");
    aOk ? ++passed : ++failed;
}
} // namespace tallied

// name first with the bracketed verdict: "[PASS] <name> -- <detail>"
namespace bracket
{
int g_pass = 0, g_fail = 0;
void Check(const char* aName, bool aOk, const std::string& aDetail = {})
{
    (aOk ? g_pass : g_fail)++;
    std::printf("[%s] %s%s%s\n", aOk ? "PASS" : "FAIL", aName, aDetail.empty() ? "" : " -- ", aDetail.c_str());
}
} // namespace bracket

// two measured values; passing checks are printed only with g_report
namespace measured
{
int g_fail = 0, g_checks = 0;
bool g_report = false;
void Check(bool aOk, const char* aWhat, double aA = 0.0, double aB = 0.0)
{
    ++g_checks;
    if (!aOk)
        ++g_fail;
    if (!aOk || g_report)
        std::printf("%s %s (%.3f, %.3f)\n", aOk ? "PASS" : "FAIL", aWhat, aA, aB);
}
} // namespace measured
} // namespace testcheck
} // namespace
