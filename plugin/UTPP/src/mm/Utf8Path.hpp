#pragma once
// The data loaders take their file paths as UTF-8 strings. Utf8Path turns such a string into the wide path the file is opened with, so the
// data also loads from a game folder whose name has letters outside the system code page. Bytes that are not UTF-8 (a command line
// argument of an offline tool) are read in the system code page, as before.
#include <filesystem>
#include <string>
#include <system_error>

namespace utpp::mm
{
inline std::filesystem::path Utf8Path(const std::string& aPath)
{
    try
    {
        return std::filesystem::path(std::u8string(aPath.begin(), aPath.end()));
    }
    catch (const std::system_error&)
    {
        return std::filesystem::path(aPath);
    }
}
} // namespace utpp::mm
