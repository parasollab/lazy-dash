// What the command lines of the solvers share.
#pragma once

#include <charconv>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>

namespace cli {

/// The whole of `text` as a number.
template <class T> T number(const std::string &option, const std::string &text) {
    T value{};
    const char *const last = text.data() + text.size();
    const auto [end, error] = std::from_chars(text.data(), last, value);
    if (error != std::errc{} || end != last)
        throw std::runtime_error(option + " needs a number, got '" + text + "'");
    return value;
}

/// Makes sure that `path` can be written: better to fail now than after a long run.
inline void openOutput(const std::string &path) {
    const auto folder = std::filesystem::path(path).parent_path();
    if (!folder.empty())
        std::filesystem::create_directories(folder);
    if (!std::ofstream(path, std::ios::app))
        throw std::runtime_error("cannot write " + path);
}

inline void writeOutput(const std::string &path, const std::string &text) {
    std::ofstream file(path);
    file << text;
    if (!file.flush())
        throw std::runtime_error("cannot write " + path);
}

} // namespace cli
