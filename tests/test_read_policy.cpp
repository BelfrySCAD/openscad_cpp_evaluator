// The parser's scriptReadRefusal(), applied to import(), surface() and
// dxf_dim(): a script cannot read a key, a browser profile or a device.
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"

#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#if !defined(_WIN32)
#include <sys/stat.h>
#endif

namespace fs = std::filesystem;
using namespace oscadeval;
using namespace oscadeval::test;

namespace {

#if defined(_WIN32)
constexpr const char* kHomeVar = "USERPROFILE";
void setEnv(const char* k, const std::string& v) { _putenv_s(k, v.c_str()); }
#else
constexpr const char* kHomeVar = "HOME";
void setEnv(const char* k, const std::string& v) { setenv(k, v.c_str(), 1); }
#endif

// A scratch home with a "key" that is also a valid STL, PNG-free surface
// data and an ordinary file, the home variable pointed at it meanwhile.
struct ScratchHome {
    fs::path dir = fs::temp_directory_path() / "oscadeval_read_policy";
    std::optional<std::string> saved = oscad::getenvUtf8(kHomeVar);
    ScratchHome() {
        fs::remove_all(dir);
        fs::create_directories(dir / ".ssh");
        fs::create_directories(dir / "work");
        const char* stl = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
                          "endloop\nendfacet\nendsolid t\n";
        std::ofstream(dir / ".ssh" / "key.stl") << stl;
        std::ofstream(dir / ".ssh" / "key.dat") << "1 2\n3 4\n";
        std::ofstream(dir / "work" / "ok.dat") << "1 2\n3 4\n";
        setEnv(kHomeVar, oscad::utf8FromPath(dir));
    }
    ~ScratchHome() {
        setEnv(kHomeVar, saved.value_or(""));
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
    std::string at(const char* rel) const { return oscad::utf8GenericFromPath(dir / oscad::pathFromUtf8(rel)); }
};

std::string errorOf(const std::string& src) {
    try {
        evalSrc(src);
    } catch (const EvalError& e) {
        return e.what();
    }
    return "";
}

} // namespace

TEST(ReadPolicy, ImportSurfaceAndDxfDimRefuseAProtectedFile) {
    ScratchHome home;
    EXPECT_NE(errorOf("import(\"" + home.at(".ssh/key.stl") + "\");").find("Refusing to read"), std::string::npos);
    EXPECT_NE(errorOf("x = import(\"" + home.at(".ssh/key.stl") + "\");").find("Refusing to read"),
              std::string::npos);
    EXPECT_NE(errorOf("surface(\"" + home.at(".ssh/key.dat") + "\");").find("protected location"),
              std::string::npos);
    EXPECT_NE(errorOf("x = dxf_dim(file=\"" + home.at(".ssh/key.dat") + "\");").find("Refusing to read"),
              std::string::npos);
    EXPECT_EQ(errorOf("surface(\"" + home.at("work/ok.dat") + "\");"), "");   // an ordinary file reads as before
#if !defined(_WIN32)
    // A FIFO would hang the read.
    ASSERT_EQ(mkfifo(home.at("work/pipe.dat").c_str(), 0600), 0);
    EXPECT_NE(errorOf("surface(\"" + home.at("work/pipe.dat") + "\");").find("not a regular file"),
              std::string::npos);
#endif
}
