// A list or object a script nests far deeper than any source can (a
// recursive function adds a level per call): freeing and printing it take
// any depth, and the walks that recurse into it stop with an error past
// kMaxValueDepth, instead of overflowing the native stack.
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <vector>
#if !defined(_WIN32)
#include <pthread.h>
#endif

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

const std::string kDeep = "function f(n, acc=[]) = n == 0 ? acc : f(n - 1, [acc]);\n"
                          "function g(n, acc=object()) = n == 0 ? acc : g(n - 1, object(a=acc));\n";

std::string errorOf(const std::string& src) {
    try {
        evalSrc(src);
    } catch (const EvalError& e) {
        return e.what();
    }
    return "";
}

std::vector<std::string> echoesOf(const std::string& src) {
    std::vector<std::string> out;
    evalSrc(src, [&](const std::string& line) { out.push_back(line); });
    return out;
}

} // namespace

TEST(DeepValues, WalkingPastTheLimitIsALocatedError) {
    for (const char* op : {"y = x < [x];", "y = x == f(2000);", "y = x + x;", "y = x * 2;", "y = 2 / x;",
                           "y = x / 2;", "y = chr(x);", "y = g(2000) == g(2000);"}) {
        const std::string err = errorOf(kDeep + "x = f(2000);\n" + op + "\ncube(1);");
        EXPECT_NE(err.find("ERROR: a list or object nested more than 1000 levels deep in file"), std::string::npos)
            << op << ": " << err;
    }
}

TEST(DeepValues, JustInsideTheLimitStillWorks) {
    // f(999) is 1,000 levels deep.
    EXPECT_EQ(echoesOf(kDeep + "x = f(999);\necho(x == f(999), x < [x], len(chr(x)), x + x == x * 2);\ncube(1);"),
              std::vector<std::string>{"ECHO: true, true, 0, true"});
}

TEST(DeepValues, PrintingTakesAnyDepthAndKeepsItsFormat) {
    EXPECT_EQ(echoesOf(kDeep + "echo(len(str(f(100000))));\ncube(1);"), std::vector<std::string>{"ECHO: 200002"});
    EXPECT_EQ(echoesOf("echo([1, [2, \"a\"], [], object(), object(k=[3]), object([[\"a b\", 1]]), [[]]]);\ncube(1);"),
              std::vector<std::string>{"ECHO: [1, [2, \"a\"], [], { }, { k : [3] }, { \"a b\" : 1 }, [[]]]"});
    EXPECT_EQ(echoesOf(kDeep + "echo(g(2));\ncube(1);"), std::vector<std::string>{"ECHO: { a : { a : { } } }"});
}

#if !defined(_WIN32)
TEST(DeepValues, AMillionLevelsFreeOnASmallStack) {
    // Freed recursively, a level at a time, these overflowed even 8 MB.
    std::exception_ptr error;
    std::function<void()> job = [&] {
        try {
            evalSrc(kDeep + "x = f(1000000);\ny = g(1000000);\ncube(1);");
        } catch (...) {
            error = std::current_exception();
        }
    };
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 256 * 1024);
    pthread_t t;
    ASSERT_EQ(pthread_create(&t, &attr, [](void* p) -> void* {
        (*static_cast<std::function<void()>*>(p))();
        return nullptr;
    }, &job), 0);
    pthread_join(t, nullptr);
    pthread_attr_destroy(&attr);
    if (error) std::rethrow_exception(error);
}
#endif
