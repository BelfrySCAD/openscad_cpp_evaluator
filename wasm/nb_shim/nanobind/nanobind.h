#pragma once
// Just enough of nanobind, over emscripten::val, for bindings/ast_to_py.cpp
// to build unchanged for JavaScript: dicts become plain objects, lists arrays,
// None null. The parse_ast data shape then cannot drift between the two
// bindings -- there is one converter. Anything new it starts using fails the
// WebAssembly build loudly rather than diverging.
#include "openscad_cpp_parser/shared_string.hpp"

#include <emscripten/val.h>
#include <string>
#include <type_traits>

namespace nanobind {

struct object {
    emscripten::val v = emscripten::val::null();
    object() = default;
    object(emscripten::val x) : v(std::move(x)) {}
};

inline emscripten::val toVal(const object& o) { return o.v; }
inline emscripten::val toVal(const std::string& s) { return emscripten::val(s); }
inline emscripten::val toVal(const char* s) { return emscripten::val(std::string(s)); }
inline emscripten::val toVal(const oscad::SharedString& s) { return emscripten::val(std::string(s.data(), s.size())); }
template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>>>
emscripten::val toVal(T x) { return emscripten::val(x); }

struct item_proxy {
    emscripten::val obj;
    const char* key;
    template <typename T> item_proxy& operator=(const T& x) {
        obj.set(key, toVal(x));
        return *this;
    }
};

struct dict : object {
    dict() : object(emscripten::val::object()) {}
    item_proxy operator[](const char* k) { return {v, k}; }
};

struct list : object {
    list() : object(emscripten::val::array()) {}
    template <typename T> void append(const T& x) { v.call<void>("push", toVal(x)); }
};

inline object none() { return {}; }

// shared_string_caster.hpp specialises this; for JavaScript toVal() above
// does that job, so the specialisation only has to compile.
using Py_ssize_t = long;
struct handle { void* ptr() const { return nullptr; } };
enum class rv_policy {};
struct cleanup_list {};
inline const char* PyUnicode_AsUTF8AndSize(void*, Py_ssize_t*) { return nullptr; }
inline void PyErr_Clear() {}
inline handle PyUnicode_FromStringAndSize(const char*, Py_ssize_t) { return {}; }
namespace detail {
template <typename T> struct type_caster;
struct descr {};
inline descr const_name(const char*) { return {}; }
} // namespace detail
} // namespace nanobind

using nanobind::PyErr_Clear;
using nanobind::PyUnicode_AsUTF8AndSize;
using nanobind::PyUnicode_FromStringAndSize;
using nanobind::Py_ssize_t;
#define NB_TYPE_CASTER(T, name) T value;
