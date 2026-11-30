#pragma once

// oscad::SharedString crosses to and from Python as a plain str.

#include "openscad_cpp_parser/shared_string.hpp"

#include <nanobind/nanobind.h>

namespace nanobind::detail {
template <> struct type_caster<oscad::SharedString> {
    NB_TYPE_CASTER(oscad::SharedString, const_name("str"))

    bool from_python(handle src, uint8_t, cleanup_list*) noexcept {
        Py_ssize_t size = 0;
        const char* s = PyUnicode_AsUTF8AndSize(src.ptr(), &size);
        if (!s) {
            PyErr_Clear();
            return false;
        }
        value = oscad::SharedString(std::string(s, static_cast<size_t>(size)));
        return true;
    }

    static handle from_cpp(const oscad::SharedString& v, rv_policy, cleanup_list*) noexcept {
        return PyUnicode_FromStringAndSize(v.data(), static_cast<Py_ssize_t>(v.size()));
    }
};
} // namespace nanobind::detail
