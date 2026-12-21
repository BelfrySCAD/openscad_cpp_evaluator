#include "openscad_cpp_evaluator/value.hpp"

#include "openscad_cpp_evaluator/eval_error.hpp"

#include "openscad_cpp_evaluator/format_closure.hpp"
#include "openscad_cpp_evaluator/utf8.hpp"
#include "openscad_cpp_parser/ast/declarations.hpp"

#include <bit>
#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace oscadeval {

namespace {

Value listValue(std::vector<Value> items) {
    return Value{makeList(std::move(items))};
}

} // namespace

std::string oscTypeName(const Value& v) {
    if (std::holds_alternative<std::monostate>(v)) return "undefined";
    if (std::holds_alternative<bool>(v)) return "bool";
    if (std::holds_alternative<double>(v)) return "number";
    if (std::holds_alternative<SharedString>(v)) return "string";
    if (std::holds_alternative<ListPtr>(v)) return "vector";
    if (std::holds_alternative<ObjectPtr>(v)) return "object";
    // The reference names these too (Value.cc's getTypeName), and its
    // "undefined operation (T op T)" diagnostics quote them verbatim --
    // calling either one "undefined" made `[1] + [0:2]` report a phantom
    // undef operand.
    if (std::holds_alternative<OscRange>(v)) return "range";
    if (const ClosurePtr* c = std::get_if<ClosurePtr>(&v)) return *c && (*c)->isModule() ? "module" : "function";
    return "undefined";
}

namespace {
bool equalAt(const Value& a, const Value& b, int depth) {
    const bool aIsBool = std::holds_alternative<bool>(a);
    const bool bIsBool = std::holds_alternative<bool>(b);
    if (aIsBool != bIsBool) return false;

    const ListPtr* la = std::get_if<ListPtr>(&a);
    const ListPtr* lb = std::get_if<ListPtr>(&b);
    if (la || lb) {
        if (!la || !lb) return false;
        const auto& ia = (*la)->items;
        const auto& ib = (*lb)->items;
        if (ia.size() != ib.size()) return false;
        checkValueDepth(++depth);
        for (size_t i = 0; i < ia.size(); ++i) {
            if (!equalAt(ia[i], ib[i], depth)) return false;
        }
        return true;
    }

    const ObjectPtr* oa = std::get_if<ObjectPtr>(&a);
    const ObjectPtr* ob = std::get_if<ObjectPtr>(&b);
    if (oa || ob) {
        if (!oa || !ob) return false;
        const auto& pa = (*oa)->items;
        const auto& pb = (*ob)->items;
        if (pa.size() != pb.size()) return false;
        // Key order does not matter (OpenSCAD 2026.11, upstream #7176).
        checkValueDepth(++depth);
        for (const auto& [key, val] : pa) {
            const Value* other = (*ob)->find(key);
            if (!other || !equalAt(val, *other, depth)) return false;
        }
        return true;
    }

    // ClosurePtr is a shared_ptr -- its own operator== compares the pointee
    // ADDRESS, not Closure::operator==(), so two independently-created
    // closures over the identical AST node (the semantics this mirrors --
    // see Closure's own doc comment) would wrongly compare unequal via the
    // variant fallthrough below. Dereference and compare explicitly.
    const ClosurePtr* ca = std::get_if<ClosurePtr>(&a);
    const ClosurePtr* cb = std::get_if<ClosurePtr>(&b);
    if (ca || cb) {
        if (!ca || !cb || !*ca || !*cb) return false;
        return **ca == **cb;
    }

    // Neither operand is a list, object, or closure here, so this only ever
    // compares monostate/bool/double/string/OscRange against its own kind
    // (variant::operator== checks the active index first).
    return a == b;
}
} // namespace

bool oscEqual(const Value& a, const Value& b) { return equalAt(a, b, 0); }

double toDoubleLenient(const Value& v) {
    if (const double* d = std::get_if<double>(&v)) return *d;
    if (const bool* b = std::get_if<bool>(&v)) return *b ? 1.0 : 0.0;
    return 0.0;
}

bool truthy(const Value& v) {
    if (const bool* b = std::get_if<bool>(&v)) return *b;
    if (const double* d = std::get_if<double>(&v)) return *d != 0.0; // NaN != 0.0 is true
    if (const SharedString* s = std::get_if<SharedString>(&v)) return !s->empty();
    if (const ListPtr* l = std::get_if<ListPtr>(&v)) return *l && !(*l)->items.empty();
    if (const ObjectPtr* o = std::get_if<ObjectPtr>(&v)) return *o && !(*o)->items.empty();
    if (std::holds_alternative<std::monostate>(v)) return false;
    return true; // OscRange, ClosurePtr
}

bool oscComparable(const Value& a, const Value& b) {
    const bool aBool = std::holds_alternative<bool>(a);
    const bool bBool = std::holds_alternative<bool>(b);
    if (aBool || bBool) return aBool && bBool;

    if (std::holds_alternative<double>(a) && std::holds_alternative<double>(b)) return true;
    if (std::holds_alternative<SharedString>(a) && std::holds_alternative<SharedString>(b)) return true;
    if (std::holds_alternative<ListPtr>(a) && std::holds_alternative<ListPtr>(b)) return true;
    return false;
}

namespace {
Value scaleAt(double scalarValue, const Value& value, int depth) {
    if (const ListPtr* list = std::get_if<ListPtr>(&value)) {
        if (!*list) return Value{};
        std::vector<Value> out;
        out.reserve((*list)->items.size());
        checkValueDepth(++depth);
        for (const Value& v : (*list)->items) out.push_back(scaleAt(scalarValue, v, depth));
        return listValue(std::move(out));
    }
    if (std::holds_alternative<bool>(value)) return Value{};
    if (const double* d = std::get_if<double>(&value)) return Value{scalarValue * *d};
    return Value{};
}
} // namespace

Value scale(double scalarValue, const Value& value) {
    return scaleAt(scalarValue, value, 0);
}

namespace {
Value divScaleAt(const Value& value, double divisor, int depth) {
    if (const ListPtr* list = std::get_if<ListPtr>(&value)) {
        if (!*list) return Value{};
        std::vector<Value> out;
        out.reserve((*list)->items.size());
        checkValueDepth(++depth);
        for (const Value& v : (*list)->items) out.push_back(divScaleAt(v, divisor, depth));
        return listValue(std::move(out));
    }
    if (std::holds_alternative<bool>(value)) return Value{};
    if (const double* d = std::get_if<double>(&value)) {
        if (divisor == 0.0) {
            return Value{*d == 0.0 ? std::numeric_limits<double>::quiet_NaN() : std::copysign(std::numeric_limits<double>::infinity(), *d)};
        }
        return Value{*d / divisor};
    }
    return Value{};
}
} // namespace

Value divScale(const Value& value, double divisor) {
    return divScaleAt(value, divisor, 0);
}

namespace {
Value divIntoAt(double numerator, const Value& value, int depth) {
    if (const ListPtr* list = std::get_if<ListPtr>(&value)) {
        if (!*list) return Value{};
        std::vector<Value> out;
        out.reserve((*list)->items.size());
        checkValueDepth(++depth);
        for (const Value& v : (*list)->items) out.push_back(divIntoAt(numerator, v, depth));
        return listValue(std::move(out));
    }
    if (std::holds_alternative<bool>(value)) return Value{};
    if (const double* d = std::get_if<double>(&value)) {
        if (*d == 0.0) {
            return Value{numerator == 0.0 ? std::numeric_limits<double>::quiet_NaN()
                                          : std::copysign(std::numeric_limits<double>::infinity(), numerator)};
        }
        return Value{numerator / *d};
    }
    return Value{};
}
} // namespace

Value divInto(double numerator, const Value& value) {
    return divIntoAt(numerator, value, 0);
}

namespace {

// Shared body for vecAdd/vecSub: list/list recursion (zip -- truncates to
// the shorter length) plus the numeric-fallback op, everything else undef.
template <typename NumericOp>
Value vecCombine(const Value& a, const Value& b, NumericOp numericOp, int depth = 0) {
    const ListPtr* la = std::get_if<ListPtr>(&a);
    const ListPtr* lb = std::get_if<ListPtr>(&b);
    if (la && lb) {
        if (!*la || !*lb) return Value{};
        const auto& ia = (*la)->items;
        const auto& ib = (*lb)->items;
        const size_t n = std::min(ia.size(), ib.size());
        std::vector<Value> out;
        out.reserve(n);
        checkValueDepth(++depth);
        for (size_t i = 0; i < n; ++i) out.push_back(vecCombine(ia[i], ib[i], numericOp, depth));
        return listValue(std::move(out));
    }
    if (std::holds_alternative<bool>(a) || std::holds_alternative<bool>(b)) return Value{};
    const double* da = std::get_if<double>(&a);
    const double* db = std::get_if<double>(&b);
    if (da && db) return Value{numericOp(*da, *db)};
    return Value{};
}

} // namespace

Value vecAdd(const Value& a, const Value& b) {
    if (std::holds_alternative<SharedString>(a) || std::holds_alternative<SharedString>(b)) return Value{};
    return vecCombine(a, b, [](double x, double y) { return x + y; });
}

Value vecSub(const Value& a, const Value& b) {
    return vecCombine(a, b, [](double x, double y) { return x - y; });
}

// `a * b` for two lists: dot product, matrix*vector, vector*matrix or
// matrix*matrix. Undef with `*error` set to the diagnostic when the operands
// do not multiply.
//
// Only the first element of each operand decides which product is meant.
// Every failure leaves its message in `*error`; a vector*matrix failure
// inside matrix*matrix is reported once, as one message naming the row
// (OpenSCAD also prints the bare inner message first; that copy is dropped).
namespace {

using Items = ListItems;

const Items* listItems(const Value& v) {
    const ListPtr* l = std::get_if<ListPtr>(&v);
    return (l && *l) ? &(*l)->items : nullptr;
}

std::string sizeMismatch(size_t a, size_t b) {
    return "(" + std::to_string(a) + " != " + std::to_string(b) + ")";
}

// Vector `v` times matrix `m`, once |v| is known to be m's row count: one
// entry per column of m's first row.
Value vectorTimesMatrix(const Items& v, const Items& m, std::string& error) {
    const size_t cols = listItems(m[0])->size();
    std::vector<Value> out;
    out.reserve(cols);
    for (size_t i = 0; i < cols; ++i) {
        double sum = 0;
        for (size_t j = 0; j < m.size(); ++j) {
            const Items* row = listItems(m[j]);
            if (!row || row->size() != cols) {
                error = "Matrix must be rectangular. Problem at row " + std::to_string(j);
                return Value{};
            }
            const double* x = std::get_if<double>(&v[j]);
            if (!x) {
                error = "Vector must contain only numbers. Problem at index " + std::to_string(j);
                return Value{};
            }
            const double* y = std::get_if<double>(&(*row)[i]);
            if (!y) {
                error = "Matrix must contain only numbers. Problem at row " + std::to_string(j) + ", col " +
                        std::to_string(i);
                return Value{};
            }
            sum += *x * *y;
        }
        out.push_back(Value{sum});
    }
    return listValue(std::move(out));
}

Value multiplyLists(const Items& a, const Items& b, std::string& error) {
    if (a.empty() || b.empty()) {
        error = "Multiplication is undefined on empty vectors";
        return Value{};
    }
    const bool aNumber = std::holds_alternative<double>(a[0]);
    const bool bNumber = std::holds_alternative<double>(b[0]);
    const Items* aRow0 = listItems(a[0]);
    const Items* bRow0 = listItems(b[0]);

    if (aNumber && bNumber) {
        if (a.size() != b.size()) {
            error = "vector*vector requires matching lengths " + sizeMismatch(a.size(), b.size());
            return Value{};
        }
        double sum = 0;
        for (size_t i = 0; i < a.size(); ++i) {
            const double* x = std::get_if<double>(&a[i]);
            const double* y = std::get_if<double>(&b[i]);
            if (!x || !y) {
                error = "undefined operation (" + oscTypeName(a[i]) + " * " + oscTypeName(b[i]) + ")";
                return Value{};
            }
            sum += *x * *y;
        }
        return Value{sum};
    }
    if (aNumber && bRow0) {
        if (a.size() != b.size()) {
            error = "vector*matrix requires vector length to match matrix row count " +
                    sizeMismatch(a.size(), b.size());
            return Value{};
        }
        return vectorTimesMatrix(a, b, error);
    }
    if (aRow0 && bNumber) {
        if (aRow0->size() != b.size()) {
            error = "matrix*vector requires matrix column count to match vector length " +
                    sizeMismatch(aRow0->size(), b.size());
            return Value{};
        }
        std::vector<Value> out;
        out.reserve(a.size());
        for (size_t i = 0; i < a.size(); ++i) {
            const Items* row = listItems(a[i]);
            if (!row || row->size() != b.size()) {
                error = "Matrix must be rectangular. Problem at row " + std::to_string(i);
                return Value{};
            }
            double sum = 0;
            for (size_t j = 0; j < b.size(); ++j) {
                const double* x = std::get_if<double>(&(*row)[j]);
                if (!x) {
                    error = "Matrix must contain only numbers. Problem at row " + std::to_string(i) + ", col " +
                            std::to_string(j);
                    return Value{};
                }
                const double* y = std::get_if<double>(&b[j]);
                if (!y) {
                    error = "Vector must contain only numbers. Problem at index " + std::to_string(j);
                    return Value{};
                }
                sum += *x * *y;
            }
            out.push_back(Value{sum});
        }
        return listValue(std::move(out));
    }
    if (aRow0 && bRow0) {
        if (aRow0->size() != b.size()) {
            error = "matrix*matrix requires left operand column count to match right operand row count " +
                    sizeMismatch(aRow0->size(), b.size());
            return Value{};
        }
        std::vector<Value> out;
        out.reserve(a.size());
        for (size_t i = 0; i < a.size(); ++i) {
            const Items* row = listItems(a[i]);
            const size_t len = row ? row->size() : 0;
            if (len != b.size()) {
                error = "matrix*matrix left operand row length does not match right operand row count " +
                        sizeMismatch(len, b.size()) + " at row " + std::to_string(i);
                return Value{};
            }
            Value product = vectorTimesMatrix(*row, b, error);
            if (std::holds_alternative<std::monostate>(product)) {
                error += "\n\twhile processing left operand at row " + std::to_string(i);
                return product;
            }
            out.push_back(std::move(product));
        }
        return listValue(std::move(out));
    }
    error = "undefined vector*vector multiplication where first elements are types " + oscTypeName(a[0]) + " and " +
            oscTypeName(b[0]);
    return Value{};
}

} // namespace

Value matmul(const Value& a, const Value& b, std::string* error) {
    std::string message;
    const Items* la = listItems(a);
    const Items* lb = listItems(b);
    Value r = (la && lb) ? multiplyLists(*la, *lb, message) : Value{};
    if (error) *error = std::move(message);
    return r;
}

namespace {

// `count` hex digits starting at `at`, into `out`. False (leaving `out`
// untouched) if any of them is not a hex digit.
bool hexDigits(const std::string& s, size_t at, size_t count, std::uint32_t& out) {
    std::uint32_t v = 0;
    for (size_t k = 0; k < count; ++k) {
        const char c = s[at + k];
        std::uint32_t d;
        if (c >= '0' && c <= '9') d = static_cast<std::uint32_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<std::uint32_t>(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = static_cast<std::uint32_t>(c - 'A' + 10);
        else return false;
        v = (v << 4) | d;
    }
    out = v;
    return true;
}

// What a well-formed \x/\u escape contributes. A code point that cannot
// be encoded -- zero, or a lone surrogate -- becomes a SPACE rather than
// nothing or invalid UTF-8. That is the reference's behaviour, checked by
// equality since the bytes are hard to see: "\u0000" == " ", "\ud83d" ==
// " ", and "\x00" == "\u0000", all true on 2026.02.01. Note chr() does
// NOT agree -- chr(55357) is the empty string -- so the two paths differ
// deliberately.
std::string encodeEscapedCodePoint(std::uint32_t cp) {
    if (cp == 0 || (cp >= 0xD800u && cp <= 0xDFFFu) || cp > 0x10FFFFu) return " ";
    return utf8Encode(cp);
}

} // namespace

std::string unescapeStringLiteral(const std::string& raw, int* undefinedEscapes) {
    // Most strings need no work at all, and this runs on every evaluation
    // of a literal on the tree-walking path -- so don't build a second copy
    // unless there is something to change. A bare line ending counts as
    // something to change (see the loop), so CR and LF open the scan too.
    const size_t first = raw.find_first_of("\\\n\r");
    if (first == std::string::npos) return raw;

    std::string out;
    out.reserve(raw.size());
    out.append(raw, 0, first);
    for (size_t i = first; i < raw.size(); ++i) {
        // A raw line ending inside a string literal contributes NOTHING --
        // writing a string across two source lines joins them, keeping the
        // second line's indentation:
        //     s = "abcd
        //         efgh";      // -> "abcd    efgh", 12 characters
        // CR counts as a line ending too, which the reference does not do:
        // it drops only the LF, so every string wrapped in a file written
        // on Windows keeps a stray CR (len 3 for "x<CR><LF>y" there, 2
        // here). A raw CR in source is a line ending in every real file --
        // CRLF on Windows, a lone CR on a pre-OSX Mac -- and a string that
        // wants a real CR in it writes \r. Same reasoning as the backslash
        // continuation below.
        if (raw[i] == '\n' || raw[i] == '\r') continue;
        if (raw[i] != '\\' || i + 1 >= raw.size()) {
            out.push_back(raw[i]);  // a trailing lone backslash stands for itself
            continue;
        }
        const char next = raw[i + 1];
        switch (next) {
            case 'n': out.push_back('\n'); ++i; break;
            case 't': out.push_back('\t'); ++i; break;
            case 'r': out.push_back('\r'); ++i; break;
            case 'x': {
                // \xNN, exactly two hex digits, and ASCII ONLY. The
                // reference rejects anything above 0x7F -- a raw high byte
                // would not be valid UTF-8, and the rest of the string is
                // -- leaving the text to stand for itself: "\xff" is the
                // three characters x, f, f. Verified against 2026.02.01,
                // which takes \x00..\x7f and refuses \x80..\xff.
                std::uint32_t cp = 0;
                if (i + 3 < raw.size() && hexDigits(raw, i + 2, 2, cp) && cp <= 0x7Fu) {
                    out += encodeEscapedCodePoint(cp);
                    i += 3;
                    break;
                }
                if (undefinedEscapes) ++*undefinedEscapes;
                out.push_back(next);
                ++i;
                break;
            }
            case 'u':
            case 'U': {
                // \uXXXX, exactly four hex digits, or \UXXXXXX, exactly six
                // (lexer.l). No \u{...} form: the reference calls that an
                // undefined escape. \U was missing -- "\U01F600" was seven
                // characters, not one.
                const size_t n = next == 'u' ? 4 : 6;
                std::uint32_t cp = 0;
                if (i + 1 + n < raw.size() && hexDigits(raw, i + 2, n, cp)) {
                    out += encodeEscapedCodePoint(cp);
                    i += 1 + n;
                    break;
                }
                if (undefinedEscapes) ++*undefinedEscapes;
                out.push_back(next);
                ++i;
                break;
            }
            // A backslash before a line ending takes the whole thing; any
            // LF after a CR is dropped by the loop itself.
            case '\n':
            case '\r': ++i; break;
            case '\\':
            case '"': out.push_back(next); ++i; break;
            // Anything else is OpenSCAD's "Undefined escape sequence": the
            // backslash goes, the character stays, and the caller warns.
            default:
                if (undefinedEscapes) ++*undefinedEscapes;
                out.push_back(next);
                ++i;
                break;
        }
    }
    return out;
}

namespace {
// The first 7 significant digits of |v| (all[0..6]) and the power of ten of
// the first one, plus whether the first 6 round UP: correctly rounded with
// exact ties rounding up (double-conversion's ToPrecision, which OpenSCAD
// prints with). A 17-digit rendering decides every case but one: when it
// reads exactly ...5000000000 past the sixth digit, the true value may sit
// just either side of the tie, so the exact expansion settles it.
bool exactSevenDigits(double av, char all[17], int& exp10) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.16e", av);  // d.dddddddddddddddde[+-]x
    exp10 = std::atoi(std::strchr(buf, 'e') + 1);
    all[0] = buf[0];
    std::memcpy(all + 1, buf + 2, 16);
    if (all[6] == '5' && std::memcmp(all + 7, "0000000000", 10) == 0) {
        static thread_local char exact[1100];
        std::snprintf(exact, sizeof exact, "%.1000e", av);  // the exact expansion
        // exact[7] is the 7th significant digit ("d.dddddd..."); 5 or more
        // rounds up, an exact tie included.
        return exact[7] >= '5';
    }
    return all[6] >= '5';
}

// The same answer from the SHORTEST round-trip rendering D (std::to_chars,
// several times cheaper than printf), which is safe for a normal double:
// its rounding interval is ~1e-16 relative, far narrower than the 1e-6
// spacing of 7-digit decimals, so at most one 7-digit decimal lies in it.
// If the rounding boundary B (a 7-digit ...5) is in the interval, D is B
// itself; otherwise D and |v| lie on the same side of B and round alike.
// So D decides every case except D == B exactly, where |v| may be just
// either side of the tie -- returns false then, for exactSevenDigits. A
// subnormal's interval is far wider (5e-324 renders shortest as "5e-324"
// but prints as 4.94066e-324), so subnormals never come here.
bool shortestSevenDigits(double av, char all[17], int& exp10, bool& up) {
    char buf[32];
    const std::to_chars_result res = std::to_chars(buf, buf + sizeof buf, av, std::chars_format::scientific);
    int n = 0;
    const char* p = buf;
    for (; *p != 'e'; ++p)
        if (*p != '.') all[n++] = *p;
    if (n == 7 && all[6] == '5') return false;
    for (; n < 7; ++n) all[n] = '0';
    std::from_chars(p + (p[1] == '+' ? 2 : 1), res.ptr, exp10);
    up = all[6] >= '5';
    return true;
}

// The first 6 significant digits of |v|, rounded as above, and the power
// of ten of the first one.
void sixDigits(double av, char digits[6], int& exp10) {
    char all[17];
    bool up;
    if (av < std::numeric_limits<double>::min() || !shortestSevenDigits(av, all, exp10, up))
        up = exactSevenDigits(av, all, exp10);
    std::memcpy(digits, all, 6);
    if (up) {
        int k = 5;
        while (k >= 0 && digits[k] == '9') digits[k--] = '0';
        if (k >= 0) {
            ++digits[k];
        } else {  // 999999.5 -> 1000000
            digits[0] = '1';
            ++exp10;
        }
    }
}
} // namespace

// OpenSCAD's number formatting: double-conversion
// ToPrecision(v, 6) with up to 5 leading zeros and no trailing padding, so
// exponent form below 1e-5 and from 1e6 up; trailing zeros trimmed; -0 is
// 0. This used to round ties to even (123456.5 printed as 123456, not
// 123457), round twice, and print the smallest subnormals as "infe-323".
std::string formatNumber(double v) {
    if (std::isnan(v)) return "nan";
    if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
    if (v == 0.0) return "0"; // also covers -0.0 (-0.0 == 0.0 is true)

    char d[6];
    int e = 0;
    sixDigits(std::fabs(v), d, e);
    int len = 6;
    while (len > 1 && d[len - 1] == '0') --len;  // significant digits that matter
    const int point = e + 1;                    // digits before the decimal point
    std::string s = v < 0 ? "-" : "";
    if (point < -4 || point > 6) {
        s += d[0];
        if (len > 1) {
            s += '.';
            s.append(d + 1, d + len);
        }
        s += 'e';
        s += e < 0 ? '-' : '+';
        s += std::to_string(std::abs(e));
    } else if (point <= 0) {
        s += "0.";
        s.append(static_cast<size_t>(-point), '0');
        s.append(d, d + len);
    } else {
        s.append(d, d + std::min(point, len));
        if (point > len) s.append(static_cast<size_t>(point - len), '0');
        if (len > point) {
            s += '.';
            s.append(d + point, d + len);
        }
    }
    return s;
}

namespace {

// A value that is not a list or object holding elements.
std::string fmtLeaf(const Value& v) {
    if (std::holds_alternative<std::monostate>(v)) return "undef";
    if (const bool* b = std::get_if<bool>(&v)) return *b ? "true" : "false";
    if (const OscRange* r = std::get_if<OscRange>(&v)) {
        return "[" + formatNumber(r->start) + " : " + formatNumber(r->step) + " : " + formatNumber(r->end) + "]";
    }
    if (const double* d = std::get_if<double>(&v)) return formatNumber(*d);
    if (const SharedString* s = std::get_if<SharedString>(&v)) return "\"" + *s + "\"";
    if (const ClosurePtr* c = std::get_if<ClosurePtr>(&v)) {
        // The reference prints a function literal as its own source. Falling
        // back only when the closure has no node, which nothing constructs
        // today but the field is a pointer.
        if (*c && (*c)->node) return formatFunctionLiteral(*(*c)->node);
        if (*c && (*c)->decl) return "function " + (*c)->decl->name->name;
        if (*c && !(*c)->builtin.empty()) return "function " + (*c)->builtin;
        if (*c && (*c)->moduleLiteral) return (*c)->moduleLiteral->toString();
        if (*c && (*c)->moduleDecl) return "module " + (*c)->moduleDecl->name->name;
        if (*c && !(*c)->builtinModule.empty()) return "module " + (*c)->builtinModule;
    }
    return "<function-literal>"; // OscRange handled above
}

// A key printed bare: an ASCII identifier, as upstream's keyIsIdentifier.
bool isIdentKey(const std::string& k) {
    for (size_t i = 0; i < k.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(k[i]);
        if (c >= 0x80) return false;
        if (i == 0 ? !(std::isalpha(c) || c == '$' || c == '_') : !(std::isalnum(c) || c == '_')) return false;
    }
    return true;
}

} // namespace

// Iterative, with one output string: a script can nest a list a million
// levels deep, and a recursive walk overflowed the native stack printing it
// (and copied every level's text into the level above, quadratic in depth).
std::string fmtValue(const Value& v) {
    // `{ a : 1, b : "x" }`, OpenSCAD 2026.11's OEP8 spelling (upstream
    // #7200; before it, `{ a = 1; b = "x"; }`). A key that is not an
    // ASCII identifier is quoted.
    struct Level {
        const ListItems* list;                                    // or
        const std::vector<std::pair<std::string, Value>>* object;
        size_t next = 0;
    };
    std::string out;
    std::vector<Level> open;
    const Value* cur = &v;
    for (;;) {
        if (cur) {
            const ListPtr* l = std::get_if<ListPtr>(cur);
            const ObjectPtr* o = std::get_if<ObjectPtr>(cur);
            if (l && *l && !(*l)->items.empty()) {
                out += '[';
                open.push_back({&(*l)->items, nullptr});
            } else if (o && *o && !(*o)->items.empty()) {
                out += '{';
                open.push_back({nullptr, &(*o)->items});
            } else {
                out += l ? "[]" : o ? "{ }" : fmtLeaf(*cur);
            }
            cur = nullptr;
        }
        if (open.empty()) return out;
        Level& top = open.back();
        if (top.list) {
            if (top.next == top.list->size()) {
                out += ']';
                open.pop_back();
                continue;
            }
            if (top.next) out += ", ";
            cur = &(*top.list)[top.next++];
        } else {
            if (top.next == top.object->size()) {
                out += " }";
                open.pop_back();
                continue;
            }
            const auto& [key, val] = (*top.object)[top.next++];
            out += top.next == 1 ? " " : ", ";
            out += isIdentKey(key) ? key : "\"" + key + "\"";
            out += " : ";
            cur = &val;
        }
    }
}

// (Range::numValues()'s own count, closed-form) -- 1 + floor((end-start)/step),
// the same epsilon IterableValues::inRange uses so this agrees exactly with
// how many elements a lazy walk of the same range would actually produce.
// nullopt for a step of 0 or a direction that disagrees with start/end (a
// naturally-empty range -- 0 elements, never "too many").
std::optional<size_t> rangeElementCount(const OscRange& r) {
    // Zero step, wrong direction, or a NaN anywhere: nothing to iterate, and
    // the reference says nothing about it -- `[for (i = [nan:1:-1]) i]` is
    // [] with no warning there. BOSL2 reaches exactly that through
    // list_rotate() on an empty list, where ((n % 0) + 0) % 0 is NaN.
    constexpr double kCap = 4294967295.0;
    // A zero step never reaches its end: the reference (RangeType::
    // numValues) counts it as ascending, so it is the uint32 ceiling --
    // "too many elements (4294967295)" -- when start < end, an infinite end
    // included (`[0:0:1/0]`), and empty, silently, otherwise (`[0:0:0]`,
    // `[5:0:0]`, a NaN bound).
    if (r.step == 0.0) return r.start < r.end ? std::optional<size_t>(static_cast<size_t>(kCap)) : std::nullopt;
    if (r.isEmpty()) return std::nullopt;

    const double count = std::floor((r.end - r.start) / r.step + 1e-10) + 1.0;

    // Casting a double past size_t's range is undefined, and the platforms
    // disagree about it in opposite directions: x86_64 wraps to 2^63 -- the
    // "too many elements (9223372036854775809)" a CI run reported -- while
    // arm64 produced something small enough that an INFINITE range iterated
    // forever instead of being rejected. Neither is a wrong number so much
    // as an unpredictable one.
    //
    // Clamp to what the reference reports for such a range, its own uint32
    // ceiling: `[0:1:1/0]` warns "too many elements (4294967295)" there and
    // yields [].
    if (!(count < kCap)) return static_cast<size_t>(kCap);
    return static_cast<size_t>(count);
}

IterableValues expandIterable(const Value& v, const RangeTooManyFn& onTooMany) {
    if (std::holds_alternative<std::monostate>(v)) return IterableValues{};
    if (const OscRange* r = std::get_if<OscRange>(&v)) {
        const std::optional<size_t> count = rangeElementCount(*r);
        if (count && *count >= 1'000'000) {
            if (onTooMany) onTooMany(*count);
            return IterableValues{};
        }
        // A step pointing away from the end yields nothing, and that is
        // almost always a typo -- but the warning for it belongs to the
        // range's CONSTRUCTION, not its iteration: only the range literal
        // knows whether the author chose the step or the parser supplied
        // it. See Evaluator::applyRange.
        // Lazy -- IterableValues itself reproduces this exact
        // termination condition (a zero step is naturally empty: neither
        // `x <= end` nor `x >= end` branch ever fires for it) without
        // building a vector here.
        return IterableValues{r->start, r->step, r->end, count.value_or(0)};
    }
    if (const ObjectPtr* o = std::get_if<ObjectPtr>(&v)) {
        std::vector<Value> out;
        if (*o) {
            for (const auto& [key, val] : (*o)->items) out.push_back(Value{key});
        }
        return IterableValues{std::move(out)};
    }
    if (const SharedString* s = std::get_if<SharedString>(&v)) {
        // Characters, not bytes -- `[for (c = "aé—z") c]` yields four.
        std::vector<Value> out;
        for (std::string& ch : utf8Chars(*s)) out.push_back(Value{std::move(ch)});
        return IterableValues{std::move(out)};
    }
    if (const ListPtr* l = std::get_if<ListPtr>(&v)) {
        return *l ? IterableValues{*l} : IterableValues{};
    }
    return IterableValues{std::vector<Value>{v}}; // bare scalar -> single-element list
}

void appendEachInto(std::vector<Value>& out, const Value& v) {
    if (const ListPtr* l = std::get_if<ListPtr>(&v); l && *l) {
        for (const Value& x : (*l)->items) out.push_back(x);
        return;
    }
    // A string and a range expand too, not just a list: the reference gives
    // ["1", "2"] for `[each "12"]` and [0, 1, 2] for `[each [0:2]]`, where
    // this used to hand back the string and the range whole. Reusing the
    // expansion `for` already does keeps the two agreeing -- `[for (x = c)
    // x]` was right over a string while `[each c]` was not, which is what
    // broke BOSL2's str_strip(): _str_count_leading tests
    // `in_list(s[i], [each c])` and so never matched a character.
    //
    // A number, a boolean and an object stay whole (`[each 5]` is [5]), and
    // undef contributes nothing.
    if (std::holds_alternative<SharedString>(v) || std::holds_alternative<OscRange>(v)) {
        for (const Value& x : expandIterable(v, nullptr)) out.push_back(x);
        return;
    }
    if (!std::holds_alternative<std::monostate>(v)) out.push_back(v);
}

void ListBuilder::appendEach(const Value& v) {
    if (const ListPtr* l = std::get_if<ListPtr>(&v); l && *l) {
        if (!seed && rest.empty() && !tail) {
            seed = *l;
            return;
        }
        if (!(*l)->items.empty()) {
            // Held, not copied: if nothing follows, it is prepended to.
            flushTail();
            tail = *l;
            return;
        }
    }
    flushTail();
    appendEachInto(rest, v);
}

void ListBuilder::flushTail() {
    if (!tail) return;
    rest.insert(rest.end(), tail->items.begin(), tail->items.end());
    tail.reset();
}

ListPtr ListBuilder::finish() {
    if (seed) {
        flushTail();
        return listAppend(seed, std::move(rest));
    }
    if (tail) return listPrepend(std::move(rest), tail);
    return makeList(std::move(rest));
}

const uint32_t* ValueObject::buildIndex() const {
    const size_t mask = std::bit_ceil(2 * items.size()) - 1;   // load factor at most 1/2
    auto* table = new uint32_t[mask + 2]();
    table[0] = static_cast<uint32_t>(mask);
    for (size_t i = 0; i < items.size(); ++i) {
        size_t h = std::hash<std::string_view>{}(items[i].first) & mask;
        while (table[1 + h]) h = (h + 1) & mask;
        table[1 + h] = static_cast<uint32_t>(i + 1);
    }
    const uint32_t* expected = nullptr;
    if (index_.compare_exchange_strong(expected, table, std::memory_order_acq_rel)) return table;
    delete[] table;   // another thread built it first
    return expected;
}

const Value* ValueObject::find(std::string_view key) const {
    if (items.size() < kIndexMin) {
        for (const auto& [k, v] : items) {
            if (k == key) return &v;
        }
        return nullptr;
    }
    const uint32_t* table = index_.load(std::memory_order_acquire);
    if (!table) table = buildIndex();
    const size_t mask = table[0];
    for (size_t h = std::hash<std::string_view>{}(key) & mask; const uint32_t slot = table[1 + h]; h = (h + 1) & mask) {
        if (items[slot - 1].first == key) return &items[slot - 1].second;
    }
    return nullptr;
}

const Value& ListItems::at(size_t i) const {
    if (i >= n_) throw std::out_of_range("list index out of range");
    return data()[i];
}

thread_local int ValueDepthGuard::depth_ = 0;

void throwValueTooDeep() {
    throw ValueTooDeep("a list or object nested more than " + std::to_string(kMaxValueDepth) + " levels deep");
}

ValueDepthGuard::ValueDepthGuard() {
    if (++depth_ > kMaxValueDepth) {
        --depth_;
        throwValueTooDeep();
    }
}

namespace {

// Freeing a list frees its elements, and a list among them frees its own:
// natively recursive, a level at a time, so a list a script nested a million
// levels deep overflowed the stack when it died. Up to kFreeInPlace levels
// free as before; a list or object met deeper than that is set aside, and
// the outermost free empties the pile, one at a time, each of those again
// free in place to that depth. The common case, shallow nesting, never
// touches the pile.
constexpr int kFreeInPlace = 64;
thread_local int tFreeDepth = 0;
thread_local std::vector<Value> tSetAside;

class FreeLevel {
public:
    FreeLevel() { ++tFreeDepth; }
    ~FreeLevel() {
        if (tFreeDepth == 1) {
            // Each popped value dies at the end of its turn, still inside
            // this level, so whatever it sets aside lands back here.
            while (!tSetAside.empty()) {
                Value dying = std::move(tSetAside.back());
                tSetAside.pop_back();
            }
        }
        --tFreeDepth;
    }
    FreeLevel(const FreeLevel&) = delete;
    FreeLevel& operator=(const FreeLevel&) = delete;
    bool deep() const { return tFreeDepth > kFreeInPlace; }
};

void setAsideIfNested(Value& v) {
    if (std::holds_alternative<ListPtr>(v) || std::holds_alternative<ObjectPtr>(v)) tSetAside.push_back(std::move(v));
}

} // namespace

// The elements are destroyed inside the body, not by the member destructor
// that runs after it, so that FreeLevel counts the levels below this one.
namespace {
bool holdsNested(const std::vector<Value>& v) {
    for (const Value& x : v)
        if (std::holds_alternative<ListPtr>(x) || std::holds_alternative<ObjectPtr>(x)) return true;
    return false;
}
} // namespace

ListBuffer::~ListBuffer() {
    if (!holdsNested(v)) return;   // [x, y, z]: nothing below to count
    const FreeLevel level;
    if (level.deep())
        for (Value& x : v) setAsideIfNested(x);
    v.clear();
}

ValueObject::~ValueObject() {
    {
        const FreeLevel level;
        if (level.deep())
            for (auto& kv : items) setAsideIfNested(kv.second);
        items.clear();
    }
    delete[] index_.load(std::memory_order_relaxed);
}

namespace {
struct ListBlock {
    ValueList list;
    ListBuffer buffer;
};
} // namespace

// A new list viewing slots[front..]: slots[0, front) are spare room for
// prepending (undef). One allocation for the list and its buffer together.
ListPtr makeListWithRoom(std::vector<Value> slots, size_t front) {
    auto block = std::make_shared<ListBlock>();
    ListBuffer& buf = block->buffer;
    buf.v = std::move(slots);
    buf.lo.store(static_cast<uint32_t>(front), std::memory_order_relaxed);
    buf.used.store(static_cast<uint32_t>(buf.v.size()), std::memory_order_relaxed);
    ListItems& view = block->list.items;
    view.buf_ = &buf;
    view.data_ = buf.v.data() + front;
    view.n_ = buf.v.size() - front;
    return ListPtr(block, &block->list);   // shares the block's ownership
}

ListPtr makeList(std::vector<Value> items) { return makeListWithRoom(std::move(items), 0); }

// A new list viewing n elements of base's buffer from `data`, keeping alive
// whatever owns that buffer.
ListPtr listViewOf(const ListPtr& base, ListBuffer* buf, const Value* data, size_t n) {
    const ListItems& items = base->items;
    auto list = std::make_shared<ValueList>();
    ListItems& view = list->items;
    view.keep_ = items.keep_ ? items.keep_ : std::shared_ptr<const void>(base);
    view.buf_ = buf;
    view.data_ = data;
    view.n_ = n;
    return list;
}

ListPtr listAppend(const ListPtr& base, std::vector<Value>&& extra) {
    if (!base) return makeList(std::move(extra));
    if (extra.empty()) return base;
    const ListItems& items = base->items;
    const size_t n = items.n_, k = extra.size();
    if (ListBuffer* buf = items.buf_) {
        const size_t end = static_cast<size_t>(items.data_ - buf->v.data()) + n;
        if (buf->v.capacity() - end >= k && end + k <= UINT32_MAX) {
            uint32_t expected = static_cast<uint32_t>(end);
            if (buf->used.compare_exchange_strong(expected, static_cast<uint32_t>(end + k),
                                                  std::memory_order_acq_rel)) {
                // This list ended at the buffer's frontier and now owns the
                // slots after it. Within capacity, push_back never
                // reallocates, so every other view's elements stay put.
                for (Value& x : extra) buf->v.push_back(std::move(x));
                return listViewOf(base, buf, items.data_, n + k);
            }
        }
    }
    // Copy: a fresh buffer with half again the room if this list has been
    // appended to before (the accumulator case), exactly sized if not.
    const bool growing = items.buf_ && items.buf_->fromAppend;
    std::vector<Value> out;
    out.reserve(growing ? (n + k) + (n + k) / 2 + 1 : n + k);
    out.insert(out.end(), items.begin(), items.end());
    for (Value& x : extra) out.push_back(std::move(x));
    ListPtr list = makeList(std::move(out));
    list->items.buf_->fromAppend = true;
    return list;
}

ListPtr listPrepend(std::vector<Value>&& extra, const ListPtr& base) {
    if (!base) return makeList(std::move(extra));
    if (extra.empty()) return base;
    const ListItems& items = base->items;
    const size_t n = items.n_, k = extra.size();
    if (ListBuffer* buf = items.buf_) {
        const size_t start = static_cast<size_t>(items.data_ - buf->v.data());
        uint32_t expected = static_cast<uint32_t>(start);
        if (start >= k && buf->lo.compare_exchange_strong(expected, static_cast<uint32_t>(start - k),
                                                          std::memory_order_acq_rel)) {
            // This list started at the buffer's front frontier and now owns
            // the k spare slots before it, which no view has ever seen.
            Value* slot = buf->v.data() + (start - k);
            for (size_t i = 0; i < k; ++i) slot[i] = std::move(extra[i]);
            return listViewOf(base, buf, slot, n + k);
        }
    }
    // Copy, as listAppend does, but with the room in front.
    const bool growing = items.buf_ && items.buf_->fromPrepend;
    const size_t total = n + k, room = growing ? total / 2 + 1 : 0;
    std::vector<Value> out;
    out.reserve(room + total);
    out.resize(room);
    for (Value& x : extra) out.push_back(std::move(x));
    out.insert(out.end(), items.begin(), items.end());
    ListPtr list = makeListWithRoom(std::move(out), room);
    list->items.buf_->fromPrepend = true;
    return list;
}

} // namespace oscadeval
