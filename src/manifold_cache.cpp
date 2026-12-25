#include "openscad_cpp_evaluator/manifold_cache.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string_view>

namespace oscadeval {

std::optional<CachedSubtree> ManifoldCache::get(const std::string& key) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = entries_.find(key);
    if (it == entries_.end()) return std::nullopt;
    it->second.lastUsed = generation_;
    return it->second.value;
}

void ManifoldCache::put(std::string key, std::vector<ColoredBody> bodies, std::vector<std::string> warnings,
                        std::vector<std::pair<uint32_t, uint32_t>> attribution) {
    std::lock_guard<std::mutex> lock(mutex_);
    entries_[std::move(key)] = Entry{
        CachedSubtree{std::move(bodies), std::move(warnings), std::move(attribution)}, generation_};
}

void ManifoldCache::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    entries_.clear();
}

void ManifoldCache::touch(const std::string& key) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = entries_.find(key);
    if (it != entries_.end()) it->second.lastUsed = generation_;
}

void ManifoldCache::beginRender() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    if (keepRenders_ == 0) return;
    for (auto it = entries_.begin(); it != entries_.end();) {
        if (generation_ - it->second.lastUsed > keepRenders_) it = entries_.erase(it);
        else ++it;
    }
}

size_t ManifoldCache::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_.size();
}

namespace {

// Appends `s`'s length then a ':' then `s` itself -- a netstring-style
// length prefix so concatenating several of these back to back (as every
// composite appendCanon()/cacheKey() case below does) can never be
// ambiguous, regardless of what bytes `s` itself contains.
void appendLenPrefixed(std::string& out, std::string_view s) {
    out += std::to_string(s.size());
    out += ':';
    out += s;
}

void appendHex(std::string& out, double d) {
    uint64_t bits;
    std::memcpy(&bits, &d, sizeof(bits));
    for (int i = 60; i >= 0; i -= 4) out += "0123456789abcdef"[(bits >> i) & 15];
}

// A child's key goes into its parent's as a 128-bit digest (two unrelated
// 64-bit hashes), not verbatim: verbatim, every ancestor copied the whole
// subtree again, so keying a deep tree was quadratic. The cache lives in
// one process, so std::hash being per-process does not matter.
void appendDigest(std::string& out, std::string_view s) {
    uint64_t mix = 0x9E3779B97F4A7C15ULL ^ s.size();   // eight bytes a step, not one
    size_t i = 0;
    for (uint64_t w; i + 8 <= s.size(); i += 8) {
        std::memcpy(&w, s.data() + i, 8);
        mix = (mix ^ w) * 0xff51afd7ed558ccdULL;
        mix ^= mix >> 32;
    }
    for (; i < s.size(); ++i) mix = (mix ^ static_cast<unsigned char>(s[i])) * 0xc4ceb9fe1a85ec53ULL;
    for (uint64_t h : {static_cast<uint64_t>(std::hash<std::string_view>{}(s)), mix})
        for (int i = 60; i >= 0; i -= 4) out += "0123456789abcdef"[(h >> i) & 15];
}

// Appended straight onto `out`, with no string per value: every encoding
// below ends unambiguously on its own (a tag, then fixed-width hex, a
// length-prefixed string or a counted, closed list), so a run of them
// back to back never needs a length of its own.
void appendCanon(std::string& out, const Value& v, int depth = 0) {
    std::visit(
        [&out, depth](const auto& val) {
            using T = std::decay_t<decltype(val)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                out += 'u';
            } else if constexpr (std::is_same_v<T, bool>) {
                // Tagged distinctly from double -- see the header comment's
                // note on the reference's own False==0 collision bug.
                out += val ? "bT" : "bF";
            } else if constexpr (std::is_same_v<T, double>) {
                out += 'd';
                appendHex(out, val);
            } else if constexpr (std::is_same_v<T, SharedString>) {
                out += 's';
                appendLenPrefixed(out, val);
            } else if constexpr (std::is_same_v<T, ListPtr>) {
                out += 'L';
                out += std::to_string(val ? val->items.size() : 0);
                out += '(';
                checkValueDepth(depth + 1);
                if (val)
                    for (const Value& item : val->items) appendCanon(out, item, depth + 1);
                out += ')';
            } else if constexpr (std::is_same_v<T, OscRange>) {
                out += 'r';
                appendHex(out, val.start);
                appendHex(out, val.step);
                appendHex(out, val.end);
            } else if constexpr (std::is_same_v<T, ObjectPtr>) {
                // Preserves the object's own insertion order rather than
                // sorting -- oscEqual() is itself order-sensitive (doc:
                // object() entry), so two values oscEqual() would call
                // equal already share the same order.
                out += 'O';
                out += std::to_string(val ? val->items.size() : 0);
                out += '(';
                checkValueDepth(depth + 1);
                if (val) {
                    for (const auto& [k, vv] : val->items) {
                        appendLenPrefixed(out, k);
                        appendCanon(out, vv, depth + 1);
                    }
                }
                out += ')';
            } else { // ClosurePtr
                char buf[32];
                std::snprintf(buf, sizeof(buf), "F%p;", val ? static_cast<const void*>(val->node) : nullptr);
                out += buf;
            }
        },
        v);
}

// True if `v` is a function literal, or a list/object holding one at any
// depth. Drives CSGNode::keyHasClosure -- see its doc comment for why a
// closure cannot be keyed.
bool valueHasClosure(const Value& v, int depth = 0) {
    return std::visit(
        [depth](const auto& val) -> bool {
            using T = std::decay_t<decltype(val)>;
            if constexpr (std::is_same_v<T, ClosurePtr>) {
                return true;
            } else if constexpr (std::is_same_v<T, ListPtr>) {
                if (!val) return false;
                checkValueDepth(depth + 1);
                for (const Value& item : val->items)
                    if (valueHasClosure(item, depth + 1)) return true;
                return false;
            } else if constexpr (std::is_same_v<T, ObjectPtr>) {
                if (!val) return false;
                checkValueDepth(depth + 1);
                for (const auto& [k, vv] : val->items)
                    if (valueHasClosure(vv, depth + 1)) return true;
                return false;
            } else {
                return false;
            }
        },
        v);
}

void appendParams(std::string& out, const CSGParams& params) {
    // params is an unordered_map -- iteration order is arbitrary, so it
    // must be sorted for the key to be a pure function of content (not of
    // hash-bucket layout).
    std::vector<const CSGParams::value_type*> entries;
    entries.reserve(params.size());
    // Not a "$" param: it is for the .csg writer, and changes no geometry.
    for (const auto& e : params)
        if (e.first[0] != '$') entries.push_back(&e);
    std::sort(entries.begin(), entries.end(), [](const auto* a, const auto* b) { return a->first < b->first; });
    out += 'P';
    out += std::to_string(entries.size());
    out += '(';
    for (const auto* e : entries) {
        appendLenPrefixed(out, e->first);
        appendCanon(out, e->second);
    }
    out += ')';
}

} // namespace

namespace {
// One node's key, from its children's keys, which must already be set.
void keyNode(CSGNode& node) {
    bool hasClosure = false;
    for (const auto& [k, v] : node.params) {
        if (valueHasClosure(v)) { hasClosure = true; break; }
    }

    std::string out = "N(";
    appendLenPrefixed(out, node.kind);
    out += node.isBuiltin ? "1" : "0";
    appendParams(out, node.params);
    out += std::to_string(node.children.size()) + "[";
    for (const auto& c : node.children) {
        appendDigest(out, *c->cachedKey);
        // A closure anywhere below poisons this key too: it is built from
        // the children's keys.
        hasClosure = hasClosure || c->keyHasClosure;
    }
    out += "])";
    node.keyHasClosure = hasClosure;
    node.cachedKey = std::move(out);
}
} // namespace

const std::string& cacheKey(CSGNode& root) {
    // Children first, with a heap stack: a tree may be kMaxCsgTreeDepth deep.
    std::vector<CSGNode*> stack{&root};
    while (!stack.empty()) {
        CSGNode& n = *stack.back();
        if (n.cachedKey) { stack.pop_back(); continue; }
        bool ready = true;
        for (const auto& c : n.children) {
            if (!c->cachedKey) { stack.push_back(c.get()); ready = false; }
        }
        if (ready) { keyNode(n); stack.pop_back(); }
    }
    return *root.cachedKey;
}

} // namespace oscadeval
