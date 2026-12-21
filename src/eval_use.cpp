#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"

#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/reassign.hpp"
#include "openscad_cpp_parser/ast/declarations.hpp"
#include "openscad_cpp_parser/ast/expression.hpp"
#include "openscad_cpp_parser/ast/module_instantiation.hpp"
#include "openscad_cpp_parser/ast/vector_element.hpp"

#include "openscad_cpp_evaluator/value.hpp"

#include <algorithm>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace oscadeval {

ResolvedUseScopes resolveUseScopes(const std::vector<std::unique_ptr<oscad::ASTNode>>& ownNodes,
                                    const std::string& currentFile, const std::function<void(const std::string&)>& logFn) {
    // Borrow, then share the one implementation: nothing here needs
    // ownership, and the cached-include path (ParsedProgram) only ever has
    // borrowed nodes to offer.
    std::vector<const oscad::ASTNode*> borrowed;
    borrowed.reserve(ownNodes.size());
    for (const auto& n : ownNodes) borrowed.push_back(n.get());
    return resolveUseScopes(borrowed, currentFile, logFn);
}

namespace {

namespace fs = std::filesystem;
using oscad::ASTNode;
using oscad::NodeKind;

// What OpenSCAD's lexer and parser warn about under `n`: every string
// literal holding an undefined escape (and how many), and every name
// assigned twice in one of its nested statement lists (module bodies, child
// blocks, if/for/let bodies -- each a parser scope). No generic child walk
// exists, so this names each node's children; a node kind it does not know
// contributes nothing. Order is fixed by the caller.
struct ParseScan {
    std::vector<std::pair<const oscad::StringLiteral*, int>> found;
    std::vector<Reassignment> reassigned;

    template <typename List>
    void all(const List& list) {
        for (const auto& c : list) node(c.get());
    }
    template <typename List>
    void stmts(const List& list) {
        if (list.size() >= 2) {
            std::vector<const ASTNode*> raw;
            raw.reserve(list.size());
            for (const auto& c : list) raw.push_back(c.get());
            mergeReassignments(raw, &reassigned);
        }
        all(list);
    }
    template <typename Assignments>
    void assignments(const Assignments& list) {
        for (const auto& a : list) node(a->expr.get());
    }
    template <typename T>
    void unary(const ASTNode& n) { node(static_cast<const T&>(n).expr.get()); }
    template <typename T>
    void binary(const ASTNode& n) {
        node(static_cast<const T&>(n).left.get());
        node(static_cast<const T&>(n).right.get());
    }
    template <typename T>
    void modifier(const ASTNode& n) { node(static_cast<const T&>(n).child.get()); }
    template <typename T>
    void argsBody(const ASTNode& n) {
        all(static_cast<const T&>(n).arguments);
        node(static_cast<const T&>(n).body.get());
    }
    template <typename T>
    void argsChildren(const ASTNode& n) {
        all(static_cast<const T&>(n).arguments);
        stmts(static_cast<const T&>(n).children);
    }

    void node(const ASTNode* n) {
        if (!n) return;
        switch (n->kind()) {
            case NodeKind::StringLiteral: {
                const auto& lit = static_cast<const oscad::StringLiteral&>(*n);
                if (lit.val.find('\\') == std::string::npos) return;
                int count = 0;
                unescapeStringLiteral(lit.val, &count);
                if (count) found.emplace_back(&lit, count);
                return;
            }
            case NodeKind::RangeLiteral: {
                const auto& r = static_cast<const oscad::RangeLiteral&>(*n);
                node(r.start.get());
                node(r.step.get());
                node(r.end.get());
                return;
            }
            case NodeKind::PositionalArgument: node(static_cast<const oscad::PositionalArgument&>(*n).expr.get()); return;
            case NodeKind::NamedArgument: node(static_cast<const oscad::NamedArgument&>(*n).expr.get()); return;
            case NodeKind::ParameterDeclaration:
                node(static_cast<const oscad::ParameterDeclaration&>(*n).defaultValue.get());
                return;
            case NodeKind::Assignment: node(static_cast<const oscad::Assignment&>(*n).expr.get()); return;
            case NodeKind::CommentedExpr: node(static_cast<const oscad::CommentedExpr&>(*n).expr.get()); return;
            case NodeKind::LetOp: {
                const auto& l = static_cast<const oscad::LetOp&>(*n);
                assignments(l.assignments);
                node(l.body.get());
                return;
            }
            case NodeKind::EchoOp: argsBody<oscad::EchoOp>(*n); return;
            case NodeKind::AssertOp: argsBody<oscad::AssertOp>(*n); return;
            case NodeKind::ProfileTimeOp: argsBody<oscad::ProfileTimeOp>(*n); return;
            case NodeKind::FunctionLiteral: {
                const auto& f = static_cast<const oscad::FunctionLiteral&>(*n);
                all(f.parameters);
                node(f.body.get());
                return;
            }
            case NodeKind::ModuleLiteral: node(static_cast<const oscad::ModuleLiteral&>(*n).decl.get()); return;
            case NodeKind::UnaryMinusOp: unary<oscad::UnaryMinusOp>(*n); return;
            case NodeKind::LogicalNotOp: unary<oscad::LogicalNotOp>(*n); return;
            case NodeKind::BitwiseNotOp: unary<oscad::BitwiseNotOp>(*n); return;
            case NodeKind::AdditionOp: binary<oscad::AdditionOp>(*n); return;
            case NodeKind::SubtractionOp: binary<oscad::SubtractionOp>(*n); return;
            case NodeKind::MultiplicationOp: binary<oscad::MultiplicationOp>(*n); return;
            case NodeKind::DivisionOp: binary<oscad::DivisionOp>(*n); return;
            case NodeKind::ModuloOp: binary<oscad::ModuloOp>(*n); return;
            case NodeKind::ExponentOp: binary<oscad::ExponentOp>(*n); return;
            case NodeKind::BitwiseAndOp: binary<oscad::BitwiseAndOp>(*n); return;
            case NodeKind::BitwiseOrOp: binary<oscad::BitwiseOrOp>(*n); return;
            case NodeKind::BitwiseShiftLeftOp: binary<oscad::BitwiseShiftLeftOp>(*n); return;
            case NodeKind::BitwiseShiftRightOp: binary<oscad::BitwiseShiftRightOp>(*n); return;
            case NodeKind::LogicalAndOp: binary<oscad::LogicalAndOp>(*n); return;
            case NodeKind::LogicalOrOp: binary<oscad::LogicalOrOp>(*n); return;
            case NodeKind::EqualityOp: binary<oscad::EqualityOp>(*n); return;
            case NodeKind::InequalityOp: binary<oscad::InequalityOp>(*n); return;
            case NodeKind::GreaterThanOp: binary<oscad::GreaterThanOp>(*n); return;
            case NodeKind::GreaterThanOrEqualOp: binary<oscad::GreaterThanOrEqualOp>(*n); return;
            case NodeKind::LessThanOp: binary<oscad::LessThanOp>(*n); return;
            case NodeKind::LessThanOrEqualOp: binary<oscad::LessThanOrEqualOp>(*n); return;
            case NodeKind::TernaryOp: {
                const auto& t = static_cast<const oscad::TernaryOp&>(*n);
                node(t.condition.get());
                node(t.trueExpr.get());
                node(t.falseExpr.get());
                return;
            }
            case NodeKind::PrimaryCall: {
                const auto& c = static_cast<const oscad::PrimaryCall&>(*n);
                node(c.left.get());
                all(c.arguments);
                return;
            }
            case NodeKind::PrimaryIndex: {
                const auto& i = static_cast<const oscad::PrimaryIndex&>(*n);
                node(i.left.get());
                node(i.index.get());
                return;
            }
            case NodeKind::PrimaryMember: node(static_cast<const oscad::PrimaryMember&>(*n).left.get()); return;
            case NodeKind::RenderExpression: argsChildren<oscad::RenderExpression>(*n); return;
            case NodeKind::ListCompLet: {
                const auto& l = static_cast<const oscad::ListCompLet&>(*n);
                assignments(l.assignments);
                node(l.body.get());
                return;
            }
            case NodeKind::ListCompEach: node(static_cast<const oscad::ListCompEach&>(*n).body.get()); return;
            case NodeKind::ListCompFor: {
                const auto& f = static_cast<const oscad::ListCompFor&>(*n);
                assignments(f.assignments);
                node(f.body.get());
                return;
            }
            case NodeKind::ListCompCFor: {
                const auto& f = static_cast<const oscad::ListCompCFor&>(*n);
                assignments(f.inits);
                node(f.condition.get());
                assignments(f.incrs);
                node(f.body.get());
                return;
            }
            case NodeKind::ListCompIf: {
                const auto& i = static_cast<const oscad::ListCompIf&>(*n);
                node(i.condition.get());
                node(i.trueExpr.get());
                return;
            }
            case NodeKind::ListCompIfElse: {
                const auto& i = static_cast<const oscad::ListCompIfElse&>(*n);
                node(i.condition.get());
                node(i.trueExpr.get());
                node(i.falseExpr.get());
                return;
            }
            case NodeKind::ListComprehension: all(static_cast<const oscad::ListComprehension&>(*n).elements); return;
            case NodeKind::ModularCall: argsChildren<oscad::ModularCall>(*n); return;
            case NodeKind::ModularFor: {
                const auto& f = static_cast<const oscad::ModularFor&>(*n);
                assignments(f.assignments);
                stmts(f.body);
                return;
            }
            case NodeKind::ModularIntersectionFor: {
                const auto& f = static_cast<const oscad::ModularIntersectionFor&>(*n);
                assignments(f.assignments);
                stmts(f.body);
                return;
            }
            case NodeKind::ModularLet: {
                const auto& l = static_cast<const oscad::ModularLet&>(*n);
                assignments(l.assignments);
                stmts(l.children);
                return;
            }
            case NodeKind::ModularEcho: argsChildren<oscad::ModularEcho>(*n); return;
            case NodeKind::ModularAssert: argsChildren<oscad::ModularAssert>(*n); return;
            case NodeKind::ModularIf: {
                const auto& i = static_cast<const oscad::ModularIf&>(*n);
                node(i.condition.get());
                stmts(i.trueBranch);
                return;
            }
            case NodeKind::ModularIfElse: {
                const auto& i = static_cast<const oscad::ModularIfElse&>(*n);
                node(i.condition.get());
                stmts(i.trueBranch);
                stmts(i.falseBranch);
                return;
            }
            case NodeKind::ModularModifierShowOnly: modifier<oscad::ModularModifierShowOnly>(*n); return;
            case NodeKind::ModularModifierHighlight: modifier<oscad::ModularModifierHighlight>(*n); return;
            case NodeKind::ModularModifierBackground: modifier<oscad::ModularModifierBackground>(*n); return;
            case NodeKind::ModularModifierDisable: modifier<oscad::ModularModifierDisable>(*n); return;
            case NodeKind::ModuleDeclaration: {
                const auto& d = static_cast<const oscad::ModuleDeclaration&>(*n);
                all(d.parameters);
                stmts(d.children);
                return;
            }
            case NodeKind::FunctionDeclaration: {
                const auto& d = static_cast<const oscad::FunctionDeclaration&>(*n);
                all(d.parameters);
                node(d.expr.get());
                return;
            }
            default: return;   // identifiers, other literals, references, use/include, comments
        }
    }
};

std::string normalPath(const std::string& p) {
    std::error_code ec;
    const fs::path given = oscad::pathFromUtf8(p);
    fs::path abs = fs::absolute(given, ec);
    return oscad::utf8GenericFromPath((ec ? given : abs).lexically_normal());
}

// Each file's top-level list, merged before any scope is built (see
// mergeReassignments, reassign.hpp), so the compiler, the VM and the scope
// tables all see one assignment per name. This is where an
// include<>'d library's defaults meet the main file's overrides.
//
// Warnings follow parser.y's rules exactly. The deliberate silence is the
// main file overriding an included file's variable: that is configuration,
// not a mistake. Two different included files overriding each other are
// silent too.
//
// `warnings`, when given, receives the file's parse-time warnings in the
// order OpenSCAD's parser prints them: statement by statement, each
// statement's undefined string escapes and the reassignments in its bodies,
// in source order, then the reassignment it makes.
std::vector<const oscad::ASTNode*> mergeTopLevel(const std::vector<const oscad::ASTNode*>& nodes,
                                                 const std::string& mainFile, std::vector<std::string>* warnings) {
    std::vector<Reassignment> found;
    auto merged = mergeReassignments(nodes, &found);
    if (!warnings) return merged ? *merged : nodes;
    const std::string main = normalPath(mainFile);
    auto reassignment = [&](const Reassignment& r, std::vector<std::pair<int, std::string>>& out) {
        const std::string prevFile = normalPath(r.first->origin);
        const std::string currFile = normalPath(r.here->origin);
        std::string where;   // the file named in the message, if not the main one
        bool warnIt = false;
        if (prevFile == main && currFile == main) {
            warnIt = true;
        } else if (prevFile == currFile) {
            warnIt = r.first->line != r.here->line;   // equal: one file included twice
            where = prevFile;
        } else if (prevFile == main) {
            warnIt = true;   // the main file's value overwritten by an include
            where = prevFile;
        }
        if (!warnIt) return;
        std::string msg = "\"" + r.name + "\" was assigned on line " + std::to_string(r.first->line);
        if (!where.empty()) {
            msg += " of \"" + relativeTo(where, documentRoot()) + "\"";   // quoted: upstream streams an fs::path
        }
        // Keyed where the parser reduces the assignment, after its own escapes.
        out.emplace_back(r.here->end_offset, formatWarning(msg + " but was overwritten", r.here, {}));
    };
    // `found` is in statement order, so one cursor pairs each with its node.
    size_t next = 0;
    std::vector<std::pair<int, std::string>> lines;
    for (const oscad::ASTNode* n : nodes) {
        // Within one statement (one file): source order, the lexer's.
        ParseScan scan;
        scan.node(n);
        for (const auto& [lit, count] : scan.found)
            for (int k = 0; k < count; ++k)
                lines.emplace_back(lit->position().start_offset,
                                   "WARNING: Undefined escape sequence" + locSuffix(&lit->position(), "."));   // the lexer's: cwd-relative
        for (const Reassignment& r : scan.reassigned) reassignment(r, lines);
        std::stable_sort(lines.begin(), lines.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (; next < found.size() && found[next].here == &n->position(); ++next) reassignment(found[next], lines);
        for (auto& l : lines) warnings->push_back(std::move(l.second));
        lines.clear();
    }
    return merged ? *merged : nodes;
}

// One file's parse-time warnings and the files it uses, as OpenSCAD orders
// them: SourceFile::registerUse moves a repeated use to the FRONT, so the
// last use of a file decides its place, latest first.
struct FileWarnings {
    std::vector<std::string> lines;
    std::vector<std::string> uses;
};
using ParseWarnings = std::unordered_map<std::string, FileWarnings>;

// Every file used is parsed and resolved again where it is used, so a
// script's own files can make a graph whose resolutions double at each
// level (each file using two that both use the next) with no cycle at all.
// Far beyond a real library's use graph.
constexpr size_t kMaxUseResolutions = 10'000;

// The files being resolved right now, outermost first -- a use of one of
// them closes a cycle -- and how many resolutions this run has made.
struct UseWalk {
    std::vector<std::string> active;
    size_t resolved = 0;
};

// OpenSCAD prints a file's warnings as it parses it, then loads the files it
// uses, each parsed once per run however often it is used.
void emitParseWarnings(const std::string& file, const ParseWarnings& all, std::unordered_set<std::string>& done,
                       const std::function<void(const std::string&)>& logFn) {
    auto it = all.find(file);
    if (it == all.end() || !done.insert(file).second) return;
    for (const std::string& line : it->second.lines) logFn(line);
    for (const std::string& used : it->second.uses) emitParseWarnings(used, all, done, logFn);
}

// The recursion. `table` is threaded through every level rather than each
// level building its own: `use <file>` gives each used file its own root
// Scope, but one evaluation reads all of them back, so every node's scope
// has to land in ONE table. A table per level meant the outer evaluation
// could not see anything a nested resolution recorded -- every node of a
// used file read back as having no scope, and `use` silently resolved to
// undef. BelfrySCAD's own suite caught that; this repo's did not.
ResolvedUseScopes resolveUseScopesInto(const std::vector<const oscad::ASTNode*>& ownNodesIn,
                                        const std::string& currentFile,
                                        const std::string& mainFile,
                                        const std::function<void(const std::string&)>& logFn,
                                        oscad::ScopeTable& table, ParseWarnings& parseWarnings, UseWalk& walk) {
    ResolvedUseScopes result;
    walk.active.push_back(normalPath(currentFile));
    struct Leave {
        UseWalk& w;
        ~Leave() { w.active.pop_back(); }
    } leave{walk};
    // A file used again needs no second scan: OpenSCAD parses it once.
    const auto [mine, firstLoad] = parseWarnings.try_emplace(normalPath(currentFile));
    FileWarnings* warnings = firstLoad ? &mine->second : nullptr;
    const std::vector<const oscad::ASTNode*> ownNodes =
        mergeTopLevel(ownNodesIn, mainFile, warnings ? &warnings->lines : nullptr);

    std::vector<const oscad::ASTNode*> injected;
    // Declarations pulled in from one used file, paired with that file's
    // own root scope to reanchor them onto once the combined scope below
    // is built -- mirrors the reference's `reanchor` list exactly.
    std::vector<std::pair<std::vector<const oscad::ASTNode*>, oscad::Scope*>> reanchor;

    for (const oscad::ASTNode* nodePtr : ownNodes) {
        if (nodePtr->kind() != oscad::NodeKind::UseStatement) continue;
        const auto& useNode = static_cast<const oscad::UseStatement&>(*nodePtr);

        // include<>'d files are flattened into ownNodes at parse time, so a
        // use statement may have originated from a different file than
        // currentFile -- resolve relative paths against where it was
        // actually written.
        const std::string& origin = useNode.position().origin;

        oscad::LibraryFileResult lib;
        try {
            lib = oscad::getASTFromLibraryFile(origin.empty() ? currentFile : origin, useNode.filepath->val,
                                                /*includeComments=*/false);
        } catch (const std::exception& e) {
            const std::string msg = e.what();
            if (msg.find("not found") == std::string::npos && msg.find("No such file") == std::string::npos) {
                logFn(std::string("use error: ") + msg);
            }
            continue;
        }
        if (warnings) {
            const std::string used = normalPath(lib.resolvedPath);
            std::erase(warnings->uses, used);
            warnings->uses.insert(warnings->uses.begin(), used);
        }
        if (lib.ast.empty()) continue;
        // ponytail: a use that closes a cycle is skipped, so the file it
        // names adds nothing there. OpenSCAD runs one, each file seeing the
        // other's declarations; reproducing that needs one resolution per
        // file shared by all its users. Until then, say so rather than recurse
        // until the stack overflows.
        const std::string usedPath = normalPath(lib.resolvedPath);
        if (std::find(walk.active.begin(), walk.active.end(), usedPath) != walk.active.end()) {
            if (logFn && usedPath != walk.active.back())  // a file using itself loses nothing
                logFn("WARNING: use <" + useNode.filepath->val +
                      "> is skipped: that file is already being loaded (a use cycle)" + locSuffix(&useNode.position()));
            continue;
        }
        if (++walk.resolved > kMaxUseResolutions) {
            if (walk.resolved == kMaxUseResolutions + 1 && logFn)
                logFn("ERROR: more than " + std::to_string(kMaxUseResolutions) +
                      " used files to load; the rest are skipped" + locSuffix(&useNode.position()));
            continue;
        }

        // Move the library's AST into a stable slot in usedFileAsts before
        // recursing, so the recursive call's own raw pointers (into this
        // same vector) stay valid once stored there.
        result.usedFileAsts.push_back(std::move(lib.ast));
        const std::vector<std::unique_ptr<oscad::ASTNode>>& libAst = result.usedFileAsts.back();

        std::vector<const oscad::ASTNode*> libBorrowed;
        libBorrowed.reserve(libAst.size());
        for (const auto& n : libAst) libBorrowed.push_back(n.get());
        ResolvedUseScopes nested =
            resolveUseScopesInto(libBorrowed, lib.resolvedPath, mainFile, logFn, table, parseWarnings, walk);

        std::vector<const oscad::ASTNode*> libInjected;
        for (const oscad::ASTNode* n : nested.ownNodesFiltered) {
            if (n->kind() == oscad::NodeKind::ModuleDeclaration || n->kind() == oscad::NodeKind::FunctionDeclaration) {
                libInjected.push_back(n);
            }
        }
        injected.insert(injected.end(), libInjected.begin(), libInjected.end());

        // Absorb the nested resolution's own owned pools so everything
        // transitively pulled in (a used file that itself uses another
        // file) stays alive as long as `result` does.
        for (auto& ast : nested.usedFileAsts) result.usedFileAsts.push_back(std::move(ast));
        for (auto& sc : nested.usedFileScopes) result.usedFileScopes.push_back(std::move(sc));
        result.usedFileScopes.push_back(std::move(nested.rootScope));
        if (!libInjected.empty()) reanchor.emplace_back(std::move(libInjected), result.usedFileScopes.back().get());
        for (auto& g : nested.usedFileGlobals) result.usedFileGlobals.push_back(std::move(g));
        UsedFileGlobals globals{result.usedFileScopes.back().get(), {}};
        for (const oscad::ASTNode* n : nested.ownNodesFiltered) {
            if (n->kind() == oscad::NodeKind::Assignment) globals.assignments.push_back(n);
        }
        for (const oscad::ASTNode* n : nested.processedNodes) {
            if (n->kind() == oscad::NodeKind::ModuleDeclaration || n->kind() == oscad::NodeKind::FunctionDeclaration) {
                globals.declarations.push_back(n);
            }
        }
        result.usedFileGlobals.push_back(std::move(globals));
    }

    for (const oscad::ASTNode* nodePtr : ownNodes) {
        if (nodePtr->kind() != oscad::NodeKind::UseStatement) result.ownNodesFiltered.push_back(nodePtr);
    }

    result.processedNodes = injected;
    result.processedNodes.insert(result.processedNodes.end(), result.ownNodesFiltered.begin(), result.ownNodesFiltered.end());

    // oscad::buildScopes()'s raw-pointer overload takes mutable ASTNode*
    // (matching Scope's own internal storage, e.g. defineVariable's
    // ASTNode* parameter -- scope-building always needs to write each
    // node's own .scope_) -- processedNodes stays const ASTNode* to match
    // evaluate()'s/evalChildren's own read-only-traversal convention
    // everywhere else in this port, so build one throwaway mutable view
    // just for this call.
    std::vector<oscad::ASTNode*> mutableProcessed;
    mutableProcessed.reserve(result.processedNodes.size());
    for (const oscad::ASTNode* n : result.processedNodes) mutableProcessed.push_back(const_cast<oscad::ASTNode*>(n));
    result.rootScope = oscad::buildScopesInto(mutableProcessed, table);

    {
        // Re-anchoring writes scopes too, into the same shared table.
        oscad::ScopeTableScope recording(table);
        for (const auto& [libInjected, libRootScope] : reanchor) {
            for (const oscad::ASTNode* n : libInjected) const_cast<oscad::ASTNode*>(n)->buildScope(*libRootScope);
        }
    }

    return result;
}

} // namespace

void parseTimeWarnings(const std::vector<const oscad::ASTNode*>& nodes, const std::string& mainFile,
                       std::vector<std::string>& out) {
    mergeTopLevel(nodes, mainFile, &out);
}

ResolvedUseScopes resolveUseScopes(const std::vector<const oscad::ASTNode*>& ownNodes, const std::string& currentFile,
                                    const std::function<void(const std::string&)>& logFn) {
    // One table for the whole resolution, handed to the root scope at the
    // end so it lives exactly as long as the scopes it points into.
    setDocumentRoot(currentFile);
    auto table = std::make_unique<oscad::ScopeTable>();
    ParseWarnings parseWarnings;
    UseWalk walk;
    ResolvedUseScopes result =
        resolveUseScopesInto(ownNodes, currentFile, currentFile, logFn, *table, parseWarnings, walk);
    if (logFn) {
        std::unordered_set<std::string> done;
        emitParseWarnings(normalPath(currentFile), parseWarnings, done, logFn);
    }
    if (result.rootScope) result.rootScope->adoptTable(std::move(table));
    return result;
}

} // namespace oscadeval
