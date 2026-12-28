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
    // mentionsName's question instead of the warnings: whether an
    // identifier spelled `name` appears anywhere under the node.
    const std::string* name = nullptr;
    bool mentioned = false;

    template <typename List>
    void all(const List& list) {
        for (const auto& c : list) node(c.get());
    }
    template <typename List>
    void stmts(const List& list) {
        if (!name && list.size() >= 2) {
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
        if (!n || mentioned) return;
        switch (n->kind()) {
            case NodeKind::Identifier:
                if (name && static_cast<const oscad::Identifier&>(*n).name == *name) mentioned = true;
                return;
            case NodeKind::StringLiteral: {
                if (name) return;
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
            case NodeKind::ModularCall:
                node(static_cast<const oscad::ModularCall&>(*n).receiver.get());
                argsChildren<oscad::ModularCall>(*n);
                return;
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

// OpenSCAD prints a file's warnings as it parses it, then loads the files it
// uses, each parsed once per run however often it is used.
void emitParseWarnings(const std::string& file, const ParseWarnings& all, std::unordered_set<std::string>& done,
                       const std::function<void(const std::string&)>& logFn) {
    auto it = all.find(file);
    if (it == all.end() || !done.insert(file).second) return;
    for (const std::string& line : it->second.lines) logFn(line);
    for (const std::string& used : it->second.uses) emitParseWarnings(used, all, done, logFn);
}

// One file of the use graph. Each is loaded and scoped ONCE per run, however
// many files use it -- as OpenSCAD keeps one SourceFile per path -- which is
// what lets two files use each other: each one's declarations exist, and its
// root scope is built, before any file's injected declarations are anchored.
struct UseFile {
    std::string path;                                  // as found; the main file's as given
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;  // empty for the main file (the caller owns it)
    std::vector<const oscad::ASTNode*> own;            // its merged top level, minus UseStatements
    std::vector<size_t> uses;                          // the files it uses, each once, in injection order
    std::vector<const oscad::ASTNode*> processed;      // what it is evaluated as: injected, then own
    std::unique_ptr<oscad::Scope> root;
    bool used = false;                                 // whether another file injects its declarations
    oscad::Scope* preloadedRoot = nullptr;             // scoped already this run: shared, never rebuilt
};

bool isDeclaration(const oscad::ASTNode* n) {
    return n->kind() == oscad::NodeKind::ModuleDeclaration || n->kind() == oscad::NodeKind::FunctionDeclaration;
}

// Parses a used file with its includes spliced in, as oscad::getASTFromFile
// does, except that an include whose file is missing is left out, with
// OpenSCAD's warning, rather than losing the whole file. `seen` holds the
// files read so far: each contributes once.
void loadUsedFile(const std::string& path, std::unordered_set<std::string>& seen, std::vector<std::string>& warnings,
                  std::vector<std::unique_ptr<ASTNode>>& out) {
    if (!seen.insert(normalPath(path)).second) return;
    for (auto& n : oscad::getASTFromFile(path, /*includeComments=*/false, /*processIncludes=*/false)) {
        if (n->kind() != NodeKind::IncludeStatement) {
            out.push_back(std::move(n));
            continue;
        }
        const std::string& name = static_cast<const oscad::IncludeStatement&>(*n).filepath->val;
        // From this file, as the file it is written in: found paths are absolute.
        if (const auto found = oscad::findLibraryFile(n->position().origin, name))
            loadUsedFile(*found, seen, warnings, out);
        else  // the lexer's own warning: cwd-relative
            warnings.push_back("WARNING: Can't find include file '" + name + "'." + locSuffix(&n->position(), "."));
    }
}

// Two passes. Load walks the use graph from the main file, parsing every file
// it reaches once (a worklist: a chain of files is not a native recursion,
// and a cycle is just a file already loaded). Scope then builds every file's
// root from its own nodes plus the declarations of the files it uses
// directly, and finally anchors each file's declarations back onto its own
// root, so a body resolves names against its own file's globals whichever
// file called it. `table` is shared by all of them: one evaluation reads
// every file's scopes back.
ResolvedUseScopes resolveUseGraph(const std::vector<const oscad::ASTNode*>& mainNodes, const std::string& mainFile,
                                  const std::function<void(const std::string&)>& logFn, oscad::ScopeTable& table,
                                  ParseWarnings& parseWarnings,
                                  const std::vector<const UsedFileGlobals*>& preloaded = {}) {
    std::vector<UseFile> files;
    std::unordered_map<std::string, size_t> byPath;
    files.push_back(UseFile{mainFile, {}, {}, {}, {}, nullptr, false});
    byPath.emplace(normalPath(mainFile), 0);

    for (size_t i = 0; i < files.size(); ++i) {
        if (files[i].preloadedRoot) continue;  // its own uses were resolved when it was loaded
        std::vector<const oscad::ASTNode*> nodesIn;
        if (i == 0) {
            nodesIn = mainNodes;
        } else {
            for (const auto& n : files[i].ast) nodesIn.push_back(n.get());
        }
        FileWarnings& warnings = parseWarnings[normalPath(files[i].path)];
        const std::vector<const oscad::ASTNode*> merged = mergeTopLevel(nodesIn, mainFile, &warnings.lines);

        for (const oscad::ASTNode* nodePtr : merged) {
            if (nodePtr->kind() != oscad::NodeKind::UseStatement) {
                files[i].own.push_back(nodePtr);
                continue;
            }
            const auto& useNode = static_cast<const oscad::UseStatement&>(*nodePtr);
            // include<>'d files are flattened into the top level at parse
            // time, so a use may come from another file than this one:
            // resolve relative paths against where it was actually written.
            const std::string& origin = useNode.position().origin;
            size_t j = 0;
            try {
                const auto found = oscad::findLibraryFile(origin.empty() ? files[i].path : origin, useNode.filepath->val);
                if (!found) continue;  // a missing file is silent, as in OpenSCAD
                const std::string key = normalPath(*found);
                const auto pre = std::find_if(preloaded.begin(), preloaded.end(),
                                              [&](const UsedFileGlobals* g) { return g->path == key; });
                if (const auto it = byPath.find(key); it != byPath.end()) {
                    j = it->second;
                } else if (pre != preloaded.end()) {
                    j = files.size();
                    files.push_back(UseFile{*found, {}, (*pre)->own, {}, {}, nullptr, false,
                                            const_cast<oscad::Scope*>((*pre)->root)});
                    byPath.emplace(key, j);
                } else {
                    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
                    std::vector<std::string> missing;
                    std::unordered_set<std::string> seen;
                    loadUsedFile(*found, seen, missing, ast);
                    parseWarnings[key].lines = std::move(missing);
                    j = files.size();
                    files.push_back(UseFile{*found, std::move(ast), {}, {}, {}, nullptr, false});
                    byPath.emplace(key, j);
                }
            } catch (const std::exception& e) {
                const std::string msg = e.what();
                if (msg.find("not found") == std::string::npos && msg.find("No such file") == std::string::npos) {
                    if (logFn) logFn(std::string("use error: ") + msg);
                }
                continue;
            }
            // SourceFile::registerUse: a repeated use moves to the front.
            const std::string usedKey = normalPath(files[j].path);
            std::erase(warnings.uses, usedKey);
            warnings.uses.insert(warnings.uses.begin(), usedKey);
            if (j == i || (j != 0 && files[j].ast.empty() && !files[j].preloadedRoot)) continue;  // itself, or an empty file: nothing to add
            // Each file once, at its last use: the order in which a name
            // defined by two used files is last defined stays the same.
            std::erase(files[i].uses, j);
            files[i].uses.push_back(j);
        }
    }

    for (UseFile& f : files) {
        for (const size_t j : f.uses) {
            for (const oscad::ASTNode* n : files[j].own)
                if (isDeclaration(n)) f.processed.push_back(n);
            files[j].used = true;
        }
        if (f.preloadedRoot) continue;
        f.processed.insert(f.processed.end(), f.own.begin(), f.own.end());
        // buildScopesInto takes mutable nodes (scope-building writes each
        // node's scope); everything else here reads them as const.
        std::vector<oscad::ASTNode*> mutableProcessed;
        mutableProcessed.reserve(f.processed.size());
        for (const oscad::ASTNode* n : f.processed) mutableProcessed.push_back(const_cast<oscad::ASTNode*>(n));
        f.root = oscad::buildScopesInto(mutableProcessed, table);
    }
    {
        // Building a user's scope anchored the declarations it injected onto
        // that user; put each back on its own file's root, now that all exist.
        oscad::ScopeTableScope recording(table);
        for (UseFile& f : files) {
            if (!f.used) continue;
            oscad::Scope& root = f.preloadedRoot ? *f.preloadedRoot : *f.root;
            for (const oscad::ASTNode* n : f.own)
                if (isDeclaration(n)) const_cast<oscad::ASTNode*>(n)->buildScope(root);
        }
    }

    ResolvedUseScopes result;
    for (size_t i = 1; i < files.size(); ++i) {
        UseFile& f = files[i];
        if (f.preloadedRoot) continue;  // listed already, by whoever loaded it
        UsedFileGlobals globals{f.root.get(), {}, {}, f.own, normalPath(f.path)};
        for (const oscad::ASTNode* n : f.own)
            if (n->kind() == oscad::NodeKind::Assignment) globals.assignments.push_back(n);
        for (const oscad::ASTNode* n : f.processed)
            if (isDeclaration(n)) globals.declarations.push_back(n);
        result.usedFileGlobals.push_back(std::move(globals));
        result.usedFileAsts.push_back(std::move(f.ast));
        result.usedFileScopes.push_back(std::move(f.root));
    }
    result.processedNodes = std::move(files[0].processed);
    result.ownNodesFiltered = std::move(files[0].own);
    result.rootScope = std::move(files[0].root);
    return result;
}

} // namespace

std::string normalUsePath(const std::string& path) { return normalPath(path); }

bool mentionsName(const oscad::ASTNode& node, const std::string& name) {
    ParseScan scan;
    scan.name = &name;
    scan.node(&node);
    return scan.mentioned;
}

ResolvedUseScopes resolveLibraryScopes(const std::vector<const oscad::ASTNode*>& nodes, const std::string& path,
                                       oscad::ScopeTable& table, const std::vector<const UsedFileGlobals*>& preloaded,
                                       const std::function<void(const std::string&)>& logFn) {
    ParseWarnings parseWarnings;
    ResolvedUseScopes result = resolveUseGraph(nodes, path, logFn, table, parseWarnings, preloaded);
    if (logFn) {
        std::unordered_set<std::string> done;
        emitParseWarnings(normalPath(path), parseWarnings, done, logFn);
    }
    // The library is resolveUseGraph's "main file": list it beside the files
    // it uses, so its globals are evaluated once by Evaluator::fileGlobal.
    UsedFileGlobals globals{result.rootScope.get(), {}, {}, result.ownNodesFiltered, normalPath(path)};
    for (const oscad::ASTNode* n : result.ownNodesFiltered)
        if (n->kind() == oscad::NodeKind::Assignment) globals.assignments.push_back(n);
    for (const oscad::ASTNode* n : result.processedNodes)
        if (isDeclaration(n)) globals.declarations.push_back(n);
    result.usedFileGlobals.push_back(std::move(globals));
    return result;
}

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
    ResolvedUseScopes result = resolveUseGraph(ownNodes, currentFile, logFn, *table, parseWarnings);
    if (logFn) {
        std::unordered_set<std::string> done;
        emitParseWarnings(normalPath(currentFile), parseWarnings, done, logFn);
    }
    if (result.rootScope) result.rootScope->adoptTable(std::move(table));
    return result;
}

} // namespace oscadeval
