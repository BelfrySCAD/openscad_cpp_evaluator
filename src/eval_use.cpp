#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"

#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/reassign.hpp"
#include "openscad_cpp_parser/ast/declarations.hpp"
#include "openscad_cpp_parser/ast/expression.hpp"

#include <filesystem>
#include <unordered_map>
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
std::vector<const oscad::ASTNode*> mergeTopLevel(const std::vector<const oscad::ASTNode*>& nodes,
                                                 const std::string& mainFile,
                                                 const std::function<void(const std::string&)>& logFn) {
    std::vector<Reassignment> found;
    auto merged = mergeReassignments(nodes, &found);
    if (!merged) return nodes;
    const std::string main = normalPath(mainFile);
    for (const Reassignment& r : found) {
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
        if (!warnIt || !logFn) continue;
        std::string msg = "\"" + r.name + "\" was assigned on line " + std::to_string(r.first->line);
        if (!where.empty()) {
            const fs::path rel = oscad::pathFromUtf8(where).lexically_relative(oscad::pathFromUtf8(main).parent_path());
            msg += " of \"" + (rel.empty() ? where : oscad::utf8GenericFromPath(rel)) + "\"";   // quoted: upstream streams an fs::path
        }
        logFn(formatWarning(msg + " but was overwritten", r.here, {}));
    }
    return *merged;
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
                                        oscad::ScopeTable& table) {
    ResolvedUseScopes result;
    const std::vector<const oscad::ASTNode*> ownNodes = mergeTopLevel(ownNodesIn, mainFile, logFn);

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
        if (lib.ast.empty()) continue;

        // Move the library's AST into a stable slot in usedFileAsts before
        // recursing, so the recursive call's own raw pointers (into this
        // same vector) stay valid once stored there.
        result.usedFileAsts.push_back(std::move(lib.ast));
        const std::vector<std::unique_ptr<oscad::ASTNode>>& libAst = result.usedFileAsts.back();

        std::vector<const oscad::ASTNode*> libBorrowed;
        libBorrowed.reserve(libAst.size());
        for (const auto& n : libAst) libBorrowed.push_back(n.get());
        ResolvedUseScopes nested = resolveUseScopesInto(libBorrowed, lib.resolvedPath, mainFile, logFn, table);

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

ResolvedUseScopes resolveUseScopes(const std::vector<const oscad::ASTNode*>& ownNodes, const std::string& currentFile,
                                    const std::function<void(const std::string&)>& logFn) {
    // One table for the whole resolution, handed to the root scope at the
    // end so it lives exactly as long as the scopes it points into.
    auto table = std::make_unique<oscad::ScopeTable>();
    ResolvedUseScopes result = resolveUseScopesInto(ownNodes, currentFile, currentFile, logFn, *table);
    if (result.rootScope) result.rootScope->adoptTable(std::move(table));
    return result;
}

} // namespace oscadeval
