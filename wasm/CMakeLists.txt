# The JavaScript binding: `emcmake cmake -B build-wasm && cmake --build
# build-wasm --target openscad_evaluator_wasm` writes openscad_evaluator.js and
# .wasm. MODULARIZE makes the .js a factory, `await OpenSCADEvaluator()`.
#
# ast_to_py.cpp is the Python binding's own AST converter, built here against
# nb_shim/ (a few lines of nanobind over emscripten::val), so parse_ast has one
# implementation for both bindings.
add_executable(openscad_evaluator_wasm api.cpp ${PROJECT_SOURCE_DIR}/bindings/ast_to_py.cpp)
target_include_directories(openscad_evaluator_wasm PRIVATE nb_shim)
target_link_libraries(openscad_evaluator_wasm PRIVATE openscad_cpp_evaluator)
set_target_properties(openscad_evaluator_wasm PROPERTIES OUTPUT_NAME openscad_evaluator SUFFIX .js
  LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/api.js)
target_link_options(openscad_evaluator_wasm PRIVATE
  -lembind --post-js ${CMAKE_CURRENT_SOURCE_DIR}/api.js
  -sMODULARIZE=1 -sEXPORT_NAME=OpenSCADEvaluator -sEXPORTED_RUNTIME_METHODS=FS
  -sALLOW_MEMORY_GROWTH=1 -sMAXIMUM_MEMORY=4GB -sSTACK_SIZE=8MB
  -sENVIRONMENT=web,worker,node)
