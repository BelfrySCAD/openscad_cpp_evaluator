include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(oscad_eval_tests
  test_value.cpp
  test_eval_context.cpp
  test_scope_trail.cpp
  test_scoping.cpp
  test_bytecode_compiler.cpp
  test_expr_eval.cpp
  test_language_features.cpp
  test_csg_tree.cpp
  test_deep_values.cpp
  test_hostile_imports.cpp
  test_export.cpp
  test_export_csg.cpp
  test_primitives.cpp
  test_openscad_parity.cpp
  test_transforms.cpp
  test_render_expr.cpp
  test_render_module.cpp
    test_function_ref.cpp
    test_module_ref.cpp
  test_profile_time.cpp
  test_read_policy.cpp
  test_booleans.cpp
  test_children_separate.cpp
  test_feature_detection.cpp
  test_control_flow.cpp
  test_tail_calls.cpp
  test_function_builtins.cpp
  test_import_export.cpp
  test_utf8_paths.cpp
  test_zip_stored.cpp
  test_include_cache.cpp
  test_use.cpp
  test_import_library.cpp
  test_coverage.cpp
  test_extrude_roof.cpp
  test_undef_args.cpp
  test_discretizer.cpp
  test_surface.cpp
  test_dxf_svg_import.cpp
  test_text.cpp
  test_manifold_cache.cpp
  test_mesh_check.cpp
  test_profiling.cpp
  test_debug_hooks.cpp
  test_multi_color_merge.cpp
  test_viewport_params.cpp
  test_unexpected_args.cpp
  test_alpha_wrap.cpp
  test_offset3d.cpp
  test_export_as.cpp
  test_cli.cpp
  test_bcov_a.cpp
  test_bcov_b.cpp
  test_bcov_c.cpp
  test_bcov_d.cpp
  test_bcov_e.cpp
  test_bcov_f.cpp
  test_bcov_g.cpp
  test_bcov_h.cpp
)
# oscad_cli_lib PUBLIC-links openscad_cpp_evaluator, so naming it here too
# put the archive on the link line twice ("ld: warning: ignoring duplicate
# libraries").
target_link_libraries(oscad_eval_tests PRIVATE oscad_cli_lib GTest::gtest_main)
# Every test file includes gtest and nearly all include evaluator.hpp; parsing
# those again for each of 35 files was 40-52% of a test file's compile time.
# One precompiled header takes that off all of them -- the test executable is
# the last stage of every build and, on MSVC, the longest (~178 s of CI's
# Windows build).
target_precompile_headers(oscad_eval_tests PRIVATE
  <gtest/gtest.h>
  <openscad_cpp_evaluator/evaluator.hpp>
  <openscad_cpp_parser/api.hpp>
  <algorithm>
  <cmath>
  <filesystem>
  <fstream>
  <set>
  <string>
  <vector>)
# stb_image_write.h, used only by this test binary to generate a PNG
# fixture for ToRenderableBodies/surface() image-loading tests.
target_include_directories(oscad_eval_tests PRIVATE ${stb_SOURCE_DIR})

# MSVC's default thread stack reserve is ~1 MiB, dwarfed by macOS/Linux's
# default (~8 MiB) -- match the other platforms' stack size rather than
# run this test binary on an unusually small one. Kept even after a
# real-stack-margin-based safety check (tried, then reverted -- see
# kMaxDriveVmNativeDepth's own doc comment, evaluator.hpp, for the full
# story of why a fixed-count guard turned out to be the right mechanism
# after all) stopped depending on the exact stack size: a bigger stack is
# still strictly safer for this binary's own deep-recursion regression
# tests, independent of that.
if(MSVC)
  target_link_options(oscad_eval_tests PRIVATE /STACK:8388608)
endif()

include(GoogleTest)
gtest_discover_tests(oscad_eval_tests)
