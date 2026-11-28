Import("env")
import os

# build_flags only reach the compiler. The sanitizer runtimes must be linked too.
env.Append(LINKFLAGS=[
    "-fsanitize=address,undefined,float-cast-overflow",
    "-fno-sanitize-recover=all",
])

# lib/ed25519 is ref10-derived and left-shifts negative values throughout
# (UB before C23/C++20, well-defined in practice on GCC/Clang). That is not
# what these tests are about, so build_flags leave out -fsanitize=shift-base
# for everything, and this puts it back for the mesh core under test (src/)
# and for the tests themselves. Must run as a pre: script, so the middleware
# is registered before sources are collected.
_strict_dirs = [os.path.join(env.subst("$PROJECT_DIR"), d) + os.sep for d in ("src", "test")]

def _strict_shift_check(env, node):
    path = node.srcnode().get_abspath()
    if any(path.startswith(d) for d in _strict_dirs):
        return env.Object(node, CCFLAGS=env["CCFLAGS"] + ["-fsanitize=shift-base"])
    return node

env.AddBuildMiddleware(_strict_shift_check)
