# Sourced by the verification scripts: where the runs go and where the tools are. Set any of these to override.
#
#   QV_RUNS     every script's default output folder
#   QV_RISCV    holds riscv-formal/ (with this repo's patches) and sail-install/
#   QV_TOOLS    holds yosys-slang-src/, yosys-py-patch/ and fp-tools/
QV_RUNS=${QV_RUNS:-$HOME/runs/quantiumv}
QV_RISCV=${QV_RISCV:-$HOME/riscv}
QV_TOOLS=${QV_TOOLS:-$HOME/chip_design}
export QV_RUNS QV_RISCV QV_TOOLS

# formal_env: what sby needs. smtio.py's bitwuzla fix, and yosys-slang as the plugin "slang": from a local build if
# there is one, else from yosys's own plugins (as in OSS CAD Suite).
formal_env() {
    [ ! -d "$QV_TOOLS/yosys-py-patch" ] || export PYTHONPATH="$QV_TOOLS/yosys-py-patch${PYTHONPATH:+:$PYTHONPATH}"
    [ ! -f "$QV_TOOLS/yosys-slang-src/build/slang.so" ] \
        || export YOSYS_PLUGIN_PATH="$QV_TOOLS/yosys-slang-src/build${YOSYS_PLUGIN_PATH:+:$YOSYS_PLUGIN_PATH}"
}
