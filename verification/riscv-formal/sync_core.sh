#!/bin/bash
# sync_core.sh ref|pipe|pipe-rs0|pipe-full|pipe-amo|pipe-sv39|pipe-sb|pipe-dc|pipe-fpu|pipe-w2|pipe-w3|pipe-w3f|pipe-w3h -- copy a core's RTL, the shared
# wrapper and its checks.cfg into a riscv-formal work folder and regenerate its
# checks. Run under WSL. The work folder is $QV_RUNS/riscv-formal (override
# with RVFORMAL=...), linked to the checkout, $QV_RISCV/riscv-formal (RVFORMAL_SRC=...), which has local patches: see
# quantiumv/README.md. Regenerating deletes the core's old results.
#
#   ref       -> $RVFORMAL/cores/quantiumv       (the frozen multi-cycle reference,
#                verification/reference/ref_*.sv built as `core` by -D QV_REF_AS_CORE)
#   pipe      -> $RVFORMAL/cores/quantiumv_pipe  (the pipelined core, design/pipe/core.sv)
#   pipe-rs0  -> $RVFORMAL/cores/quantiumv_pipe_rs0: the same with the reservation station off
#                (QV_PIPE_RS_DEPTH=0): the opcode-by-opcode insn checks, about 3-5x cheaper than with the
#                station, which treats every opcode of a unit alike; pipe keeps the checks that see
#                the station and one instruction per class (see quantiumv_pipe/README.md)
#   pipe-full -> $RVFORMAL/cores/quantiumv_pipe_full: the same without
#                QV_FORMAL_SMALL (full-size ROB and IQ), for spot checks
#   pipe-sv39 -> $RVFORMAL/cores/quantiumv_pipe_sv39: with address translation
#                (the other pipe models are built with QV_FORMAL_NO_SV39: no
#                walker, no TLBs, satp pinned Bare by the checks' assumptions),
#                one entry in each TLB; run only the checks that are cheap with
#                satp free (see quantiumv_pipe/README.md), liveness and hang
#                excluded: a walk takes longer than their window
#   pipe-sb   -> $RVFORMAL/cores/quantiumv_pipe_sb: the same as pipe, with the core told a RAM window
#                (the first 2 GiB), so the store buffer really takes stores: in the other models the window is empty and
#                it never does. The wrapper then assumes a drain beat gets no bus error. Run the checks that see the
#                drain (liveness, hang, the store instructions, cover, causal; see quantiumv_pipe/README.md). It keeps
#                loads on the bus (QV_PIPE_DCACHE=0), whatever the core's default
#   pipe-dc   -> $RVFORMAL/cores/quantiumv_pipe_dc: pipe-sb with the D$ inside the core too (QV_PIPE_DCACHE, O5a):
#                plain loads from the window are answered by the D$, refills go out on the memory port. Run the checks
#                that see it (reg, causal, unique, liveness, hang, cover, the integer load/store insn checks)
#   pipe-fpu  -> $RVFORMAL/cores/quantiumv_pipe_fpu: the same as pipe with F/D built in, the FPU's datapath and the
#                FP registers' reads free (QV_FORMAL_FPU_ABSTRACT): no FP check exists; this shows that FP traffic
#                keeps the integer state consistent (run reg, causal, unique, pc_fwd/pc_bwd, ill, cover, csrc_any_*,
#                liveness/hang and the integer load/store and jalr checks)
#   pipe-amo  -> $RVFORMAL/cores/quantiumv_pipe_amo: isa rv64ia, for the 18
#                AMO checks (needs the patch and isa_rv64ia.txt from
#                quantiumv/README.md in the riscv-formal checkout)
#   pipe-w2   -> $RVFORMAL/cores/quantiumv_pipe_w2: two retirement channels (O4), with its own checks.cfg
#   pipe-w3   -> $RVFORMAL/cores/quantiumv_pipe_w3: three retirement channels (W3e), its own checks.cfg and a RAM
#                window (as pipe-sb), so memory ops retire on channels 1 and 2
#   pipe-w3f  -> $RVFORMAL/cores/quantiumv_pipe_w3f: pipe-w3 with three dispatches as well (W3f; the small IQ holds 4)
#   pipe-w3h  -> $RVFORMAL/cores/quantiumv_pipe_w3h: pipe-w3f with the third ALU port, the drain beat a cycle and two
#                memory engines: every width the core ships with (W3h), at three channels
#
# A model's folder is quantiumv_ and its name with - as _ (quantiumv for ref); run_sweep.sh and sweep_status.sh
# name it the same way. Its checks.cfg comes from quantiumv_pipe/ but for pipe-amo, pipe-w2 and pipe-w3 (their own
# folders; pipe-w3f and pipe-w3h take pipe-w3's).
#
# QV_FORMAL_DEFS="A=1 ..." adds defines to a pipe model's build (e.g. a knob that is off by default).
#
# Then run the checks with run_sweep.sh.
set -eu
. "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/env.sh"   # QV_RUNS
cd "$(dirname "$0")/../.."
REPO=$(pwd)
RVFORMAL=${RVFORMAL:-$QV_RUNS/riscv-formal}
RVFORMAL_SRC=${RVFORMAL_SRC:-$QV_RISCV/riscv-formal}
for d in checks insns bus; do
    [ ! -e "$RVFORMAL/$d" ] || continue
    [ -d "$RVFORMAL_SRC/$d" ] || { echo "no riscv-formal checkout at $RVFORMAL_SRC (set RVFORMAL_SRC)" >&2; exit 1; }
    mkdir -p "$RVFORMAL"; ln -sfn "$RVFORMAL_SRC/$d" "$RVFORMAL/$d"
done

REF=""
case "${1:-}" in
    ref)
        NAME=quantiumv
        REF=1
        # the reference's own files (ref_design_files.list) and its macros header, flat in design/ (the cfg lists them)
        FILES="$(grep -E '^verification/reference/' verification/regress/ref_design_files.list) verification/reference/ref_macros.svh" ;;
    pipe|pipe-rs0|pipe-full|pipe-amo|pipe-sv39|pipe-sb|pipe-dc|pipe-fpu|pipe-w2|pipe-w3|pipe-w3f|pipe-w3h)
        NAME=quantiumv_pipe                                   # where checks.cfg comes from
        case "$1" in pipe-amo|pipe-w2|pipe-w3) NAME=quantiumv_${1//-/_} ;; pipe-w3f|pipe-w3h) NAME=quantiumv_pipe_w3 ;; esac
        FILES=$(grep -E '^design/(pipe/|decoder\.sv|alu\.sv|c_expand\.sv|csr_file\.sv|register_file\.sv|divider\.sv)' \
                    verification/regress/design_files.list) ;;
    *) echo "usage: sync_core.sh ref|pipe|pipe-rs0|pipe-full|pipe-amo|pipe-sv39|pipe-sb|pipe-dc|pipe-fpu|pipe-w2|pipe-w3|pipe-w3f|pipe-w3h" >&2; exit 2 ;;
esac
if [ -n "$REF" ]; then MODEL=quantiumv; else MODEL=quantiumv_${1//-/_}; fi

DST="$RVFORMAL/cores/$MODEL"
rm -rf "$DST/design" "$DST/checks"
mkdir -p "$DST/design/pipe"
for f in $FILES; do
    if [ -n "$REF" ]; then cp "$REPO/$f" "$DST/design/$(basename "$f")"; else cp "$REPO/$f" "$DST/${f}"; fi
done
cp -r "$REPO/design/defaults" "$DST/design/"
cp "$REPO/verification/riscv-formal/quantiumv/wrapper.sv" "$DST/"
cp "$REPO/verification/riscv-formal/$NAME/checks.cfg" "$DST/"
[ "$1" != "pipe-rs0" ] || sed -i 's/ -D QV_FORMAL_SMALL/ -D QV_FORMAL_SMALL -D QV_PIPE_RS_DEPTH=0/' "$DST/checks.cfg"
[ "$1" != "pipe-full" ] || sed -i 's/ -D QV_FORMAL_SMALL//' "$DST/checks.cfg"
[ "$1" != "pipe-sv39" ] || sed -i 's/ -D QV_FORMAL_NO_SV39//' "$DST/checks.cfg"
[ "$1" != "pipe-fpu" ] || sed -i 's/ -D QV_FORMAL_NO_FPU/ -D QV_FORMAL_FPU_ABSTRACT/' "$DST/checks.cfg"
[ "$1" != "pipe-sb" ] || sed -i 's/ -D QV_FORMAL_SMALL/ -D QV_FORMAL_SMALL -D QV_PIPE_PMA_RAM_SIZE=2147483648 -D QV_PIPE_DCACHE=0/' "$DST/checks.cfg"
[ "$1" != "pipe-dc" ] || sed -i 's/ -D QV_FORMAL_SMALL/ -D QV_FORMAL_SMALL -D QV_PIPE_PMA_RAM_SIZE=2147483648 -D QV_PIPE_DCACHE=1/' "$DST/checks.cfg"
[ "$1" != "pipe-w3" ] || sed -i 's/ -D QV_FORMAL_SMALL/ -D QV_FORMAL_SMALL -D QV_PIPE_PMA_RAM_SIZE=2147483648 -D QV_PIPE_DCACHE=0/' "$DST/checks.cfg"
if [ "$1" == "pipe-w3f" ] || [ "$1" == "pipe-w3h" ]; then
    sed -i 's/ -D QV_FORMAL_SMALL/ -D QV_FORMAL_SMALL -D QV_PIPE_PMA_RAM_SIZE=2147483648 -D QV_PIPE_DCACHE=0/' "$DST/checks.cfg"
    sed -i 's/ -D QV_PIPE_DISPATCH_W=2 / -D QV_PIPE_DISPATCH_W=3 /' "$DST/checks.cfg"
    grep -q -- "-D QV_PIPE_DISPATCH_W=3 " "$DST/checks.cfg" || { echo "$1: no read_slang line took DISPATCH_W 3" >&2; exit 1; }
fi
if [ "$1" == "pipe-w3h" ]; then
    sed -i 's/ -D QV_PIPE_ALU_PORTS=2 -D QV_PIPE_SB_PIPE=0 -D QV_PIPE_MEM_ENGINES=1 / -D QV_PIPE_ALU_PORTS=3 -D QV_PIPE_SB_PIPE=1 -D QV_PIPE_MEM_ENGINES=2 /' "$DST/checks.cfg"
    grep -q -- "-D QV_PIPE_ALU_PORTS=3 -D QV_PIPE_SB_PIPE=1 -D QV_PIPE_MEM_ENGINES=2 " "$DST/checks.cfg" || { echo "pipe-w3h: no read_slang line took the shipping widths" >&2; exit 1; }
fi
# (O7) every pipelined model keeps the 8-entry package and its 4-bit tags (the wrapper checks it), and pipe-full
# keeps the station and queue it was proven at, whatever the core's defaults become
if [ -z "$REF" ]; then
    sed -i 's/ -D RISCV_FORMAL / -D RISCV_FORMAL -D QV_ROB_MAX=8 /' "$DST/checks.cfg"
    grep -q -- "-D QV_ROB_MAX=8" "$DST/checks.cfg" || { echo "no read_slang line took the QV_ROB_MAX pin" >&2; exit 1; }
fi
[ "$1" != "pipe-full" ] || sed -i 's/ -D QV_ROB_MAX=8 / -D QV_ROB_MAX=8 -D QV_PIPE_RS_DEPTH=4 -D QV_PIPE_LSQ_DEPTH=4 /' "$DST/checks.cfg"
# QV_FORMAL_DEFS="A=1 B=2": extra defines for a pipe model (a knob that is off by default, say)
if [ -z "$REF" ] && [ -n "${QV_FORMAL_DEFS:-}" ]; then
    XD=""
    for d in $QV_FORMAL_DEFS; do XD="$XD -D $d"; done
    sed -i "s/ -D RISCV_FORMAL / -D RISCV_FORMAL$XD /" "$DST/checks.cfg"
    grep -q -- "$XD" "$DST/checks.cfg" || { echo "QV_FORMAL_DEFS: no read_slang line took them" >&2; exit 1; }
fi
if [ -z "$REF" ]; then
    # the cfg's read_slang line takes the file list from here, not a copy of its own
    RTL=""
    for f in $FILES; do RTL="$RTL @basedir@/cores/@core@/$f"; done
    sed -i "s#@PIPE_RTL@#${RTL# }#" "$DST/checks.cfg"
fi
(cd "$DST" && python3 ../../checks/genchecks.py > /dev/null)
echo "synced $MODEL:$(ls "$DST/checks"/*.sby | wc -l) checks in $DST/checks"
