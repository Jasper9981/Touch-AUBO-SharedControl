#!/usr/bin/env bash
# Offline CPU jobs only. Run in a fresh checkout to regenerate all checkpoints.
set -euo pipefail
cd -- "$(dirname -- "$0")"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export PYTHONPATH="$PWD"
export PYTHONDONTWRITEBYTECODE=1 PYTHONHASHSEED=0 CUDA_VISIBLE_DEVICES=""
export WORKERS="${WORKERS:-2}"
[[ "$WORKERS" =~ ^[1-9][0-9]*$ ]] || { echo "WORKERS must be a positive integer" >&2; exit 2; }
run() { python3 -B -u "$@"; }
pretrain() (
    cd "$1"
    mkdir -p base/{,strict/}runs
    for pair in base:base/runs base.strict:base/strict/runs; do
        dir="${pair#*:}"
        [[ -s "$dir/pre.pt" ]] || run -c "import ${pair%:*}.learn as a; a.RUN=a.Path('$dir'); a.pretrain()"
    done
)
prepare() {
    mkdir -p v4/{data,runs} oh_recheck/{base/strict/runs,runs/{env,belief,scaled},results/rollouts}
    if [[ ! -s v4/runs/bc.pt ]]; then
        [[ -s v4/data/expert.npz ]] || run expert.py --output v4/data/expert.npz
        (cd v4 && run policy.py)
    fi
    cp v4/runs/bc.pt oh_recheck/runs/bc.pt
    pretrain v4
    (cd oh_recheck && { [[ -s base/strict/runs/pre.pt ]] || run common.py; })
}
baselines() (
    cd v4
    for seed in {0..11}; do
        for arm in oh ohenv local td3 cancel; do
            key=$(printf '%s_%02d' "$arm" "$seed")
            if [[ ! -s "runs/$key.pt" || ! -s "runs/$key.csv" ]]; then
                echo "$arm $seed"
            fi
        done
    done | xargs -r -n 2 -P "$WORKERS" python3 -B -u agent.py
    cd ../oh_recheck
    run train.py
    run evaluate.py new "$WORKERS"
    run evaluate.py frozen "$WORKERS"
    run followup.py "$WORKERS"
    run summarize.py
    run stage.py
    run confirm.py
)
ablation() (
    cd component_study
    mkdir -p models raw stats confirm crossed
    run train.py "$WORKERS"
    run eval_components.py "$WORKERS"
    run analyze.py
    run confirm_run.py "$WORKERS"
    run confirm_stats.py
    run crossed.py "$WORKERS"
)
case "${1:-smoke}" in
    smoke) run test_core.py ;;
    prepare) prepare ;;
    test) prepare; run test_core.py; (cd v4 && run -m unittest -v test_agent test_followup) ;;
    baselines) prepare; baselines ;;
    ablation) prepare; ablation ;;
    all) prepare; baselines; ablation ;;
    *) echo 'usage: ./run.sh [smoke|prepare|test|baselines|ablation|all]' >&2; exit 2 ;;
esac
