#!/usr/bin/env bash
set -euo pipefail

experiment_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd "${experiment_dir}/../.." && pwd)"
build_dir="${PLACO_BUILD_DIR:-${repo_root}/build}"
urdf="${repo_root}/experiments/vehicle_arm/vehicle_arm.urdf"
trajectory="${experiment_dir}/multi_tasks_trajectory.json"

cmake -S "${repo_root}" -B "${build_dir}" -DPLACO_BUILD_EXPERIMENTS=ON
cmake --build "${build_dir}" --target multi_tasks_experiment -j8
"${build_dir}/multi_tasks_experiment" "${urdf}" "${trajectory}"

if [[ -n "${PYTHON:-}" ]]; then
  python_bin="${PYTHON}"
else
  python_bin="$(awk -F= '$1 == "_Python3_EXECUTABLE:INTERNAL" {print $2}' \
    "${build_dir}/CMakeCache.txt")"
  python_bin="${python_bin:-python3}"
fi

export PYTHONDONTWRITEBYTECODE=1
exec "${python_bin}" -B "${experiment_dir}/visualize.py" \
  --urdf "${urdf}" \
  --trajectory "${trajectory}" \
  "$@"
