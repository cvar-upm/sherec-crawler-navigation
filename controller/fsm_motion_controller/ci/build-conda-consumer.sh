#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export SCN_CONDA_BUILD_PREFIX="scn_dev_${GITHUB_RUN_ID}_${GITHUB_RUN_ATTEMPT}_"
bash ci/build-conda.sh --force
consumer=$(mktemp -d)
trap 'rm -rf -- "$consumer"' EXIT
python3 ci/conda-distribution.py consumer "$consumer"
cd "$consumer"
pixi install
pixi list
