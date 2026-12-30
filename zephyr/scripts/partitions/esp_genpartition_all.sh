#!/usr/bin/env bash
# Copyright (c) 2026 Espressif Systems (Shanghai) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
#
# Generate the partition tables for every scheme and boot offset.
#
# Usage:
#   esp_genpartition_all.sh [-c] [-v...] [-s <schemes-dir>] [-b "<offsets>"] [<output-dir>]
#
#   -c  Only verify every scheme at every offset; write nothing.
#   -v  More output, passed on to esp_genpartition.py (-v, -vv).
#   -s  Directory with the scheme files (*.yml). Default: schemes/ next to this script.
#   -b  Space separated boot offsets. Default: "0x0 0x1000 0x2000".
#   <output-dir>  Default: $ZEPHYR_BASE/dts/vendor/espressif.

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
schemes_dir="${script_dir}/schemes"
offsets="0x0 0x1000 0x2000"
check=0
verbose=""

usage() {
	sed -n '/^# Usage:/,/^$/s/^# \{0,1\}//p' "$0"
	exit "${1:-0}"
}

while getopts "cvs:b:h" opt; do
	case "${opt}" in
	c) check=1 ;;
	v) verbose="${verbose:--}v" ;;
	s) schemes_dir="${OPTARG}" ;;
	b) offsets="${OPTARG}" ;;
	h) usage 0 ;;
	*) usage 1 ;;
	esac
done
shift $((OPTIND - 1))

if [ $# -gt 1 ]; then
	usage 1
elif [ ${check} -eq 1 ]; then
	output_dir=""
elif [ $# -eq 1 ]; then
	output_dir="$1"
elif [ -n "${ZEPHYR_BASE:-}" ]; then
	output_dir="${ZEPHYR_BASE}/dts/vendor/espressif"
else
	echo "Error: no output directory given and ZEPHYR_BASE is not set" >&2
	exit 1
fi

if [ ${check} -eq 0 ] && [ ! -d "${output_dir}" ]; then
	echo "Error: output directory '${output_dir}' does not exist" >&2
	exit 1
fi

shopt -s nullglob
schemes=("${schemes_dir}"/*.yml)
if [ ${#schemes[@]} -eq 0 ]; then
	echo "Error: no scheme files (*.yml) in '${schemes_dir}'" >&2
	exit 1
fi

if [ ${check} -eq 1 ]; then
	failed=0
	for scheme in "${schemes[@]}"; do
		for offset in ${offsets}; do
			python3 "${script_dir}/esp_genpartition.py" -c ${verbose:+"${verbose}"} \
				-s "${scheme}" -b "${offset}" || failed=1
		done
	done
	exit ${failed}
fi

for scheme in "${schemes[@]}"; do
	for offset in ${offsets}; do
		python3 "${script_dir}/esp_genpartition.py" ${verbose:+"${verbose}"} \
			-s "${scheme}" -b "${offset}" "${output_dir}"
	done
done
