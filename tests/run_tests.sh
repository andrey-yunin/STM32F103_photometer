#!/usr/bin/env bash
#
# HOST-тесты Photometer: сборка gcc на ПК, без платы.
# HAL и CMSIS-RTOS2 подменяются заглушками из tests/stubs.
#
# Запуск:  ./tests/run_tests.sh        (из корня репозитория)
#          ./run_tests.sh              (из каталога tests)
#
set -euo pipefail

cd "$(dirname "$0")"

CC="${CC:-gcc}"
CFLAGS=(-std=gnu11 -Wall -Wextra -Werror -Istubs -I../App/inc)
OUT="${TMPDIR:-/tmp}"

build_and_run() {
    local name="$1"
    local bin="${OUT}/photometer_${name}"

    echo "== ${name} =="
    "${CC}" "${CFLAGS[@]}" "${name}.c" stubs/hal_stub.c stubs/os_stub.c -o "${bin}"
    "${bin}"
}

build_and_run test_can_acceptance
build_and_run test_config_checksum

echo "Все HOST-тесты Photometer: PASS"
