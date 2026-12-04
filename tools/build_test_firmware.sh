#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_dir="$root/tests/firmware_src"
output_dir="$root/tests/fixtures/elf"
compiler="${ARM_NONE_EABI_GCC:-arm-none-eabi-gcc}"

mkdir -p "$output_dir"
build_fixture() {
    local fixture="$source_dir/$1" output="$output_dir/$2.elf"
    shift 2
    "$compiler" -mcpu=cortex-m4 -mthumb -nostdlib -Wl,--build-id=none \
        -Wl,-T,"$fixture/linker.ld" "$fixture/startup.S" "$@" -o "$output"
}

build_fixture elf_fixture split_image -mfpu=fpv4-sp-d16 -mfloat-abi=hard
build_fixture startup_fixture startup_runtime
build_fixture scheduler_tick_fixture scheduler_tick
build_fixture hardware_compare_fixture hardware_compare
build_fixture hard_float_fixture hard_float -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -std=c11 \
    -O1 \
    -ffreestanding \
    -fno-builtin \
    -fno-inline \
    -fno-ipa-cp \
    -ffp-contract=off \
    -fno-stack-protector \
    -fno-unwind-tables \
    -fno-asynchronous-unwind-tables \
    "$source_dir/hard_float_fixture/hard_float.c"

echo "wrote $output_dir/split_image.elf, $output_dir/startup_runtime.elf, $output_dir/scheduler_tick.elf, $output_dir/hardware_compare.elf, and $output_dir/hard_float.elf"
