#!/bin/sh
# Builds target/obj/voodoo_i2c_hid_core.o: one object with the i2chid_* functions of VoodooI2CHIDCore.h and
# nothing else, the file to link into the kext in place of VoodooI2CHIDCore.c.
#
#   ./build-object.sh                              # for the host (tests)
#   TARGET=x86_64-apple-darwin ./build-object.sh   # for the kext (needs: rustup target add x86_64-apple-darwin)
#
# It fails if the object needs a symbol the kernel does not export: the compiler may call the memory
# functions below (they are in libkern); anything else (panic, unwinding, formatting, 128-bit division, ...)
# means a code change pulled in the Rust runtime.
set -eu
cd "$(dirname "$0")"
mkdir -p target/obj
out=target/obj/voodoo_i2c_hid_core.o
rm -f "$out"
# no-redzone: interrupts in the kernel run on the same stack and overwrite what is below rsp (clang -mkernel
# turns it off for the C++ side, the macOS Rust targets leave it on)
# cargo does not run rustc again for an unchanged crate, and then no object is written
touch src/lib.rs
cargo rustc --release --lib --crate-type=staticlib ${TARGET:+--target "$TARGET"} -- \
    -C lto=fat -C embed-bitcode=yes -C no-redzone=yes --emit=obj="$out"
undefined=$(nm -u "$out" | awk '{print $NF}' | sort -u)
echo "undefined symbols: $(echo $undefined | tr '\n' ' ')"
for symbol in $undefined; do
    case $symbol in
        memset|memcpy|memmove|memcmp|bcmp|___bzero|_memset|_memcpy|_memmove|_memcmp|_bcmp) ;;
        *) echo "unexpected undefined symbol: $symbol" >&2; exit 1 ;;
    esac
done
echo "exported symbols: $(nm -g --defined-only "$out" | awk '{print $NF}' | sort | tr '\n' ' ')"
