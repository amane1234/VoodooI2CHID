# Host tests for the wire protocol (VoodooI2CHIDProtocol.h) and the device life cycle (reset, power,
# interrupt/polling, input reports). The kext runs the Rust crate VoodooI2CHIDCoreRust; the C originals
# (ProtocolReference.h, VoodooI2CHIDCore.c) are tested by `make test` and serve as references.
#
#   make test                 unit tests under AddressSanitizer and UBSan
#   make fuzz                 build the libFuzzer targets
#   make run-fuzz             run every fuzzer for FUZZ_SECONDS (default 60) on the corpus in corpus/<target>
#
# Needs clang with libFuzzer for the fuzz targets (Linux: clang + libclang-rt-dev, macOS: Homebrew llvm;
# Apple's clang has no libFuzzer). The unit tests build with any C++17 compiler.

ifeq ($(origin CXX),default)
CXX := clang++
endif
FUZZ_SECONDS ?= 60
SRC_DIR := ../VoodooI2CHID
BUILD := build

CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Werror -I$(SRC_DIR) -I.
SANITIZE := -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer
HEADERS := $(SRC_DIR)/VoodooI2CHIDProtocol.h I2CHIDCompat.hpp Reference.hpp ProtocolReference.h
# The C core and the protocol helpers as they were before the Rust port
REFERENCE := -DI2CHID_PROTOCOL_REFERENCE

CC_FLAGS := -std=c11 -O1 -g -Wall -Wextra -Werror -Wno-unused-parameter -I$(SRC_DIR) -I.
CORE := $(SRC_DIR)/VoodooI2CHIDCore.c
CORE_HEADERS := $(SRC_DIR)/VoodooI2CHIDCore.h $(SRC_DIR)/VoodooI2CHIDProtocol.h ProtocolReference.h FakeHID.h
DIFF_CASES ?= 20000
REPLAY_CASES ?= 100000

FUZZERS := fuzz_input_read fuzz_set_report fuzz_core

RUST_DIR := ../VoodooI2CHIDCoreRust
RUST_OBJ := $(RUST_DIR)/target/obj/voodoo_i2c_hid_core.o
RBUILD := build-rust

.PHONY: test test-rust fuzz run-fuzz clean rust-object

test: $(BUILD)/unit $(BUILD)/hid_unit $(BUILD)/hid_diff $(BUILD)/fuzz_core_replay
	./$(BUILD)/unit
	./$(BUILD)/hid_unit
	./$(BUILD)/hid_diff $(DIFF_CASES)
	./$(BUILD)/fuzz_core_replay $(REPLAY_CASES) corpus/fuzz_core/*

# The same host tests against the Rust code (VoodooI2CHIDCoreRust) that the kext links: the unit tests, the
# differential tests against the originals and the replay of the fuzz target
test-rust: $(RBUILD)/unit $(RBUILD)/proto_diff $(RBUILD)/hid_unit $(RBUILD)/hid_diff $(RBUILD)/fuzz_core_replay $(RBUILD)/mt_diff $(RBUILD)/touch_diff $(RBUILD)/sensor_diff
	./$(RBUILD)/unit
	./$(RBUILD)/sensor_diff
	./$(RBUILD)/proto_diff
	./$(RBUILD)/touch_diff
	./$(RBUILD)/mt_diff
	./$(RBUILD)/hid_unit
	./$(RBUILD)/hid_diff $(DIFF_CASES)
	./$(RBUILD)/fuzz_core_replay $(REPLAY_CASES) corpus/fuzz_core/*

# Always rebuilt: cargo decides whether anything changed
rust-object:
	$(RUST_DIR)/build-object.sh
# The empty recipe makes make look at the object again, so that tests relink after a change to the crate
$(RUST_OBJ): rust-object ;

$(RBUILD)/hid_unit: HIDCoreTests.c $(RUST_OBJ) $(CORE_HEADERS) | $(RBUILD)
	$(CC) $(CC_FLAGS) $(SANITIZE) HIDCoreTests.c $(RUST_OBJ) -o $@

$(RBUILD)/hid_diff: HIDDiff.cpp HIDReference.hpp $(RUST_OBJ) $(CORE_HEADERS) I2CHIDCompat.hpp | $(RBUILD)
	$(CXX) $(CXXFLAGS) -Wno-unused-parameter -Wno-unused-variable -Wno-non-c-typedef-for-linkage $(SANITIZE) HIDDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/unit: I2CHIDProtocolTests.cpp $(HEADERS) $(RUST_OBJ) | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) I2CHIDProtocolTests.cpp $(RUST_OBJ) -o $@

$(RBUILD)/proto_diff: ProtoDiff.cpp $(HEADERS) $(RUST_OBJ) | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) ProtoDiff.cpp $(RUST_OBJ) -o $@

# The gesture functions of the driver, between their markers, to compile them against stand-ins for IOKit
$(RBUILD)/TouchGlue.inc: $(SRC_DIR)/VoodooI2CTouchscreenHIDEventDriver.cpp | $(RBUILD)
	sed -n '/^\/\/ \[gestures\]/,/^\/\/ \[end of gestures\]/p' $< > $@

$(RBUILD)/touch_diff: TouchDiff.cpp TouchReference.hpp $(RBUILD)/TouchGlue.inc $(RUST_OBJ) $(SRC_DIR)/VoodooI2CHIDTouchCore.h | $(RBUILD)
	$(CXX) $(CXXFLAGS) -Wno-unused-parameter $(SANITIZE) -I$(RBUILD) TouchDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/sensor_diff: SensorDiff.cpp $(RUST_OBJ) $(SRC_DIR)/VoodooI2CHIDSensorCore.h | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) SensorDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/mt_diff: MtDiff.cpp MtReference.hpp $(RUST_OBJ) $(SRC_DIR)/VoodooI2CHIDMultitouchCore.h | $(RBUILD)
	$(CXX) $(CXXFLAGS) -Wno-unused-parameter $(SANITIZE) MtDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/fuzz_core_replay: fuzz_core.c $(RUST_OBJ) $(CORE_HEADERS) | $(RBUILD)
	$(CC) $(CC_FLAGS) -DFUZZ_REPLAY $(SANITIZE) fuzz_core.c $(RUST_OBJ) -o $@

$(RBUILD):
	mkdir -p $@

$(BUILD)/hid_unit: HIDCoreTests.c $(CORE) $(CORE_HEADERS) | $(BUILD)
	$(CC) $(CC_FLAGS) $(REFERENCE) $(SANITIZE) HIDCoreTests.c $(CORE) -o $@

$(BUILD)/core.o: $(CORE) $(CORE_HEADERS) | $(BUILD)
	$(CC) $(CC_FLAGS) $(REFERENCE) $(SANITIZE) -c $(CORE) -o $@

$(BUILD)/hid_diff: HIDDiff.cpp HIDReference.hpp $(BUILD)/core.o $(CORE_HEADERS) I2CHIDCompat.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(REFERENCE) -Wno-unused-parameter -Wno-unused-variable -Wno-non-c-typedef-for-linkage $(SANITIZE) HIDDiff.cpp $(BUILD)/core.o -o $@

# libFuzzer is not available everywhere: this replays random inputs plus the corpus through the same body
$(BUILD)/fuzz_core_replay: fuzz_core.c $(CORE) $(CORE_HEADERS) | $(BUILD)
	$(CC) $(CC_FLAGS) $(REFERENCE) -DFUZZ_REPLAY $(SANITIZE) fuzz_core.c $(CORE) -o $@

$(BUILD)/unit: I2CHIDProtocolTests.cpp $(HEADERS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(REFERENCE) $(SANITIZE) $< -o $@

fuzz: $(addprefix $(BUILD)/,$(FUZZERS))

$(BUILD)/fuzz_core: fuzz_core.c $(CORE) $(CORE_HEADERS) | $(BUILD)
	$(CC) $(CC_FLAGS) $(REFERENCE) $(SANITIZE) -fsanitize=fuzzer fuzz_core.c $(CORE) -o $@

# These two fuzz the protocol helpers the kext runs, so they link the Rust object
$(BUILD)/fuzz_input_read $(BUILD)/fuzz_set_report: $(BUILD)/fuzz_%: fuzz_%.cpp $(HEADERS) $(RUST_OBJ) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) -fsanitize=fuzzer $< $(RUST_OBJ) -o $@

run-fuzz: fuzz
	@for f in $(FUZZERS); do \
		mkdir -p corpus/$$f $(BUILD)/corpus/$$f; \
		echo "== $$f ($(FUZZ_SECONDS) s)"; \
		./$(BUILD)/$$f -max_total_time=$(FUZZ_SECONDS) -print_final_stats=1 $(BUILD)/corpus/$$f corpus/$$f || exit 1; \
	done

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD) $(RBUILD)
