# SPDX-License-Identifier: MIT OR Apache-2.0
.PHONY: host check check-all cross release
CHECKS := headers libraries chain sdk flagship bridge whoami mcp bench baremetal
.PHONY: $(CHECKS:%=check-%)
host:
	bash scripts/build_matrix.sh --host-check

# One job per CPU core unless the caller chose a -j. The output of each check is printed in one piece.
check:
	+$(MAKE) $(if $(filter -j%,$(MAKEFLAGS)),,-j$(shell nproc)) --output-sync=target --no-print-directory check-all

check-all: $(CHECKS:%=check-%)

check-headers: host
	$(CXX) $(CXXFLAGS) -std=c++17 -Wall -Wextra -Werror -Iinclude -Icapture/include -Iusb/include tests/test_headers.cpp build/host/libebm_*.a -o build/host/test_headers
	build/host/test_headers
check-libraries: host
	cd build/host && ./test_capture && ./test_usb_codec
	cd build/host && python3 -B ../../usb/tests/test_ebm_stream.py
check-chain: host
	python3 -B tests/test_e2e_chain.py build/host/test_e2e_chain
check-sdk:
	python3 -B tests/test_sdk_manifests.py
check-flagship:
	python3 -B tests/test_flagship_40mhz_regression.py
check-bridge:
	python3 -B bridges/observatory_rx_adapter/test_bridge.py
check-whoami: host
	python3 -B tests/test_whoami.py build/host/test_whoami
check-mcp:
	python3 -B tests/test_mcp_server.py
check-bench:
	python3 -B host/bench.py selftest
check-baremetal:
	$(MAKE) -C baremetal check OUT=../build/baremetal_host

cross:
	bash scripts/build_matrix.sh --cross $(CHIP)
release:
	bash scripts/build_matrix.sh --release $(CHIP)
