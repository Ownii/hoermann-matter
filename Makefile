CXX_CORE = c++ -std=c++17 -Wall -Wextra -Werror -Icomponents/core/include components/core/src/*.cpp

test:
	@mkdir -p build-host
	$(CXX_CORE) test/host/test_core.cpp -o build-host/test_core && build-host/test_core

fuzz:
	@mkdir -p build-host
	$(CXX_CORE) -O2 test/host/fuzz_door.cpp -o build-host/fuzz_door && build-host/fuzz_door

host:
	@mkdir -p build-host
	$(CXX_CORE) test/host/hcp_host.cpp -o build-host/hcp_host

e2e: host
	python3 tools/test_sim_e2e.py build-host/hcp_host

# Firmware, needs the activated ESP-IDF environment (README).
SECRETS = secrets/ota_signing_key.pem secrets/chip_project_config.h

fw: build/sdkconfig $(SECRETS)
	idf.py -B build -D SDKCONFIG=$(CURDIR)/build/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults" build

fw-sim: build-sim/sdkconfig $(SECRETS)
	idf.py -B build-sim -D PROJECT_VER=$$(git describe --always --tags --dirty)-sim -D SDKCONFIG=$(CURDIR)/build-sim/sdkconfig -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.sim" build

# IDF ignores changed defaults once an sdkconfig exists, so drop it and let idf.py regenerate it.
build/sdkconfig: sdkconfig.defaults
build-sim/sdkconfig: sdkconfig.defaults sdkconfig.defaults.sim
build/sdkconfig build-sim/sdkconfig:
	rm -f $@

secrets/%:
	@echo "$@ is missing: run tools/gen_secrets.sh first (or restore your backup)." >&2; exit 1

.PHONY: test fuzz host e2e fw fw-sim
