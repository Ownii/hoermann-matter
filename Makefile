test:
	@mkdir -p build-host
	c++ -std=c++17 -Wall -Wextra -Werror -Icomponents/core/include components/core/src/*.cpp test/host/test_core.cpp -o build-host/test_core && build-host/test_core

host:
	@mkdir -p build-host
	c++ -std=c++17 -Wall -Wextra -Werror -Icomponents/core/include components/core/src/*.cpp test/host/hcp_host.cpp -o build-host/hcp_host

e2e: host
	python3 tools/test_sim_e2e.py build-host/hcp_host

.PHONY: test host e2e
