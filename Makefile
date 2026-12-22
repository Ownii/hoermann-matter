test:
	@mkdir -p build-host
	c++ -std=c++17 -Wall -Wextra -Werror -Icomponents/core/include components/core/src/*.cpp test/host/test_core.cpp -o build-host/test_core && build-host/test_core

.PHONY: test
