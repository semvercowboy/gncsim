CMAKE ?= cmake
BUILD_DIR ?= build
BUILD_TYPE ?= Release

.PHONY: all check-cmake configure clean

all: configure
	$(CMAKE) --build $(BUILD_DIR) --target gncsim

check-cmake:
	@command -v $(CMAKE) >/dev/null 2>&1 || { \
		echo "CMake is required. Install it with: brew install cmake"; \
		exit 1; \
	}

configure: check-cmake
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=$(BUILD_TYPE)

clean:
	rm -rf $(BUILD_DIR)
