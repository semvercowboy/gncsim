GCC12  := /opt/rh/gcc-toolset-12/root/usr/bin
CC     := $(GCC12)/gcc
CXX    := $(GCC12)/g++
AR     := $(GCC12)/ar
RANLIB := $(GCC12)/ranlib

CXXFLAGS := -std=c++17 -Wall -Wextra -fPIC
CFLAGS   := -Wall -Wextra -fPIC

DEBUG ?= 0
ifeq ($(DEBUG),1)
    CXXFLAGS += -g -O0 -DDEBUG
else
    CXXFLAGS += -O2 -DNDEBUG
endif

BUILD_DIR      := build
ARCH           := $(shell uname -m)
BIN_DIR        := bin/$(ARCH)
INSTALL_PREFIX ?= /usr/local

DYNAMICS_SRCS := lib/dynamics/dynamics.cpp
DYNAMICS_OBJS := $(DYNAMICS_SRCS:lib/dynamics/%.cpp=$(BUILD_DIR)/dynamics/%.o)
DYNAMICS_LIB  := $(BUILD_DIR)/dynamics/libdynamics.a

NAV_SRCS := lib/nav/nav.cpp
NAV_OBJS := $(NAV_SRCS:lib/nav/%.cpp=$(BUILD_DIR)/nav/%.o)
NAV_LIB  := $(BUILD_DIR)/nav/libnav.a

GUIDANCE_SRCS := lib/guidance/guidance.cpp
GUIDANCE_OBJS := $(GUIDANCE_SRCS:lib/guidance/%.cpp=$(BUILD_DIR)/guidance/%.o)
GUIDANCE_LIB  := $(BUILD_DIR)/guidance/libguidance.a

SRC_SRCS := src/main.cpp
SRC_OBJS := $(SRC_SRCS:src/%.cpp=$(BUILD_DIR)/src/%.o)
EXE      := $(BIN_DIR)/meridian

INCLUDES := -Ilib/dynamics -Ilib/nav -Ilib/guidance

ALL_DEPS := $(DYNAMICS_OBJS:.o=.d) $(NAV_OBJS:.o=.d) $(GUIDANCE_OBJS:.o=.d) $(SRC_OBJS:.o=.d)

.PHONY: all clean

all: $(EXE)

$(EXE): $(SRC_OBJS) $(DYNAMICS_LIB) $(NAV_LIB) $(GUIDANCE_LIB)
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -o $@ $(SRC_OBJS) \
	    -L$(BUILD_DIR)/dynamics  -ldynamics  \
	    -L$(BUILD_DIR)/nav       -lnav       \
	    -L$(BUILD_DIR)/guidance  -lguidance  \
	    -pthread

$(DYNAMICS_LIB): $(DYNAMICS_OBJS)
	$(AR) rcs $@ $^
	$(RANLIB) $@

$(NAV_LIB): $(NAV_OBJS)
	$(AR) rcs $@ $^
	$(RANLIB) $@

$(GUIDANCE_LIB): $(GUIDANCE_OBJS)
	$(AR) rcs $@ $^
	$(RANLIB) $@

$(BUILD_DIR)/dynamics/%.o: lib/dynamics/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -Ilib/dynamics -MMD -MP -c $< -o $@

$(BUILD_DIR)/nav/%.o: lib/nav/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -Ilib/dynamics -Ilib/nav -MMD -MP -c $< -o $@

$(BUILD_DIR)/guidance/%.o: lib/guidance/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -Ilib/dynamics -Ilib/nav -Ilib/guidance -MMD -MP -c $< -o $@

$(BUILD_DIR)/src/%.o: src/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -MMD -MP -c $< -o $@

clean:
	rm -rf $(BUILD_DIR) bin

-include $(ALL_DEPS)
