# Host-side Autumn tests. Not part of the PROS `make` or the template zip.
# src/main.cpp is compiled by `make libautumn` / `make`, not by this suite.
# Prefer gnu++26 (matches common.mk) but fall back to gnu++20 so the suite
# builds on distro compilers older than GCC 14. Override with CXX_STANDARD=.
CXX ?= g++
CXX_STANDARD ?= $(shell echo 'int main(){}' | $(CXX) -std=gnu++26 -x c++ -fsyntax-only - >/dev/null 2>&1 \
	&& echo gnu++26 || echo gnu++20)
ROOT := ..
BUILD := build

AUTUMN_SRC := $(wildcard $(ROOT)/src/autumn/*.cpp) \
	$(wildcard $(ROOT)/src/autumn/*/*.cpp) \
	$(wildcard $(ROOT)/src/autumn/*/*/*.cpp)
SRCS := $(AUTUMN_SRC) $(wildcard *.cpp) stubs/pros/detail/scheduler.cpp
BASE_CXXFLAGS := -std=$(CXX_STANDARD) -O1 -g -pthread -D_USE_MATH_DEFINES -DAUTUMN_RESOLVER_TRACE \
	-DAUTUMN_HOST_TEST -Istubs -I$(ROOT)/include -I. \
	-Wall -Wextra -Wno-unused-parameter -Wno-deprecated-literal-operator
CXXFLAGS := $(BASE_CXXFLAGS)
ASAN_FLAGS := -fsanitize=address,undefined -fno-omit-frame-pointer
TARGET := $(BUILD)/autumn_tests

.PHONY: all clean asan
all: $(TARGET)
	$(TARGET)

asan:
	$(MAKE) clean
	$(MAKE) all CXXFLAGS='$(BASE_CXXFLAGS) $(ASAN_FLAGS)'
	ASAN_OPTIONS=detect_stack_use_after_return=1 $(TARGET)

$(BUILD):
	mkdir -p $(BUILD)

$(TARGET): $(SRCS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $@

clean:
	$(RM) -r $(BUILD)
