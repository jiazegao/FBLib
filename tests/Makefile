# Host tests for FBLib: the library's own sources, compiled for this computer
# against the PROS stand-ins in fakepros/ and the drivetrain physics in sim/.
#
#   make -C tests                          build and run every test
#   make -C tests ARGS=Pid                 only tests whose name contains "Pid"
#   make -C tests SAN=address,undefined    with AddressSanitizer and UBSan
#   make -C tests SAN=thread               with ThreadSanitizer
#   make -C tests sanitizers               plain, ASan+UBSan, then TSan
#   make -C tests CXX=clang++              any C++20 compiler works
#
# Needs no PROS toolchain and touches nothing outside tests/build.

ROOT := ..
CXX ?= g++
STD ?= gnu++20
OPT ?= -O1 -g
SAN ?=
ARGS ?=

comma := ,
BUILD := build/$(CXX)-$(if $(SAN),$(subst $(comma),-,$(SAN)),plain)

SANFLAGS := $(if $(SAN),-fsanitize=$(SAN) -fno-omit-frame-pointer -fno-sanitize-recover=all,)
WARNINGS := -Wall -Wextra -Wno-missing-field-initializers
# fakepros/ comes first so that "pros/..." resolves to the stand-ins
CPPFLAGS := -Ifakepros -I. -I$(ROOT)/include
CXXFLAGS := -std=$(STD) $(OPT) $(WARNINGS) $(SANFLAGS) -pthread -MMD -MP
LDFLAGS := $(SANFLAGS) -pthread

# The library minus the selector's screen and preview (LVGL needs the brain's display)
LIB_SRCS := $(filter-out $(ROOT)/src/FBLib/Auton_Selector/GUI.cpp $(ROOT)/src/FBLib/Auton_Selector/Path_Selector.cpp,\
                         $(sort $(shell find $(ROOT)/src/FBLib -name '*.cpp')))
HARNESS_SRCS := fakepros/kernel.cpp fakepros/devices.cpp sim/drive_world.cpp support/test_robot.cpp \
                framework/fbtest_main.cpp
TEST_SRCS := $(sort $(wildcard test_*.cpp))
# The competition template's routines, run as a path preview
TEMPLATE_SRCS := $(ROOT)/src/robot/autons.cpp $(ROOT)/src/robot/mechanisms.cpp $(ROOT)/src/robot/driver.cpp \
                 template/test_template.cpp

objs = $(patsubst %.cpp,$(BUILD)/obj/%.o,$(subst $(ROOT)/,root/,$(1)))

LIB_OBJS := $(call objs,$(LIB_SRCS))
HARNESS_OBJS := $(call objs,$(HARNESS_SRCS))
TEST_OBJS := $(call objs,$(TEST_SRCS))
TEMPLATE_OBJS := $(call objs,$(TEMPLATE_SRCS))
# The library in the vexsim simulator: Simulator.cpp built as vexsim builds it
# (-DVEXSIM, against fakepros/vexsim/sim.hpp), and the rest as it is. Only
# that file knows the difference.
SIMULATOR_SRC := $(ROOT)/src/FBLib/Simulator.cpp
SIMULATOR_OBJS := $(filter-out $(call objs,$(SIMULATOR_SRC)),$(LIB_OBJS)) $(BUILD)/obj/vexsim/Simulator.o \
                  $(call objs,simulator/test_simulator.cpp)

.PHONY: all test build sanitizers clean

all: test

build: $(BUILD)/fblib_tests $(BUILD)/template_tests $(BUILD)/simulator_tests

test: build
	$(BUILD)/fblib_tests $(ARGS)
	$(BUILD)/template_tests $(ARGS)
	$(BUILD)/simulator_tests $(ARGS)

sanitizers:
	$(MAKE) test SAN=
	$(MAKE) test SAN=address,undefined
	$(MAKE) test SAN=thread

$(BUILD)/fblib_tests: $(LIB_OBJS) $(HARNESS_OBJS) $(TEST_OBJS)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/template_tests: $(LIB_OBJS) $(HARNESS_OBJS) $(TEMPLATE_OBJS)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/simulator_tests: $(SIMULATOR_OBJS) $(HARNESS_OBJS)
	$(CXX) $^ $(LDFLAGS) -o $@

$(BUILD)/obj/vexsim/Simulator.o: $(SIMULATOR_SRC)
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) -DVEXSIM=1 $(CXXFLAGS) -c $< -o $@

$(BUILD)/obj/root/%.o: $(ROOT)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

$(BUILD)/obj/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

clean:
	rm -rf build

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)
