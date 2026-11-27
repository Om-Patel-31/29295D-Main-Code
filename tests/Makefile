# Desktop-only C++11 host unit test build (ZERO VEX SDK / vex.h dependency).
CXX ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra -Werror -I../include

ifeq ($(OS),Windows_NT)
EXE := .exe
else
EXE :=
endif

TARGET := test_control$(EXE)

PURE_SRCS := \
	../src/tuning.cpp \
	../src/ladrc2.cpp \
	../src/odometry.cpp \
	../src/quintic.cpp \
	../src/bezier.cpp \
	../src/drive_controller.cpp \
	../src/localization.cpp \
	../src/subsystems.cpp \
	../src/drivetrain.cpp

.PHONY: all test clean

all: test

test: $(TARGET)
	./$(TARGET)

$(TARGET): test_control.cpp $(PURE_SRCS)
	$(CXX) $(CXXFLAGS) $^ -o $@

clean:
	rm -f test_control test_control.exe
