CXX        := clang++
AR         := ar
CXXFLAGS   := -std=c++17 -arch arm64 -O2 -Wall -Wextra -Wpedantic -fPIC -Iinclude
FRAMEWORKS := -framework IOKit -framework CoreFoundation

BUILD_DIR  := build
LIB_SRCS   := src/protocol.cpp src/ahrs.cpp src/device.cpp src/c_api.cpp
LIB_OBJS   := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(LIB_SRCS))
CLI_OBJ    := $(BUILD_DIR)/cli.o
TEST_OBJ   := $(BUILD_DIR)/test_protocol.o

STATIC_LIB := $(BUILD_DIR)/libxreal_xbx.a
SHARED_LIB := $(BUILD_DIR)/libxreal_xbx.dylib
CLI_BIN    := $(BUILD_DIR)/xreal_xbx_cli
TEST_BIN   := $(BUILD_DIR)/test_protocol

HEADERS    := include/xreal_xbx/types.hpp include/xreal_xbx/protocol.hpp include/xreal_xbx/ahrs.hpp include/xreal_xbx/device.hpp include/xreal_xbx/c_api.h

.PHONY: all clean test

all: $(STATIC_LIB) $(SHARED_LIB) $(CLI_BIN)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.cpp $(HEADERS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(STATIC_LIB): $(LIB_OBJS)
	$(AR) rcs $@ $^

$(SHARED_LIB): $(LIB_OBJS)
	$(CXX) -arch arm64 -dynamiclib -install_name @rpath/libxreal_xbx.dylib -o $@ $^ $(FRAMEWORKS)

$(CLI_BIN): $(CLI_OBJ) $(STATIC_LIB)
	$(CXX) -arch arm64 -o $@ $(CLI_OBJ) $(STATIC_LIB) $(FRAMEWORKS)

$(TEST_BIN): $(TEST_OBJ) $(BUILD_DIR)/protocol.o $(BUILD_DIR)/ahrs.o
	$(CXX) -arch arm64 -o $@ $^

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -rf $(BUILD_DIR)
