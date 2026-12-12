CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic
LDFLAGS ?= -pthread

TARGET := psmp6040
TEST := protocol_test
SRC := psmp6040.cpp
HDR := canbus.hpp cia402.hpp

.PHONY: all clean run test

all: $(TARGET)

$(TARGET): $(SRC) $(HDR)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(TARGET) $(LDFLAGS)

$(TEST): protocol_test.cpp $(HDR)
	$(CXX) $(CXXFLAGS) protocol_test.cpp -o $(TEST) $(LDFLAGS)

run: $(TARGET)
	./$(TARGET)

test: $(TEST)
	./$(TEST)

clean:
	rm -f $(TARGET) $(TEST)
