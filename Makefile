CXXFLAGS ?= -O3
BIN := build/solve
DEMO := $(BIN) match --config examples/demo.json --types 001 --threads 2 --daytime 0.5 --seed 7

.PHONY: all demo test
all: $(BIN)

$(BIN): src/solve.cpp $(wildcard src/*.hpp) Makefile
	mkdir -p build
	$(CXX) $(CXXFLAGS) -std=c++17 -pthread src/solve.cpp -o $@

demo: $(BIN)
	$(DEMO)

test: $(BIN)
	@result="$$($(DEMO))" && echo "$$result" && echo "$$result" | grep -Eq '^RESULT brands [1-9][0-9]* dailySum [1-9][0-9]* servings [1-9][0-9]* valid 1$$'
