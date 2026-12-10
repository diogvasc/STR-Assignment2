CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2
CPPFLAGS = -Iinclude
LDLIBS = -lm
SRC = src/main.c src/reader.c src/obstacles.c src/path.c
.PHONY: all run plots test verify clean run_threads
all: build/project
build/project: $(SRC) include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRC) $(LDLIBS) -o $@
run: all
	mkdir -p results
	./build/project
plots: run
	MPLBACKEND=Agg python3 scripts/visualize.py
	MPLBACKEND=Agg python3 scripts/visualize_classification.py
	MPLBACKEND=Agg python3 scripts/visualize_path.py
	MPLBACKEND=Agg python3 scripts/visualize_filters.py
build/test_algorithms: tests/test_algorithms.c src/reader.c src/obstacles.c src/path.c include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) tests/test_algorithms.c src/reader.c src/obstacles.c src/path.c $(LDLIBS) -o $@
test: build/test_algorithms
	./build/test_algorithms
verify: run test
	python3 tests/check_results.py
clean:
	rm -rf build results

# Task 4: repeated benchmark; fails if any sample reaches 95 ms
REPETITIONS ?= 30
.PHONY: benchmark
benchmark: all
	python3 tests/measure_times.py --repetitions $(REPETITIONS)

build/project_threads: src/main_threads.c src/reader.c src/obstacles.c src/path.c include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) -pthread src/main_threads.c src/reader.c src/obstacles.c src/path.c $(LDLIBS) -o $@
run_threads: build/project_threads
	./build/project_threads
