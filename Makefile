CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2
CPPFLAGS = -Iinclude
LDLIBS = -lm
SRC = src/main.c src/leitura.c src/obstaculos.c src/caminho.c
.PHONY: all run plots test verify clean run_threads
all: build/projeto
build/projeto: $(SRC) include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRC) $(LDLIBS) -o $@
run: all
	mkdir -p results
	./build/projeto
plots: run
	MPLBACKEND=Agg python3 scripts/visualizar.py
	MPLBACKEND=Agg python3 scripts/visualizar_classificacao.py
	MPLBACKEND=Agg python3 scripts/visualizar_caminho.py
	MPLBACKEND=Agg python3 scripts/visualizar_filtros.py
build/teste_algoritmos: tests/teste_algoritmos.c src/leitura.c src/obstaculos.c src/caminho.c include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) tests/teste_algoritmos.c src/leitura.c src/obstaculos.c src/caminho.c $(LDLIBS) -o $@
test: build/teste_algoritmos
	./build/teste_algoritmos
verify: run test
	python3 tests/verificar_resultados.py
clean:
	rm -rf build results

# Task 4: ensaio repetido; falha se alguma amostra atingir 95 ms
REPETICOES ?= 30
.PHONY: benchmark
benchmark: all
	python3 tests/medir_tempos.py --repeticoes $(REPETICOES)

build/projeto_threads: src/main_threads.c src/leitura.c src/obstaculos.c src/caminho.c include/point_cloud.h
	mkdir -p build
	$(CC) $(CPPFLAGS) $(CFLAGS) -pthread src/main_threads.c src/leitura.c src/obstaculos.c src/caminho.c $(LDLIBS) -o $@
run_threads: build/projeto_threads
	./build/projeto_threads
