# STR — TP2 | Parte I — 2026/2027 (algoritmos LiDAR e tempos)

Implementação em C11 das três etapas atribuídas ao grupo de algoritmos: leitura, pré-processamento/classificação e extração da área transitável/seleção de um caminho candidato. Inclui a Task 4 (medição dos tempos POSIX). Projeto académico de processamento offline, não controlador de um veículo real. Referência principal: enunciado Practical Assignment No2, 2026/2027, Part I, Tasks 1–4.

## Estrutura

```text
src/       leitura.c, obstaculos.c, caminho.c, main.c
include/   point_cloud.h (interfaces C e C++)
data/      três nuvens TXT originais do professor
scripts/   visualização em Python
tests/    testes sintéticos em C e verificação dos resultados reais
docs/     validação e limites da solução
build/    executáveis gerados (ignorado no Git)
results/  TXT e gráficos gerados (ignorado no Git)
```

## Compilar e executar em Ubuntu

```bash
sudo apt update
sudo apt install build-essential python3 python3-numpy python3-matplotlib
make
make run
make verify
make benchmark
make plots
```

Executar sempre a partir da raiz do projeto. `make verify` compila e executa os testes sintéticos e verifica as três nuvens fornecidas. `make plots` gera 12 gráficos sem abrir janelas. Para abrir a visualização interativa dos caminhos: `python3 scripts/visualizar_caminho.py`. Para visualizar os filtros: `python3 scripts/visualizar_filtros.py`. `make clean` elimina apenas `build/` e `results/`.

## Interfaces para as threads e ROS

- Etapa 1: `ler_ficheiro()` devolve um `t_point_cloud *` alocado; `calcular_estatisticas()` apresenta número de pontos, mínimo, máximo, média e desvio-padrão populacional.
- Etapa 2: `preprocessar()` altera os arrays *in place*, incluindo a ordem e o número de pontos. Deteta dois grupos recorrentes de reflexões próprias por caixas XYZ, antes de remover X negativo; remove coordenadas inválidas, pontos fora da ROI e retornos elevados isolados. `preprocessar_com_caixas()` permite alterar a calibração. `classificar_pontos()` devolve um array de `t_classe` alocado, alinhado com os índices da nuvem após os filtros.
- Etapa 3: `extrair_area_transitavel()` devolve uma nova estrutura `t_point_cloud *`, com apenas os pontos de chão considerados acessíveis segundo faixas de 20 cm. `escolher_caminho()` avalia 13 corredores retos e devolve `t_caminho` por valor. A área e os caminhos usam o mesmo critério de acessibilidade dos pontos. `valido=0` significa que não foi encontrado um caminho candidato suficiente.
- Libertar a nuvem original e a nova nuvem com `libertar_memoria()`, e o array de classificações com `free()`. A área extraída possui arrays independentes e pode ser vazia. `NULL` significa erro de alocação/argumento inválido.
- O consumidor (thread 2) só deve modificar a nuvem após receber a sua propriedade; a thread 3 não deve ler enquanto a thread 2 modifica. O array de classificações nunca deve ser usado com uma nuvem reordenada ou de outro frame. A nuvem da área transitável, e não o `t_caminho`, é a saída apropriada a publicar como nuvem de pontos no ROS. O header tem proteção `extern "C"` para integração C++.
- `main.c` é apenas um programa de testes sequencial. A Parte I inclui a medição de tempos com `clock_gettime(CLOCK_MONOTONIC)`. A ativação periódica, semáforos, threads e intervalo entre ativações da thread 1 pertencem à Parte II (Task 5); ROS 2/RViz2 e publicação da nuvem em `output_results` pertencem à Parte III (Task 6).

## Task 4 — Medição dos tempos de execução

`make run` imprime T1 (leitura e estatísticas), T2 (pré-processamento e classificação), T3 (extração da área e seleção de caminho) e a soma T1+T2+T3. O relógio monotónico mede tempo decorrido, incluindo E/S de leitura e os `printf` dos módulos (com `fflush(stdout)`), mas excluindo a exportação TXT/CSV, libertação final e gráficos. O critério é estritamente total < 95 ms. Cada corrida grava `results/tempos.csv`; uma falha temporal é indicada no terminal e no CSV, sem impedir a exportação dos resultados.

`make benchmark` executa 30 repetições por nuvem (90 medições); `make benchmark REPETICOES=100` permite aumentar a amostra. A saída dos módulos é redirecionada a um log, não ao terminal, pelo que a latência de apresentação pode diferir de `make run`. O script imprime mínimos, médias, máximos e falhas, grava `results/benchmark.csv` e `results/resumo_tempos.csv` e retorna erro se alguma amostra for >= 95 ms. Os tempos dependem da máquina, carga, cache e destino dos `printf`. Não constituem uma prova formal de WCET; repetir na VM e posteriormente medir a execução com threads/ROS 2. Não executar benchmark e run simultaneamente, pois partilham os ficheiros de saída.

## Resultados gerados

`results/classificacaoN.txt`: X Y Z classe (0 chão, 1 obstáculo, 2 desconhecido).

`results/area_transitavelN.txt`: X Y Z, exclusivamente pontos considerados acessíveis pelo algoritmo.

`results/caminhoN.txt`: valido angulo_graus distancia_m x_final y_final. Ângulo positivo aponta para Y positivo. Distância medida a partir do centro assumido do veículo.

`results/analise_cloudN.png`, `resultado_cloudN.png`, `filtros_cloudN.png`, `resultado_caminhoN.png`: visualizações reproduzíveis para o relatório.

## Git

Usar repositório privado/autorizado. Se o grupo já tem repositório, integrar numa branch própria sem substituir trabalho dos colegas. Versionar fontes, headers, Makefile, scripts, testes, documentação e dados originais quando permitido. Não versionar binários, ficheiros gerados nem gravações ROS grandes; `.gitignore` já exclui esses itens.

## Validação

Ver [docs/validacao.md](docs/validacao.md). Os dois clusters foram identificados empiricamente nos três ficheiros e removidos antes do filtro de X negativo; a identificação física dos componentes do carro não foi fornecida no enunciado. Os limiares e a posição do sensor são hipóteses de trabalho, não calibração certificada.

## Entrega do grupo

Relatório PDF com disciplina, título e número do trabalho, nomes dos alunos, turma e grupo na primeira página. Entrega no Nónio de um ZIP com relatório e ficheiros relevantes, com nome `tXgYr2-str27.zip` (substituir X e Y pela turma e grupo). O presente pacote é a Parte I, não a entrega final das três partes.
