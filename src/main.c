#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "point_cloud.h"

#define DEADLINE_MS 95.0

static double agora_ms(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

static int guardar_resultados(int n, const t_point_cloud *cloud,
                              const t_classe *classes,
                              const t_point_cloud *area, t_caminho caminho)
{
    char nome[100];
    snprintf(nome, sizeof nome, "results/classificacao%d.txt", n);
    FILE *f = fopen(nome, "w");
    if (!f) return -1;
    for (int j = 0; j < cloud->npoints; ++j)
        fprintf(f, "%.6f %.6f %.6f %d\n", cloud->x[j], cloud->y[j], cloud->z[j], classes[j]);
    int erro = ferror(f);
    if (fclose(f) != 0 || erro) return -1;

    snprintf(nome, sizeof nome, "results/area_transitavel%d.txt", n);
    f = fopen(nome, "w");
    if (!f) return -1;
    for (int j = 0; j < area->npoints; ++j)
        fprintf(f, "%.6f %.6f %.6f\n", area->x[j], area->y[j], area->z[j]);
    erro = ferror(f);
    if (fclose(f) != 0 || erro) return -1;

    snprintf(nome, sizeof nome, "results/caminho%d.txt", n);
    f = fopen(nome, "w");
    if (!f) return -1;
    fprintf(f, "%d %.6f %.6f %.6f %.6f\n", caminho.valido, caminho.angulo,
            caminho.distancia, caminho.x_final, caminho.y_final);
    erro = ferror(f);
    return (fclose(f) != 0 || erro) ? -1 : 0;
}

int main(void)
{
    const char *ficheiros[] = {"data/point_cloud1.txt", "data/point_cloud2.txt", "data/point_cloud3.txt"};
    FILE *tempos = fopen("results/tempos.csv", "w");
    if (!tempos) { perror("results/tempos.csv"); return EXIT_FAILURE; }
    fprintf(tempos, "cloud,t1_ms,t2_ms,t3_ms,total_ms,deadline_ok\n");
    int falhas = 0;
    for (int i = 0; i < 3; ++i) {
        printf("\n====================================\nFicheiro: %s\n====================================\n", ficheiros[i]);
        fflush(stdout);
        // Task 4: tempo decorrido de cada modulo
        double inicio = agora_ms();
        t_point_cloud *cloud = ler_ficheiro(ficheiros[i]);
        if (!cloud) { fclose(tempos); return EXIT_FAILURE; }
        calcular_estatisticas(cloud);
        fflush(stdout);
        double fim1 = agora_ms();

        preprocessar(cloud);
        t_classe *classes = classificar_pontos(cloud);
        if (!classes) { libertar_memoria(cloud); fclose(tempos); return EXIT_FAILURE; }
        fflush(stdout);
        double fim2 = agora_ms();

        t_point_cloud *area = extrair_area_transitavel(cloud, classes);
        if (!area) { free(classes); libertar_memoria(cloud); fclose(tempos); return EXIT_FAILURE; }
        printf("Pontos da area transitavel: %d\n", area->npoints);
        t_caminho caminho = escolher_caminho(cloud, classes);
        fflush(stdout);
        double fim3 = agora_ms();

        double t1 = fim1 - inicio, t2 = fim2 - fim1, t3 = fim3 - fim2;
        double total = fim3 - inicio;
        int ok = total < DEADLINE_MS;
        falhas += !ok;
        printf("\n--- Task 4: tempos de execucao ---\n");
        printf("Modulo 1 (leitura + estatisticas): %.6f ms\n", t1);
        printf("Modulo 2 (filtros + classificacao): %.6f ms\n", t2);
        printf("Modulo 3 (area + caminho): %.6f ms\n", t3);
        printf("Total: %.6f ms | Deadline < 95 ms: %s\n", total, ok ? "CUMPRIDA" : "FALHOU");
        fprintf(tempos, "%d,%.9f,%.9f,%.9f,%.9f,%d\n", i+1, t1, t2, t3, total, ok);

        int erro = guardar_resultados(i+1, cloud, classes, area, caminho);
        libertar_memoria(area);
        free(classes);
        libertar_memoria(cloud);
        if (erro) { perror("guardar_resultados"); fclose(tempos); return EXIT_FAILURE; }
    }
    int erro = ferror(tempos);
    if (fclose(tempos) != 0 || erro) return EXIT_FAILURE;
    printf("\nDeadline: %d/3 nuvens dentro de 95 ms nesta execucao.\n", 3-falhas);

    return EXIT_SUCCESS;
}
