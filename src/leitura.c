#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "point_cloud.h"

t_point_cloud *ler_ficheiro(const char *filename)
{
    FILE *file;
    double x, y, z;
    int n = 0;

    file = fopen(filename, "r");

    if (file == NULL) {
        printf("Erro ao abrir %s\n", filename);
        return NULL;
    }

    while (fscanf(file, "%lf %lf %lf", &x, &y, &z) == 3) { //Cada vez que conseguimos ler três valores, incrementamos o contador de pontos
        n++;
    }

    if (n == 0) {
        fclose(file);
        return NULL;
    }

    t_point_cloud *cloud = malloc(sizeof(t_point_cloud));

    if (cloud == NULL) {
        fclose(file);
        return NULL;
    }

    cloud->npoints = n;

    cloud->x = malloc(n * sizeof(double));
    cloud->y = malloc(n * sizeof(double));
    cloud->z = malloc(n * sizeof(double));

    if (cloud->x == NULL || cloud->y == NULL ||
        cloud->z == NULL) {
        libertar_memoria(cloud);
        fclose(file);
        return NULL;
    }

    rewind(file);

    for (int i = 0; i < n; i++) {
        if (fscanf(file, "%lf %lf %lf",
                   &cloud->x[i],
                   &cloud->y[i],
                   &cloud->z[i]) != 3) {
            libertar_memoria(cloud);
            fclose(file);
            return NULL;
        }
    }

    fclose(file);

    return cloud;
}


static void estatisticas_eixo(const double *v,
                              int n, char eixo)
{
    double min = v[0];
    double max = v[0];
    double soma = 0.0;
    double variancia = 0.0;

    for (int i = 0; i < n; i++) {

        if (v[i] < min)
            min = v[i];

        if (v[i] > max)
            max = v[i];

        soma += v[i];
    }

    double media = soma / n;

    for (int i = 0; i < n; i++) {
        double diferenca = v[i] - media;
        variancia += diferenca * diferenca;
    }

    variancia = variancia / n;

    double desvio = sqrt(variancia);

    printf("%c\t%.6f\t%.6f\t%.6f\t%.6f\n",
           eixo, min, max, media, desvio);
}


void calcular_estatisticas(const t_point_cloud *cloud)
{
    if (cloud == NULL || cloud->npoints == 0)
        return;

    printf("Numero de pontos: %d\n", cloud->npoints);

    printf("Eixo\tMinimo\t\tMaximo\t\tMedia\t\tDesvio-padrao\n");

    estatisticas_eixo(cloud->x, cloud->npoints, 'X');
    estatisticas_eixo(cloud->y, cloud->npoints, 'Y');
    estatisticas_eixo(cloud->z, cloud->npoints, 'Z');
}


void libertar_memoria(t_point_cloud *cloud)
{
    if (cloud == NULL)
        return;

    free(cloud->x);
    free(cloud->y);
    free(cloud->z);

    free(cloud);
}