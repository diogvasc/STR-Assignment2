#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include "point_cloud.h"

#define X_MAX 30.0
#define Y_MAX 10.0

#define CARRO_COMPRIMENTO 4.0
#define CARRO_LARGURA 2.0

#define TOLERANCIA_Z 0.15
#define INCLINACAO_MAX 0.25
#define NUM_FAIXAS 30
#define MIN_PONTOS 5


#define PASSO_VIZ 0.5
#define NX_VIZ 60
#define NY_VIZ 41
#define Z_OUTLIER 1.5

static void remover(t_point_cloud *cloud, int i)
{
    int ultimo = --cloud->npoints;
    cloud->x[i] = cloud->x[ultimo];
    cloud->y[i] = cloud->y[ultimo];
    cloud->z[i] = cloud->z[ultimo];
}

static int dentro(const t_caixa *b, double x, double y, double z)
{
    return b->ativo && x >= b->xmin && x <= b->xmax &&
           y >= b->ymin && y <= b->ymax && z >= b->zmin && z <= b->zmax;
}

static int filtrar_outliers(t_point_cloud *cloud)
{
    int n = cloud->npoints;
    if (!n) return 0;
    int cabeca[NX_VIZ][NY_VIZ];
    int *prox = malloc((size_t)n * sizeof *prox);
    unsigned char *apagar = calloc((size_t)n, 1);
    if (!prox || !apagar) {
        free(prox); free(apagar);
        fprintf(stderr, "Sem memoria para filtro de outliers; pontos mantidos.\n");
        return -1;
    }
    for (int a=0; a<NX_VIZ; ++a)
        for (int b=0; b<NY_VIZ; ++b) cabeca[a][b]=-1;
    for (int i=0; i<n; ++i) {
        int a=(int)(cloud->x[i]/PASSO_VIZ);
        int b=(int)((cloud->y[i]+Y_MAX)/PASSO_VIZ);
        prox[i]=cabeca[a][b]; cabeca[a][b]=i;
    }
    for (int i=0; i<n; ++i) {
        if (cloud->z[i] <= Z_OUTLIER) continue;
        int a=(int)(cloud->x[i]/PASSO_VIZ);
        int b=(int)((cloud->y[i]+Y_MAX)/PASSO_VIZ);
        int vizinho=0;
        for (int u=a-1; u<=a+1 && !vizinho; ++u) {
            if (u<0 || u>=NX_VIZ) continue;
            for (int v=b-1; v<=b+1 && !vizinho; ++v) {
                if (v<0 || v>=NY_VIZ) continue;
                for (int j=cabeca[u][v]; j!=-1; j=prox[j]) {
                    if (j==i) continue;
                    double dx=cloud->x[i]-cloud->x[j];
                    double dy=cloud->y[i]-cloud->y[j];
                    double dz=cloud->z[i]-cloud->z[j];
                    if (dx*dx+dy*dy+dz*dz <= PASSO_VIZ*PASSO_VIZ) {
                        vizinho=1; break;
                    }
                }
            }
        }
        apagar[i]=!vizinho;
    }
    int removidos=0;
    for (int i=n-1; i>=0; --i)
        if (apagar[i]) { remover(cloud,i); ++removidos; }
    free(prox); free(apagar);
    return removidos;
}

void preprocessar_com_caixas(t_point_cloud *cloud, const t_caixa caixas[2])
{
    if (!cloud) return;
    int original=cloud->npoints, invalidos=0, atras=0, fora=0;
    int corpo=0, grupos[2]={0,0};
    for (int i=0; i<cloud->npoints;) {
        double x=cloud->x[i], y=cloud->y[i], z=cloud->z[i];
        if (!isfinite(x)||!isfinite(y)||!isfinite(z)) ++invalidos;
        else if (caixas && dentro(&caixas[0],x,y,z)) ++grupos[0];
        else if (caixas && dentro(&caixas[1],x,y,z)) ++grupos[1];
        else if (x<0) ++atras;
        else if (x>=X_MAX || fabs(y)>Y_MAX) ++fora;
        else if (x<=CARRO_COMPRIMENTO/2 && fabs(y)<=CARRO_LARGURA/2) ++corpo;
        else { ++i; continue; }
        remover(cloud,i);
    }
    int outliers=filtrar_outliers(cloud);
    printf("\n--- Pre-processamento ---\n");
    printf("Pontos originais: %d\nInvalidos: %d\nAtras: %d\nFora da regiao: %d\n",original,invalidos,atras,fora);
    printf("Zona do carro: %d\nGrupo 1: %d\nGrupo 2: %d\nOutliers elevados isolados: %d\n",corpo,grupos[0],grupos[1],outliers);
    printf("Pontos removidos: %d\nPontos restantes: %d\n",original-cloud->npoints,cloud->npoints);
}

void preprocessar(t_point_cloud *cloud)
{
    const t_caixa caixas[2] = {
        {-.65, -.15,  .28,  .82, -.24, .25, 1},
        {-.86, -.19, -.78, -.25, -.25, .33, 1}
    };
    preprocessar_com_caixas(cloud, caixas);
}


t_classe *classificar_pontos(const t_point_cloud *cloud)
{
    if (cloud == NULL || cloud->npoints == 0)
        return NULL;

    double minimo[NUM_FAIXAS];
    double referencia[NUM_FAIXAS];

    int contagem[NUM_FAIXAS] = {0};
    int validas[NUM_FAIXAS] = {0};

    int primeira = -1;
    int ultima = -1;

    for (int j = 0; j < NUM_FAIXAS; j++) {
        minimo[j] = DBL_MAX;
        referencia[j] = 0.0;
    }

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double y = cloud->y[i];
        double z = cloud->z[i];

        int faixa = (int)x;

        if (faixa < 0 || faixa >= NUM_FAIXAS)
            continue;

        if (fabs(y) > 1.5)
            continue;

        contagem[faixa]++;

        if (z < minimo[faixa])
            minimo[faixa] = z;
    }

    for (int j = 0; j < NUM_FAIXAS; j++) {

        if (contagem[j] < MIN_PONTOS)
            continue;

        double z = minimo[j];

        if (ultima == -1) {

            if (j > 4 || z < -1.2 || z > -0.55)
                continue;

            primeira = j;

        } else {

            double distancia = j - ultima;

            double diferenca =
                fabs(z - referencia[ultima]);

            if (distancia > 4 ||
                diferenca >
                INCLINACAO_MAX * distancia + 0.08)
                continue;
        }

        referencia[j] = z;
        validas[j] = 1;
        ultima = j;
    }

    t_classe *classes =
        malloc(cloud->npoints * sizeof(t_classe));

    if (classes == NULL)
        return NULL;

    int n_chao = 0;
    int n_obstaculos = 0;
    int n_desconhecidos = 0;

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double z = cloud->z[i];

        if (primeira == -1 ||
            x < primeira - 0.5 ||
            x > ultima + 1.5) {

            classes[i] = DESCONHECIDO;
            n_desconhecidos++;
            continue;
        }

        int esquerda = -1;
        int direita = -1;

        for (int j = primeira; j <= ultima; j++) {

            if (!validas[j])
                continue;

            if (j + 0.5 <= x)
                esquerda = j;

            if (j + 0.5 >= x) {
                direita = j;
                break;
            }
        }

        double z_chao;

        if (esquerda == -1) {

            z_chao = referencia[direita];

        } else if (direita == -1) {

            z_chao = referencia[esquerda];

        } else if (esquerda == direita) {

            z_chao = referencia[esquerda];

        } else {

            double t =
                (x - (esquerda + 0.5)) /
                (direita - esquerda);

            z_chao = referencia[esquerda] +
                t * (referencia[direita] -
                     referencia[esquerda]);
        }

        double diferenca = z - z_chao;

        if (fabs(diferenca) <= TOLERANCIA_Z) {

            classes[i] = CHAO;
            n_chao++;

        } else {

            classes[i] = OBSTACULO;
            n_obstaculos++;
        }
    }

    printf("\n--- Classificacao ---\n");

    printf("Pontos do chao: %d\n", n_chao);

    printf("Pontos de obstaculos: %d\n",
           n_obstaculos);

    printf("Pontos desconhecidos: %d\n",
           n_desconhecidos);

    return classes;
}