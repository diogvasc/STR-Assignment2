#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "point_cloud.h"

#define PI 3.141592653589793
#define MEIA_LARGURA 1.20
#define FRENTE_CARRO 2.0
#define MARGEM_FRONTAL 0.30

#define ANGULO_MAX 30
#define PASSO_ANGULO 5

#define DISTANCIA_MAX 15.0
#define TAM_INTERVALO 2.0
#define NUM_INTERVALOS 8

#define DISTANCIA_MIN 2.0


#define N_FAIXAS 100
#define LADO 10.0
#define PASSO_FAIXA 0.2

static int faixa_lateral(double y)
{
    int j=(int)floor((y+LADO)/PASSO_FAIXA);
    if (j==N_FAIXAS && y<=LADO) j=N_FAIXAS-1;
    return j;
}

static void limites_faixas(const t_point_cloud *cloud, const t_classe *classes, double limite[N_FAIXAS])
{
    for (int j=0; j<N_FAIXAS; ++j) limite[j]=30.0;
    for (int i=0; i<cloud->npoints; ++i) {
        int j=faixa_lateral(cloud->y[i]);
        if (j<0 || j>=N_FAIXAS || classes[i]==CHAO) continue;
        double corte=cloud->x[i]-MARGEM_FRONTAL;
        if (corte<limite[j]) limite[j]=corte;
    }
}

static int solo_acessivel(const t_point_cloud *cloud, const t_classe *classes, const double limite[N_FAIXAS], int i)
{
    int j=faixa_lateral(cloud->y[i]);
    return j>=0 && j<N_FAIXAS && classes[i]==CHAO && cloud->x[i]<limite[j];
}

static double avaliar_caminho(
    const t_point_cloud *cloud,
    const t_classe *classes,
    double angulo, const double limites[N_FAIXAS])
{
    double rad = angulo * PI / 180.0;

    double c = cos(rad);
    double s = sin(rad);

    double limite = DISTANCIA_MAX;

    int chao[NUM_INTERVALOS][3] = {{0}};
    double ultimo[NUM_INTERVALOS][3] = {{0}};

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double y = cloud->y[i];

        double d = x * c + y * s;
        double l = -x * s + y * c;

        if (d < 0 || fabs(l) > MEIA_LARGURA)
            continue;

        if (classes[i] != CHAO) {

            double distancia =
                d - FRENTE_CARRO - MARGEM_FRONTAL;

            if (distancia < limite)
                limite = distancia;

        } else if (solo_acessivel(cloud, classes, limites, i)) {

            double avancar = d - FRENTE_CARRO;

            if (avancar >= 0 &&
                avancar < DISTANCIA_MAX) {

                int intervalo =
                    (int)(avancar / TAM_INTERVALO);

                if (intervalo < NUM_INTERVALOS) {
                    int banda = (int)((l + MEIA_LARGURA) / (2 * MEIA_LARGURA / 3));
                    if (banda > 2) banda = 2;
                    chao[intervalo][banda]++;
                    if (avancar > ultimo[intervalo][banda])
                        ultimo[intervalo][banda] = avancar;
                }
            }
        }
    }

    double distancia_chao = 0.0;

    for (int j = 0; j < NUM_INTERVALOS; j++) {

        if (chao[j][0] < 2 || chao[j][1] < 2 || chao[j][2] < 2)
            break;

        distancia_chao = fmin(ultimo[j][0], fmin(ultimo[j][1], ultimo[j][2]));
    }

    if (distancia_chao < limite)
        limite = distancia_chao;

    if (limite < 0)
        limite = 0;

    return limite;
}


t_caminho escolher_caminho(
    const t_point_cloud *cloud,
    const t_classe *classes)
{
    t_caminho melhor = {0};

    double melhor_pontuacao = -1.0;

    if (cloud == NULL || classes == NULL)
        return melhor;

    double limites[N_FAIXAS];
    limites_faixas(cloud, classes, limites);
    printf("\n--- Avaliacao dos caminhos ---\n");

    printf("Angulo\tDistancia\tPontuacao\n");

    for (int ang = -ANGULO_MAX;
         ang <= ANGULO_MAX;
         ang += PASSO_ANGULO) {

        double distancia =
            avaliar_caminho(cloud, classes, ang, limites);

        double pontuacao =
            distancia - 0.02 * fabs((double)ang);

        printf("%+d\t%.3f m\t\t%.3f\n",
               ang, distancia, pontuacao);

        if (distancia < DISTANCIA_MIN)
            continue;

        if (pontuacao > melhor_pontuacao) {

            melhor_pontuacao = pontuacao;

            melhor.angulo = ang;
            melhor.distancia = distancia;
            melhor.valido = 1;
        }
    }

    printf("\n--- Caminho escolhido ---\n");

    if (!melhor.valido) {

        printf("Nenhum caminho valido encontrado.\n");
        printf("Decisao: PARAR\n");

        return melhor;
    }

    double rad = melhor.angulo * PI / 180.0;

    melhor.x_final =
        melhor.distancia * cos(rad);

    melhor.y_final =
        melhor.distancia * sin(rad);

    printf("Angulo: %.2f graus\n", melhor.angulo);

    printf("Distancia: %.3f m\n", melhor.distancia);

    printf("Posicao final: (%.3f, %.3f)\n",
           melhor.x_final, melhor.y_final);

    return melhor;
}

// Task 3: cloud of reachable ground points, using 0.20 m longitudinal strips.
t_point_cloud *extrair_area_transitavel(const t_point_cloud *cloud, const t_classe *classes)
{
    if (!cloud || !classes) return NULL;
    double limite[N_FAIXAS];
    limites_faixas(cloud, classes, limite);
    int n=0;
    for (int i=0; i<cloud->npoints; ++i) {
        if (solo_acessivel(cloud, classes, limite, i)) ++n;
    }
    t_point_cloud *area=calloc(1,sizeof *area);
    if (!area) return NULL;
    area->npoints=n;
    if (!n) return area;
    area->x=malloc((size_t)n*sizeof *area->x);
    area->y=malloc((size_t)n*sizeof *area->y);
    area->z=malloc((size_t)n*sizeof *area->z);
    if (!area->x || !area->y || !area->z) { libertar_memoria(area); return NULL; }
    int k=0;
    for (int i=0; i<cloud->npoints; ++i) {
        if (solo_acessivel(cloud, classes, limite, i)) {
            area->x[k]=cloud->x[i]; area->y[k]=cloud->y[i]; area->z[k++]=cloud->z[i];
        }
    }
    return area;
}
