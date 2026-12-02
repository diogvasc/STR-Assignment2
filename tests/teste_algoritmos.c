#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "point_cloud.h"

static void testar_filtros(void)
{
    double x[] = {-.35, -.41, -2.5, 15, 3, 5, 5.1};
    double y[] = { .50, -.48,   0,  8, 0, 2, 2};
    double z[] = {   0,    0,   0,  4,-.83,2,2.1};
    t_point_cloud c = {x,y,z,7};
    preprocessar(&c);
    assert(c.npoints == 3);
    int baixo=0, elevado=0;
    for (int i=0;i<c.npoints;++i) {
        assert(c.x[i] >= 0 && c.x[i] < 15);
        if (c.z[i] < 0) ++baixo;
        else ++elevado;
    }
    assert(baixo==1 && elevado==2);
}

static void testar_classificacao(void)
{
    double x[17], y[17], z[17];
    int n=0;
    for (int j=2;j<=4;++j) {
        for (int k=0;k<5;++k) {
            x[n]=j+0.5;
            y[n]=-.8+.4*k;
            z[n]=-.85+.10*(j-2);
            ++n;
        }
    }
    x[n]=3.5; y[n]=0; z[n]=.3; ++n;
    x[n]=12; y[n]=0; z[n]=.3; ++n;
    t_point_cloud c={x,y,z,n};
    t_classe *classes=classificar_pontos(&c);
    assert(classes);
    for (int j=0;j<15;++j) assert(classes[j]==CHAO);
    assert(classes[15]==OBSTACULO && classes[16]==DESCONHECIDO);
    free(classes);
}

static void testar_area(void)
{
    double x[] = {3,5,6,3,2,4};
    double y[] = {0.05,0.05,0.05,1.05,1.05,-1.05};
    double z[] = {-.83,0,-.83,-.83,0,-.83};
    t_classe classes[] = {CHAO, OBSTACULO, CHAO, CHAO, DESCONHECIDO, CHAO};
    t_point_cloud c = {x,y,z,6};
    t_point_cloud *a = extrair_area_transitavel(&c,classes);
    assert(a && a->npoints==2);
    assert(fabs(a->x[0]-3)<1e-9 && fabs(a->x[1]-4)<1e-9);
    libertar_memoria(a);
}

static void testar_caminho(void)
{
    double x[120], y[120], z[120];
    t_classe classes[120];
    int n=0;
    for (int j=0;j<12;++j) {
        for (int k=0;k<6;++k) {
            x[n]=2.25+.5*j;
            y[n]=-.95+.38*k;
            z[n]=-.83;
            classes[n++]=CHAO;
        }
    }
    t_point_cloud c={x,y,z,n};
    t_caminho caminho=escolher_caminho(&c,classes);
    assert(caminho.valido && fabs(caminho.angulo)<1e-9);
    assert(caminho.distancia >= 5 && caminho.distancia <= 6);
    for (int j=0;j<=40;++j) {
        x[n]=5; y[n]=-5+.25*j; z[n]=0; classes[n++]=OBSTACULO;
    }
    c.npoints=n;
    caminho=escolher_caminho(&c,classes);
    assert(!caminho.valido || caminho.distancia <= 4);
    c.npoints=1;
    caminho=escolher_caminho(&c,classes);
    assert(!caminho.valido);
}

int main(void)
{
    testar_filtros();
    testar_classificacao();
    testar_area();
    testar_caminho();
    puts("Todos os testes sinteticos passaram.");
    return 0;
}
