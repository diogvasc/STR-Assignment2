#ifndef POINT_CLOUD_H
#define POINT_CLOUD_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double *x;
    double *y;
    double *z;
    int npoints;
} t_point_cloud;

typedef enum {
    CHAO = 0,
    OBSTACULO = 1,
    DESCONHECIDO = 2
} t_classe;

typedef struct {
    double angulo;
    double distancia;
    double x_final;
    double y_final;
    int valido;
} t_caminho;

// Module 1: reading + statistics (Task 1)
t_point_cloud *ler_ficheiro(const char *filename);

void calcular_estatisticas(const t_point_cloud *cloud);

void libertar_memoria(t_point_cloud *cloud);

typedef struct {
    double xmin, xmax, ymin, ymax, zmin, zmax;
    int ativo;
} t_caixa;

// Module 2: pre-processing + classification (Task 2)
void preprocessar_com_caixas(t_point_cloud *cloud, const t_caixa caixas[2]);
void preprocessar(t_point_cloud *cloud);

t_classe *classificar_pontos(const t_point_cloud *cloud);

// Module 3: drivable area + path selection (Task 3)
t_point_cloud *extrair_area_transitavel(const t_point_cloud *cloud, const t_classe *classes);
t_caminho escolher_caminho(
    const t_point_cloud *cloud,
    const t_classe *classes
);

#ifdef __cplusplus
}
#endif

#endif
