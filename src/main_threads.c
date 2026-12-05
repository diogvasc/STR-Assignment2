/* STR - TP2 - Parte II (Task 5)
 * Tres threads ligadas em fila (pipeline), uma por funcao da Parte I:
 *   Thread 1: ler_ficheiro + calcular_estatisticas
 *   Thread 2: preprocessar + classificar_pontos
 *   Thread 3: extrair_area_transitavel + escolher_caminho
 * Sincronizacao: semaforos POSIX (problema produtor-consumidor).
 * Ativacao da thread 1: 10 Hz (100 ms), com relogio absoluto.
 */
#define _POSIX_C_SOURCE 200809L
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "point_cloud.h"

#define N_FRAMES    30      /* quantas nuvens processar no total */
#define PERIODO_MS  100L    /* 10 Hz */
#define DEADLINE_MS 95.0

static const char *ficheiros[] = {
    "data/point_cloud1.txt",
    "data/point_cloud2.txt",
    "data/point_cloud3.txt"
};

/* O que uma thread entrega a seguinte. cloud == NULL significa "acabou". */
typedef struct {
    t_point_cloud *cloud;
    t_classe *classes;   /* so usado entre a thread 2 e a 3 */
    int frame;
    double t0;           /* instante em que a thread 1 comecou este frame */
} t_slot;

/* Duas "caixas" partilhadas: 1->2 e 2->3 */
static t_slot slot12, slot23;

/* cheio = ha dados para ler; vazio = a caixa esta livre para escrever */
static sem_t cheio12, vazio12, cheio23, vazio23;

static double agora_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

static void somar_ms(struct timespec *t, long ms)
{
    t->tv_nsec += ms * 1000000L;
    while (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec += 1;
    }
}

/* ---------------- Thread 1 ---------------- */
static void *thread1(void *arg)
{
    (void)arg;
    struct timespec proximo;
    clock_gettime(CLOCK_MONOTONIC, &proximo);
    double anterior = -1.0;

    for (int f = 0; f < N_FRAMES; ++f) {
        /* espera ate ao proximo multiplo de 100 ms (nao acumula atrasos) */
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &proximo, NULL);
        double t0 = agora_ms();
        if (anterior >= 0.0)
            printf("[T1] frame %d: tempo desde a corrida anterior = %.3f ms\n",
                   f, t0 - anterior);
        anterior = t0;

        t_point_cloud *cloud = ler_ficheiro(ficheiros[f % 3]);
        if (!cloud) {
            fprintf(stderr, "[T1] erro a ler %s\n", ficheiros[f % 3]);
            break;
        }
        calcular_estatisticas(cloud);
        printf("[T1] frame %d: leitura+estatisticas = %.3f ms\n", f, agora_ms() - t0);
        fflush(stdout);

        sem_wait(&vazio12);                 /* espera a caixa estar livre */
        slot12 = (t_slot){cloud, NULL, f, t0};
        sem_post(&cheio12);                 /* avisa a thread 2 */

        somar_ms(&proximo, PERIODO_MS);
    }

    /* mensagem final: avisa que nao ha mais frames */
    sem_wait(&vazio12);
    slot12 = (t_slot){NULL, NULL, -1, 0.0};
    sem_post(&cheio12);
    return NULL;
}

/* ---------------- Thread 2 ---------------- */
static void *thread2(void *arg)
{
    (void)arg;
    for (;;) {
        sem_wait(&cheio12);                 /* espera dados da thread 1 */
        t_slot s = slot12;                  /* leva a nuvem (agora e nossa) */
        sem_post(&vazio12);                 /* a caixa 1->2 ja esta livre */

        if (!s.cloud) {                     /* fim: passa o aviso e sai */
            sem_wait(&vazio23);
            slot23 = (t_slot){NULL, NULL, -1, 0.0};
            sem_post(&cheio23);
            break;
        }

        double ini = agora_ms();
        preprocessar(s.cloud);
        t_classe *classes = classificar_pontos(s.cloud);
        if (!classes) {
            fprintf(stderr, "[T2] frame %d: erro a classificar, frame descartado\n", s.frame);
            libertar_memoria(s.cloud);
            continue;
        }
        printf("[T2] frame %d: pre-processamento+classificacao = %.3f ms\n",
               s.frame, agora_ms() - ini);
        fflush(stdout);

        sem_wait(&vazio23);
        slot23 = (t_slot){s.cloud, classes, s.frame, s.t0};
        sem_post(&cheio23);
    }
    return NULL;
}

/* ---------------- Thread 3 ---------------- */
static void *thread3(void *arg)
{
    (void)arg;
    int total = 0, dentro = 0;

    for (;;) {
        sem_wait(&cheio23);
        t_slot s = slot23;
        sem_post(&vazio23);

        if (!s.cloud) break;

        double ini = agora_ms();
        t_point_cloud *area = extrair_area_transitavel(s.cloud, s.classes);
        t_caminho caminho = escolher_caminho(s.cloud, s.classes);
        double fim = agora_ms();

        if (!area) {
            fprintf(stderr, "[T3] frame %d: erro a extrair a area, frame descartado\n", s.frame);
        } else {
            double latencia = fim - s.t0;   /* do inicio da T1 ate ao fim da T3 */
            ++total;
            if (latencia < DEADLINE_MS) ++dentro;
            printf("[T3] frame %d: area=%d pontos, caminho valido=%d, T3=%.3f ms, "
                   "total do frame=%.3f ms (%s)\n",
                   s.frame, area->npoints, caminho.valido, fim - ini, latencia,
                   latencia < DEADLINE_MS ? "OK" : "FALHOU");
            fflush(stdout);
            libertar_memoria(area);
        }
        free(s.classes);
        libertar_memoria(s.cloud);
    }
    printf("\n[T3] %d/%d frames dentro de %.0f ms.\n", dentro, total, DEADLINE_MS);
    return NULL;
}

/* ---------------- main ---------------- */
int main(void)
{
    sem_init(&cheio12, 0, 0);  sem_init(&vazio12, 0, 1);
    sem_init(&cheio23, 0, 0);  sem_init(&vazio23, 0, 1);

    pthread_t t1, t2, t3;
    pthread_create(&t1, NULL, thread1, NULL);
    pthread_create(&t2, NULL, thread2, NULL);
    pthread_create(&t3, NULL, thread3, NULL);

    pthread_join(t1, NULL);
    pthread_join(t2, NULL);
    pthread_join(t3, NULL);

    sem_destroy(&cheio12);  sem_destroy(&vazio12);
    sem_destroy(&cheio23);  sem_destroy(&vazio23);
    return EXIT_SUCCESS;
}
