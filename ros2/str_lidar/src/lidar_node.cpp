/* STR - TP2 - Part III (Task 6)
 * Same pipeline as Part II (src/main_threads.c), now fed by ROS 2:
 *   Thread 1 (/velodyne_points subscription callback):
 *       converts sensor_msgs/PointCloud2 -> t_point_cloud + calcular_estatisticas
 *   Thread 2 (pthread): preprocessar + classificar_pontos
 *   Thread 3 (pthread): extrair_area_transitavel + escolher_caminho,
 *       publishes the drivable area as PointCloud2 on topic "output_results"
 * Synchronisation: POSIX semaphores (producer-consumer), as in Part II.
 * Activation: thread 1 runs for every received cloud (~10 Hz in the bag).
 */
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <pthread.h>
#include <semaphore.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "point_cloud.h"

#define DEADLINE_MS 95.0

using sensor_msgs::msg::PointCloud2;

/* What one thread hands to the next. cloud == nullptr means "finished". */
struct t_slot {
    t_point_cloud *cloud = nullptr;
    t_classe *classes = nullptr;   /* only used between threads 2 and 3 */
    long frame = -1;
    double t0 = 0.0;               /* time when thread 1 started this frame */
    std_msgs::msg::Header header;  /* frame_id + stamp of the input cloud */
};

static t_slot slot12, slot23;
/* cheio (full) = data ready to read; vazio (empty) = slot free to write */
static sem_t cheio12, vazio12, cheio23, vazio23;
static rclcpp::Publisher<PointCloud2>::SharedPtr publicador;

static double agora_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

/* ROS SIGINT handling may interrupt sem_wait (EINTR): retry. */
static void esperar(sem_t *s)
{
    while (sem_wait(s) == -1 && errno == EINTR) {}
}

/* PointCloud2 -> t_point_cloud (same allocation as ler_ficheiro, so
 * libertar_memoria works unchanged). Reads x,y,z through field iterators: the
 * Velodyne cloud also carries intensity/ring, so it is not packed xyz.
 * Skips non-finite points. Returns nullptr if empty/error. */
static t_point_cloud *converter(const PointCloud2 &msg)
{
    size_t n = (size_t)msg.width * msg.height;
    if (n == 0) return nullptr;
    /* throws std::runtime_error if a field is missing: create before allocating */
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");

    t_point_cloud *c = (t_point_cloud *)malloc(sizeof *c);
    if (!c) return nullptr;
    c->npoints = 0;
    c->x = (double *)malloc(n * sizeof(double));
    c->y = (double *)malloc(n * sizeof(double));
    c->z = (double *)malloc(n * sizeof(double));
    if (!c->x || !c->y || !c->z) { libertar_memoria(c); return nullptr; }

    int k = 0;
    for (size_t i = 0; i < n; ++i, ++ix, ++iy, ++iz) {
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
        c->x[k] = *ix; c->y[k] = *iy; c->z[k] = *iz;
        ++k;
    }
    c->npoints = k;
    if (k == 0) { libertar_memoria(c); return nullptr; }
    return c;
}

/* t_point_cloud -> PointCloud2 (x,y,z float32 only), with the input header. */
static PointCloud2 para_mensagem(const t_point_cloud *area, const std_msgs::msg::Header &h)
{
    PointCloud2 out;
    out.header = h;
    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(area->npoints);
    out.is_dense = true;
    if (area->npoints > 0) {  /* iterators over empty data are invalid */
        sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"), oz(out, "z");
        for (int i = 0; i < area->npoints; ++i, ++ox, ++oy, ++oz) {
            *ox = (float)area->x[i]; *oy = (float)area->y[i]; *oz = (float)area->z[i];
        }
    }
    return out;
}

/* ---------------- Thread 1 (ROS executor callback) ---------------- */
static long frames_recebidos = 0, frames_descartados = 0;

static void thread1(const PointCloud2::ConstSharedPtr &msg)
{
    static double anterior = -1.0;
    double t0 = agora_ms();
    long f = frames_recebidos++;
    if (anterior >= 0.0)
        printf("[T1] frame %ld: tempo desde a ativacao anterior = %.3f ms\n", f, t0 - anterior);
    anterior = t0;

    t_point_cloud *cloud = nullptr;
    try {
        cloud = converter(*msg);
    } catch (const std::exception &e) {
        fprintf(stderr, "[T1] frame %ld: mensagem invalida (%s)\n", f, e.what());
        return;
    }
    if (!cloud) {
        fprintf(stderr, "[T1] frame %ld: nuvem vazia ou sem memoria, ignorada\n", f);
        return;
    }
    calcular_estatisticas(cloud);
    printf("[T1] frame %ld: conversao+estatisticas = %.3f ms\n", f, agora_ms() - t0);
    fflush(stdout);

    /* Never block the executor: if thread 2 has not taken the previous frame
     * yet, this frame is dropped (and counted for the report). */
    if (sem_trywait(&vazio12) != 0) {
        ++frames_descartados;
        printf("[T1] frame %ld descartado: pipeline ocupado\n", f);
        libertar_memoria(cloud);
        return;
    }
    slot12.cloud = cloud;
    slot12.classes = nullptr;
    slot12.frame = f;
    slot12.t0 = t0;
    slot12.header = msg->header;
    sem_post(&cheio12);
}

/* ---------------- Thread 2 ---------------- */
static void *thread2(void *)
{
    for (;;) {
        esperar(&cheio12);                  /* wait for data from thread 1 */
        t_slot s = slot12;                  /* take the cloud (we own it now) */
        sem_post(&vazio12);                 /* slot 1->2 is free again */

        if (!s.cloud) {                     /* end: forward the message and exit */
            esperar(&vazio23);
            slot23 = t_slot{};
            sem_post(&cheio23);
            break;
        }

        double ini = agora_ms();
        preprocessar(s.cloud);
        s.classes = classificar_pontos(s.cloud);  /* NULL if the cloud became empty */
        if (!s.classes) {
            fprintf(stderr, "[T2] frame %ld: nuvem vazia apos filtros ou sem memoria, descartado\n", s.frame);
            libertar_memoria(s.cloud);
            continue;
        }
        printf("[T2] frame %ld: pre-processamento+classificacao = %.3f ms\n",
               s.frame, agora_ms() - ini);
        fflush(stdout);

        esperar(&vazio23);
        slot23 = s;
        sem_post(&cheio23);
    }
    return nullptr;
}

/* ---------------- Thread 3 ---------------- */
static void *thread3(void *)
{
    int total = 0, dentro = 0;
    double pior = 0.0;

    for (;;) {
        esperar(&cheio23);
        t_slot s = slot23;
        sem_post(&vazio23);

        if (!s.cloud) break;

        double ini = agora_ms();
        t_point_cloud *area = extrair_area_transitavel(s.cloud, s.classes);
        t_caminho caminho = escolher_caminho(s.cloud, s.classes);

        if (!area) {
            fprintf(stderr, "[T3] frame %ld: erro a extrair a area, frame descartado\n", s.frame);
        } else {
            try {
                if (rclcpp::ok()) publicador->publish(para_mensagem(area, s.header));
            } catch (const std::exception &e) {   /* e.g. context already shut down on Ctrl-C */
                fprintf(stderr, "[T3] frame %ld: falha a publicar (%s)\n", s.frame, e.what());
            }
            double fim = agora_ms();
            double latencia = fim - s.t0;   /* from T1 start to T3 publish */
            ++total;
            if (latencia < DEADLINE_MS) ++dentro;
            if (latencia > pior) pior = latencia;
            printf("[T3] frame %ld: area=%d pontos, caminho valido=%d (%.0f graus, %.2f m), "
                   "T3=%.3f ms, total do frame=%.3f ms (%s)\n",
                   s.frame, area->npoints, caminho.valido, caminho.angulo, caminho.distancia,
                   fim - ini, latencia, latencia < DEADLINE_MS ? "OK" : "FALHOU");
            fflush(stdout);
            libertar_memoria(area);
        }
        free(s.classes);
        libertar_memoria(s.cloud);
    }
    printf("\n[T3] %d/%d frames dentro de %.0f ms (pior: %.3f ms).\n",
           dentro, total, DEADLINE_MS, pior);
    return nullptr;
}

/* ---------------- main ---------------- */
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("str_lidar");

    sem_init(&cheio12, 0, 0);  sem_init(&vazio12, 0, 1);
    sem_init(&cheio23, 0, 0);  sem_init(&vazio23, 0, 1);

    /* Reliable output (default QoS): works with RViz2 and ros2 bag record. */
    publicador = node->create_publisher<PointCloud2>("output_results", 10);

    pthread_t t2, t3;
    if (pthread_create(&t2, nullptr, thread2, nullptr) != 0 ||
        pthread_create(&t3, nullptr, thread3, nullptr) != 0) {
        fprintf(stderr, "erro a criar threads\n");
        return EXIT_FAILURE;
    }

    /* Sensor input: best-effort, matches both reliable and best-effort publishers. */
    auto sub = node->create_subscription<PointCloud2>(
        "/velodyne_points", rclcpp::SensorDataQoS(),
        [](const PointCloud2::ConstSharedPtr msg) { thread1(msg); });

    printf("str_lidar: a espera de /velodyne_points (Ctrl-C para terminar)\n");
    fflush(stdout);
    rclcpp::spin(node);   /* thread 1 runs here until Ctrl-C */

    /* End: final message so threads 2/3 terminate */
    esperar(&vazio12);
    slot12 = t_slot{};
    sem_post(&cheio12);
    pthread_join(t2, nullptr);
    pthread_join(t3, nullptr);

    printf("[T1] %ld frames recebidos, %ld descartados (pipeline ocupado).\n",
           frames_recebidos, frames_descartados);

    sem_destroy(&cheio12);  sem_destroy(&vazio12);
    sem_destroy(&cheio23);  sem_destroy(&vazio23);
    publicador.reset();
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
