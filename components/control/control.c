#include "control.h"
#include "store.h"

static const char *TAG = "mixer";

static const int M[4][3] = {
    {-1, -1, 1},
    {-1, 1, -1},
    {1, -1, -1},
    {1, 1, 1}};

static const int Mt[3][4] = {
    {-1, -1, 1, 1},
    {-1, 1, -1, 1},
    {1, -1, -1, 1}};

void matrix_x_vector(const size_t n1,
                     const size_t n2,
                     const float vector[],
                     const int matrix[n1][n2],
                     float *result_vector)
{
    size_t i, j;
    for (i = 0; i < n2; i++)
    {
        for (j = 0; j < n1; j++)
        {
            result_vector[j] += matrix[j][i] * vector[i];
        }
    }
}

void array_minmax(const float arr[4], float *min, float *max)
{
    *min = 100;
    *max = -100;
    for (size_t i = 0; i < 4; ++i)
    {
        if (arr[i] < *min)
        {
            *min = arr[i];
        }
        if (arr[i] > *max)
        {
            *max = arr[i];
        }
    }
}

void arr_div(float arr[4], const float div)
{
    for (size_t i = 0; i < 4; ++i)
    {
        arr[i] /= div;
    }
}

void arr_add(float arr[4], const float add)
{
    for (size_t i = 0; i < 4; ++i)
    {
        arr[i] += add;
    }
}

void arr_clamp_min(float arr[4], const float min)
{
    for (size_t i = 0; i < 4; ++i)
    {
        arr[i] = arr[i] < min ? min : arr[i];
    }
}

void arr_clamp_max(float arr[4], const float max)
{
    for (size_t i = 0; i < 4; ++i)
    {
        arr[i] = arr[i] > max ? max : arr[i];
    }
}

void run_mixer()
{
    // prep
    ESP_LOGI(TAG, "Entering mixer");
    state *app_state = getState();
    float d[4] = {0};
    float c[3];
    for (size_t i = 0; i < 3; ++i)
    {
        c[i] = app_state->runtime.axis[i].com;
    }

    // input
    matrix_x_vector(4, 3, c, M, d);

    // norm
    float d_min = 0;
    float d_max = 0;
    array_minmax(d, &d_min, &d_max);

    if (d_max - d_min > app_state->config.mixer_max)
    {
        arr_div(d, (d_max - d_min) / app_state->config.mixer_max);
    }

    // thr desat
    array_minmax(d, &d_min, &d_max);
    float thr_min = -d_min;
    float thr_max = app_state->config.mixer_max - d_max;
    app_state->runtime.thr_app = app_state->config.thr_com;
    if (app_state->config.thr_com < thr_min)
    {
        app_state->runtime.thr_app = thr_min;
    }
    else if (app_state->config.thr_com > thr_max)
    {
        app_state->runtime.thr_app = thr_max;
    }
    arr_add(d, app_state->runtime.thr_app);

    // clamp
    arr_clamp_min(d, 0);
    arr_clamp_max(d, app_state->config.mixer_max);

    for (size_t i = 0; i < 4; ++i)
    {
        app_state->runtime.motor_dc[i] = d[i];
    }
    

    // sat flags
    arr_div(d, 4);
    float c_app[3] = {0};
    matrix_x_vector(3, 4, d, Mt, c_app);
    for (size_t i = 0; i < 3; ++i)
    {
        float delta = c[i] - c_app[i];
        app_state->runtime.axis[i].sat = delta > app_state->config.com_eps    ? 1
                                         : delta < -app_state->config.com_eps ? -1
                                                                              : 0;
    }
}
