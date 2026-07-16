#include "nn_inference.h"
#include "nn_weights.h"

static void dense_relu(float *out, const float *in, const float *w, const float *b,
                       uint32 in_dim, uint32 out_dim) {
    for (uint32 i = 0; i < out_dim; ++i) {
        float s = b[i];
        for (uint32 j = 0; j < in_dim; ++j) {
            s += w[i * in_dim + j] * in[j];
        }
        out[i] = (s > 0.0f) ? s : 0.0f;
    }
}

static void dense_linear(float *out, const float *in, const float *w, const float *b,
                          uint32 in_dim, uint32 out_dim) {
    for (uint32 i = 0; i < out_dim; ++i) {
        float s = b[i];
        for (uint32 j = 0; j < in_dim; ++j) {
            s += w[i * in_dim + j] * in[j];
        }
        out[i] = s;
    }
}

void car_nn_forward(float out[2], const float raw_8d[8]) {
    float h1[NN_H1_DIM];
    float h2[NN_H2_DIM];

    dense_relu(h1, raw_8d, fc1_weight, fc1_bias, NN_IN_DIM, NN_H1_DIM);
    dense_relu(h2, h1, fc2_weight, fc2_bias, NN_H1_DIM, NN_H2_DIM);
    dense_linear(out, h2, fc3_weight, fc3_bias, NN_H2_DIM, NN_OUT_DIM);

    if (out[0] >  NN_A_MAX) out[0] =  NN_A_MAX;
    if (out[0] < -NN_A_MAX) out[0] = -NN_A_MAX;
    if (out[1] >  NN_O_MAX) out[1] =  NN_O_MAX;
    if (out[1] < -NN_O_MAX) out[1] = -NN_O_MAX;
}
