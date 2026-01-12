#ifndef KALMAN_UTILS_H
#define KALMAN_UTILS_H

#include <stdint.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// algebra lineal 

// C = A * B
void mat_mul(const float *A, const float *B, int rowsA, int colsA, int colsB, float *C);

// C = A + B
void mat_add(const float *A, const float *B, int len, float *C);

// C = A - B
void mat_sub(const float *A, const float *B, int len, float *C);

// B = A'
void mat_trans(const float *A, int rows, int cols, float *B);

// B = A * factor
void mat_scale(const float *A, float factor, int len, float *B);

// inversa 2x2 optimizada (para Kalman)
int mat_inv_2x2(const float *A, float *A_inv);

// Inversa General (Gauss-Jordan) - NECESARIA para inicializar MPC (H_inv)
// Retorna 1 si éxito, 0 si singular.
// A: n x n (se destruye/modifica en el proceso si no se copia, aquí asumimos input const y usamos buffer interno si es pequeño, 
// pero para generalidad en embedded, pasamos copia).
// para simplificar: A es input, B es output. n es dimensión.
int mat_inv_general(const float *A, int n, float *B);

// debug
void mat_print(const char* name, const float *A, int rows, int cols);

#endif // KALMAN_UTILS_H