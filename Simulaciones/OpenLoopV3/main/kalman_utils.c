#include "kalman_utils.h"
#include <stdio.h>
#include <string.h>

// C = A * B
void mat_mul(const float *A, const float *B, int rowsA, int colsA, int colsB, float *C) {
    for (int i = 0; i < rowsA; i++) {
        for (int j = 0; j < colsB; j++) {
            float sum = 0.0f;
            for (int k = 0; k < colsA; k++) {
                sum += A[i * colsA + k] * B[k * colsB + j];
            }
            C[i * colsB + j] = sum;
        }
    }
}

// C = A + B
void mat_add(const float *A, const float *B, int len, float *C) {
    for (int i = 0; i < len; i++) {
        C[i] = A[i] + B[i];
    }
}

// C = A - B
void mat_sub(const float *A, const float *B, int len, float *C) {
    for (int i = 0; i < len; i++) {
        C[i] = A[i] - B[i];
    }
}

// B = A'
void mat_trans(const float *A, int rows, int cols, float *B) {
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            B[j * rows + i] = A[i * cols + j];
        }
    }
}

// B = A * k
void mat_scale(const float *A, float factor, int len, float *B) {
    for (int i = 0; i < len; i++) {
        B[i] = A[i] * factor;
    }
}

// inversa 2x2
int mat_inv_2x2(const float *A, float *A_inv) {
    float det = A[0] * A[3] - A[1] * A[2];
    if (det > -1e-9 && det < 1e-9) return 0;
    float invDet = 1.0f / det;
    A_inv[0] =  A[3] * invDet;
    A_inv[1] = -A[1] * invDet;
    A_inv[2] = -A[2] * invDet;
    A_inv[3] =  A[0] * invDet;
    return 1;
}

// inversa General (Gauss-Jordan)
// necesaria para invertir H (12x12) al inicio.
int mat_inv_general(const float *A, int n, float *B) {
    // Copia local de A para no destruir la original const
    // NOTA: Para matrices grandes en stack, cuidado con el tamaño
    // 12x12 float = 576 bytes, es seguro en ESP32 xD
    float M[n * n]; 
    memcpy(M, A, n * n * sizeof(float));

    // inicializar B como identidad
    for(int i=0; i<n*n; i++) B[i] = 0.0f;
    for(int i=0; i<n; i++) B[i*n + i] = 1.0f;

    for (int k = 0; k < n; k++) {
        // pivoteo parcial podría ir aquí, pero para MPC H suele ser def. positiva
        float pivot = M[k * n + k];
        if (pivot > -1e-9 && pivot < 1e-9) return 0; // singular

        // Normalizar fila k
        float invPivot = 1.0f / pivot;
        for (int j = 0; j < n; j++) {
            M[k * n + j] *= invPivot;
            B[k * n + j] *= invPivot;
        }

        // eliminar columna k en otras filas
        for (int i = 0; i < n; i++) {
            if (i != k) {
                float factor = M[i * n + k];
                for (int j = 0; j < n; j++) {
                    M[i * n + j] -= factor * M[k * n + j];
                    B[i * n + j] -= factor * B[k * n + j];
                }
            }
        }
    }
    return 1;
}

void mat_print(const char* name, const float *A, int rows, int cols) {
    printf("%s:\n", name);
    for(int i=0; i<rows; i++){
        for(int j=0; j<cols; j++){
            printf("%6.3f ", A[i*cols+j]);
        }
        printf("\n");
    }
}