#include "control_logic.h"
#include "model_data.h"
#include "kalman_utils.h"
#include <string.h> 

// VARIABLES DE ESTADO ESTÁTICAS

static float x_hat[NX];       
static float u_prev[NU];      
static float x_old[NX];       

// NUEVA VARIABLE: Buffer para la inversa calculada en el Micro
// Tamaño: (NC*NU) x (NC*NU) = 12 x 12 = 144 floats
static float RAM_H_INV[NC * NU * NC * NU]; // variable en RAM

// BUFFERS DE CÁLCULO
static float term_Ax[NX];
static float term_Bu[NX];
static float y_est[NY];
static float innovation[NY];
static float term_Ke[NX];

static float dx[NX];          
static float xa[NXA];         
static float F_xa[NP * NY];   
static float R_vec[NP * NY];  
static float E_error[NP * NY];
static float f_grad[NC * NU]; 

static float gamma_vec[N_CONSTR]; 
static float P_vec[N_CONSTR];     
static float lambda[N_CONSTR];    
static float term1_du[NC * NU];   
static float term2_du[NC * NU];   
static float delta_u[NC * NU];    
static float M_H_INV_T[(NC*NU) * N_CONSTR]; 

// IMPLEMENTACIÓN PRIVADA


static void solve_hildreth(const float *f, const float *gamma, float *du_first_step) {
    // calcular vector P = (M * H_inv * f) + gamma
    mat_mul(OPT_M_H_INV, f, N_CONSTR, NC*NU, 1, P_vec);
    mat_add(P_vec, gamma, N_CONSTR, P_vec); 

    // iteraciones (metodo dual)
    memset(lambda, 0, sizeof(lambda));

    for (int k = 0; k < 50; k++) {
        for (int i = 0; i < N_CONSTR; i++) {
            float w = 0.0f;
            for (int j = 0; j < N_CONSTR; j++) {
                w += OPT_E[i * N_CONSTR + j] * lambda[j];
            }
            w -= OPT_E[i * N_CONSTR + i] * lambda[i];

            float d = -(P_vec[i] + w) / OPT_E[i * N_CONSTR + i];
            lambda[i] = (d > 0.0f) ? d : 0.0f;
        }
    }

    // calcular delta_u final
    // ecuación: du = -H_inv * f - (M * H_inv)' * lambda
    
    // término 1: t1 = H_inv * f
    // usamos RAM_H_INV en lugar de OPT_H_INV
    mat_mul(RAM_H_INV, f, NC*NU, NC*NU, 1, term1_du); 
    
    // término 2: t2 = (M * H_inv)' * lambda
    mat_trans(OPT_M_H_INV, N_CONSTR, NC*NU, M_H_INV_T);
    mat_mul(M_H_INV_T, lambda, NC*NU, N_CONSTR, 1, term2_du);
    
    // sumar y Negar: du = -(t1 + t2)
    mat_add(term1_du, term2_du, NC*NU, delta_u);
    mat_scale(delta_u, -1.0f, NC*NU, delta_u);
    
    for(int i=0; i<NU; i++) {
        du_first_step[i] = delta_u[i];
    }
}

// IMPLEMENTACIÓN PÚBLICA

void control_init(void) {
    // Limpiar estados
    memset(x_hat, 0, sizeof(x_hat));
    memset(u_prev, 0, sizeof(u_prev));
    memset(x_old, 0, sizeof(x_old));
    
    // invertimos MPC_H (que está en Flash) y guardamos en RAM_H_INV
    // MPC_H es de tamaño (NC*NU) x (NC*NU) -> 12x12
    
    // verificamos que MPC_H exista en model_data.h (el script lo genera por defecto como MPC_H)
    // usamos la función de Gauss-Jordan de kalman_utils.c
    mat_inv_general(MPC_H, NC*NU, RAM_H_INV);
}

void control_step(const float *y_medido, const float *r_ref, float *u_out) {
    
    // kalman
    mat_mul(MTX_A, x_hat, NX, NX, 1, term_Ax);
    mat_mul(MTX_B, u_prev, NX, NU, 1, term_Bu);
    mat_mul(MTX_C, x_hat, NY, NX, 1, y_est);
    mat_sub(y_medido, y_est, NY, innovation);
    mat_mul(GAIN_K, innovation, NX, NY, 1, term_Ke);
    memcpy(x_old, x_hat, NX * sizeof(float));
    for(int i=0; i<NX; i++) x_hat[i] = term_Ax[i] + term_Bu[i] + term_Ke[i];
    mat_mul(MTX_C, x_hat, NY, NX, 1, y_est);

    // MPC Prep
    mat_sub(x_hat, x_old, NX, dx);
    memcpy(xa, dx, NX * sizeof(float));         
    memcpy(&xa[NX], y_est, NY * sizeof(float)); 
    mat_mul(MPC_F, xa, NP*NY, NXA, 1, F_xa);
    for(int i=0; i<NP; i++) {
        R_vec[i*NY + 0] = r_ref[0];
        R_vec[i*NY + 1] = r_ref[1];
    }
    mat_sub(R_vec, F_xa, NP*NY, E_error);
    mat_mul(MPC_PHI_T_Q, E_error, NC*NU, NP*NY, 1, f_grad);
    mat_scale(f_grad, -1.0f, NC*NU, f_grad);
    
    // restricciones
    for(int k=0; k<NC; k++) {
        for(int i=0; i<NU; i++) {
            gamma_vec[(k*NU) + i] = VEC_U_MAX[i] - u_prev[i];
            gamma_vec[(NC*NU) + (k*NU) + i] = -VEC_U_MIN[i] + u_prev[i];
        }
    }
    
    // solver & Update
    float du_optimal[NU];
    solve_hildreth(f_grad, gamma_vec, du_optimal);
    
    for(int i=0; i<NU; i++) {
        float u_new = u_prev[i] + du_optimal[i];
        if(u_new > VEC_U_MAX[i]) u_new = VEC_U_MAX[i];
        if(u_new < VEC_U_MIN[i]) u_new = VEC_U_MIN[i];
        u_prev[i] = u_new; 
        u_out[i]  = u_new; 
    }
}