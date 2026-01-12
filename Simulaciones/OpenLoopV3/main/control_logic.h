#ifndef CONTROL_LOGIC_H
#define CONTROL_LOGIC_H

// inicializa las variables de estado y matrices
void control_init(void);

// Ejecuta un paso del algoritmo (Kalman + MPC)
// y_medido: [NY] (Temperaturas normalizadas)
// r_ref: [NY] (Referencias normalizadas)
// u_out:  [NU] (Salida PWM 0.0-1.0)
void control_step(const float *y_medido, const float *r_ref, float *u_out);

#endif // CONTROL_LOGIC_H