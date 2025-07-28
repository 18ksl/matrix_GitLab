/**
 * @file psuedojacobian.c
 * @author Kieran
 * @brief Pseudo Jacobian Solver
 * @version 3.0
 * @date 2025-05-01
 *
 * @copyright Copyright (c) 2025
 *
 */
//#include "pseudojacobian.h"
//#include <lapacke.h>
//
///**
// * @brief Compute the SVD of a matrix
// * 
// * @param A The matrix to compute the SVD of
// * @param m The number of rows in the matrix
// * @param n The number of columns in the matrix
// * @param U The left singular vectors
// * @param S The singular values
// * @param V The right singular vectors
// */
//void svd(double A[6][N_JOINTS], int m, int n, double U[6][6], double S[6], double V[N_JOINTS][N_JOINTS])
//{
//    // LAPACK expects column-major order, so we need to transpose the input
//    double A_trans[N_JOINTS * 6];
//    double U_trans[6 * 6];
//    double VT[N_JOINTS * N_JOINTS]; // V transpose
//    double superb[5];               // Min(m,n)-1 size array for internal calculations
//
//    // Convert A to column-major format
//    for (int i = 0; i < m; i++)
//    {
//        for (int j = 0; j < n; j++)
//        {
//            A_trans[j * m + i] = A[i][j];
//        }
//    }
//
//    // Call LAPACK's SVD routine
//    int info = LAPACKE_dgesvd(LAPACK_COL_MAJOR, // Column-major order
//                              'A',              // All left singular vectors
//                              'A',              // All right singular vectors
//                              m,                // Number of rows
//                              n,                // Number of columns
//                              A_trans,          // Input matrix
//                              m,                // Leading dimension of A
//                              S,                // Singular values
//                              U_trans,          // Left singular vectors
//                              m,                // Leading dimension of U
//                              VT,               // Right singular vectors (transposed)
//                              n,                // Leading dimension of VT
//                              superb);          // Superdiagonal elements
//
//    if (info > 0)
//    {
//        printf("SVD failed to converge\n");
//        return;
//    }
//
//    // Convert U from column-major back to row-major
//    for (int i = 0; i < m; i++)
//    {
//        for (int j = 0; j < m; j++)
//        {
//            U[i][j] = U_trans[j * m + i];
//        }
//    }
//
//    // Convert VT to V (transpose and convert to row-major)
//    for (int i = 0; i < n; i++)
//    {
//        for (int j = 0; j < n; j++)
//        {
//            V[i][j] = VT[i * n + j];
//        }
//    }
//
//    // Debug output
//    // printf("Singular values from LAPACK:\n");
//    // for (int i = 0; i < m; i++)
//    // {
//    //     printf("%g ", S[i]);
//    // }
//    // printf("\n");
//}
//
///**
// * @brief Compute the pseudo-inverse of a matrix
// * 
// * @param J The matrix to compute the pseudo-inverse of
// * @param m The number of rows in the matrix
// * @param n The number of columns in the matrix
// * @param Jinv The pseudo-inverse of the matrix
// */
//static void pseudo_inverse(double J[6][N_JOINTS], int m, int n, double Jinv[N_JOINTS][6])
//{
//    double U[6][6];
//    double S[6];
//    double V[N_JOINTS][N_JOINTS];
//    double Sinv[6][6] = {0};
//    double temp[N_JOINTS][6] = {0};
//
//    // Perform SVD on J
//    svd(J, m, n, U, S, V);
//
//    // Compute S^+ (pseudo-inverse of S)
//    for (int i = 0; i < m; i++)
//    {
//        if (fabs(S[i]) > 1e-10)
//        { // Use a threshold to avoid division by zero
//            Sinv[i][i] = 1.0 / S[i];
//        }
//    }
//
//    // Compute V * S^+
//    for (int i = 0; i < n; i++)
//    {
//        for (int j = 0; j < m; j++)
//        {
//            double sum = 0.0;
//            for (int k = 0; k < m; k++)
//            {
//                sum += V[i][k] * Sinv[k][j];
//            }
//            temp[i][j] = sum;
//        }
//    }
//
//    // Compute (V * S^+) * U^T
//    for (int i = 0; i < n; i++)
//    {
//        for (int j = 0; j < m; j++)
//        {
//            double sum = 0.0;
//            for (int k = 0; k < m; k++)
//            {
//                sum += temp[i][k] * U[j][k];
//            }
//            Jinv[i][j] = sum;
//        }
//    }
//}
//
///**
// * @brief Computes damped weighted pseudo-inverse based IK with nullspace optimization
// *
// * @param soln Output solution structure
// * @param TBase Base transform
// * @param TDes Desired end-effector pose
// * @param xdot Cartesian velocity
// * @param q_start Initial joint configuration
// * @param n_variations Total number of variations (2^n)
// * @param i_variation Current variation index
// * @param Kp Proportional gain matrix
// * @return true if solution found within joint limits
// * @return false if no valid solution found
// */
//bool pseudo_jacobian(struct kinsolution *soln,
//                     const Matrix4d *TDes,
//                     const double xdot[6],
//                     const double q_start[7])
//{
//    if (!soln || !TDes || !xdot || !q_start)
//    {
//        printf("ERROR: Null pointer passed to pseudo_jacobian\n");
//        return false;
//    }
//
//    // Initialize working arrays
//    double q_current[N_JOINTS];
//    double delta_q[N_JOINTS];
//    double delta_x[6];
//
//    // Safe copy of initial configuration
//    memcpy(q_current, q_start, sizeof(double) * N_JOINTS);
//
//    // Initialize matrices
//    double J[6][N_JOINTS] = {0};
//    double Jinv[N_JOINTS][6] = {0};
//    Matrix4d T_current = {0};
//
//    // printf("\nStarting iterative solution:\n");
//    double prev_error = INFINITY;
//
//    for (int iter = 0; iter < N_STEPS; iter++)
//    {
//        // Forward kinematics
//        fkin(&T_current, q_current, J, soln);
//
//        // Compute error
//        Terr(TDes, &T_current, delta_x);
//
//        // Print error vector
//        // printf("\nError vector (delta_x):\n");
//        // for (int i = 0; i < 6; i++)
//        // {
//        //     printf("delta_x[%d]: %f\n", i, delta_x[i]);
//        // }
//
//        // Calculate norm of delta_x using dot product
//        double delta_x_norm = 0.0;
//        for (int i = 0; i < 6; i++)
//        {
//            delta_x_norm += delta_x[i] * delta_x[i];
//        }
//
//        // printf("Delta_x norm: %f\n", delta_x_norm);
//
//        // Early exit if norm is small enough (avoid sqrt if possible)
//        if (delta_x_norm < CONVERGENCE_THRESHOLD)
//        {
//            memcpy(soln->q, q_current, sizeof(double) * N_JOINTS);
//            bool valid = !outside_kin_limit(soln);
//            if(valid) printf("Converged to valid solution\n");
//            else printf("Converged to invalid solution\n");
//            return valid;
//        }
//
//        // Compute pseudo-inverse
//        pseudo_inverse(J, 6, N_JOINTS, Jinv);
//        // damped_least_squares(J, 6, N_JOINTS, Jinv, 0.01);
//
//        // Print Jinv matrix
//        // printf("\nPseudo-inverse (Jinv):\n");
//        // for (int i = 0; i < N_JOINTS; i++)
//        // {
//        //     printf("[");
//        //     for (int j = 0; j < 6; j++)
//        //     {
//        //         printf(" %8.4f", Jinv[i][j]);
//        //     }
//        //     printf(" ]\n");
//        // }
//        // printf("Prior joint values: ");
//        // for (int i = 0; i < N_JOINTS; i++)
//        // {
//        //     printf("%.4f ", q_current[i]);
//        // }
//        // printf("\n");
//
//        // Compute joint updates
//        for (int i = 0; i < N_JOINTS; i++)
//        {
//            delta_q[i] = 0;
//            for (int j = 0; j < 6; j++)
//            {
//                delta_q[i] += Jinv[i][j] * delta_x[j]; //+(Ident6d.data[i][j]-Jinv[i][j]*J[j][i])*limits.center[i];
//            }
//
//            q_current[i] += delta_q[i];
//        }
//
//        // printf("Current joint values: ");
//        // for (int i = 0; i < N_JOINTS; i++)
//        // {
//        //     printf("%.4f ", q_current[i]);
//        // }
//        // printf("\n");
//    }
//
//    printf("ERROR: Failed to converge after %d iterations\n", N_STEPS);
//    // printf("\nFinal Transform Matrix:\n");
//    // for (int i = 0; i < 4; i++)
//    // {
//    //     printf("[");
//    //     for (int j = 0; j < 4; j++)
//    //     {
//    //         printf(" %8.4f", T_current.data[i][j]);
//    //     }
//    //     printf(" ]\n");
//    // }
//    return false;
//}
//
///**
// * @brief Debug function to print a 4x4 matrix
// * 
// * @param name The name of the matrix
// * @param M The matrix to print
// */
//static inline void print_matrix4d(const char *name, const Matrix4d *M)
//{
//    printf("\n%s:\n", name);
//    for (int i = 0; i < 4; i++)
//    {
//        printf("[");
//        for (int j = 0; j < 4; j++)
//        {
//            printf(" %8.4f", M->data[i][j]);
//        }
//        printf(" ]\n");
//    }
//}
//
///**
// * @brief Debug function to print a 6xN_JOINTS matrix
// * 
// * @param name The name of the matrix
// * @param J The matrix to print
// */
//static inline void print_jacobian(const char *name, double J[6][N_JOINTS])
//{
//    printf("\n%s:\n", name);
//    for (int i = 0; i < 6; i++)
//    {
//        printf("[");
//        for (int j = 0; j < N_JOINTS; j++)
//        {
//            printf(" %8.4f", J[i][j]);
//        }
//        printf(" ]\n");
//    }
//}
//
///**
// * @brief Invert a 4x4 matrix and store the result in the second matrix
// * 
// * @param T The matrix to invert
// * @param Tinv The inverted matrix
// */
//static inline void invert_transform(const Matrix4d *T, Matrix4d *Tinv)
//{
//    for (int i = 0; i < 3; i++)
//    {
//        for (int j = 0; j < 3; j++)
//        {
//            Tinv->data[i][j] = T->data[j][i];
//        }
//    }
//    // Translation part: -R^T * t
//    for (int i = 0; i < 3; i++)
//    {
//        double sum = 0;
//        for (int j = 0; j < 3; j++)
//        {
//            sum += -Tinv->data[i][j] * T->data[j][3];
//        }
//        Tinv->data[i][3] = sum;
//    }
//    // Bottom row remains [0 0 0 1]
//    Tinv->data[3][0] = 0;
//    Tinv->data[3][1] = 0;
//    Tinv->data[3][2] = 0;
//    Tinv->data[3][3] = 1;
//}
//
///**
// * @brief Convert a vector3 wrt one frame to another using a transformation matrix
// * 
// * @param v The vector to convert
// * @param T The transformation matrix
// */
//static inline void vec3_mat4_mult(const vector_t v, const Matrix4d *T, vector_t *_new)
//{
//    // Multiply T * [x, y, z, 1]
//    // double x = v->x, y = v->y, z = v->z;
//
//    // Compute the resulting vector components
//    double x_new = T->data[0][0] * v.x + T->data[0][1] * v.y + T->data[0][2] * v.z + T->data[0][3];
//    double y_new = T->data[1][0] * v.x + T->data[1][1] * v.y + T->data[1][2] * v.z + T->data[1][3];
//    double z_new = T->data[2][0] * v.x + T->data[2][1] * v.y + T->data[2][2] * v.z + T->data[2][3];
//    double w = T->data[3][0] * v.x + T->data[3][1] * v.y + T->data[3][2] * v.z + T->data[3][3];
//
//    // Normalize if w is not 1 (homogeneous coordinates)
//    if (w != 1.0 && w != 0.0)
//    {
//        x_new /= w;
//        y_new /= w;
//        z_new /= w;
//    }
//
//    // Assign the transformed coordinates to the result
//    _new->x = x_new;
//    _new->y = y_new;
//    _new->z = z_new;
//}
//
///**
// * @brief Forward kinematics function
// * 
// * @param T The transformation matrix
// * @param q The joint angles
// * @param J The Jacobian matrix
// * @param soln The kinsolution struct
// */
//static void fkin(Matrix4d *T, const double q[N_JOINTS], double J[6][N_JOINTS], struct kinsolution *soln)
//{
//    // Invert base transform
//    Matrix4d Tinvbase, Tinvtool;
//    invert_transform(&TBase, &Tinvbase);
//    invert_transform(&TTool, &Tinvtool);
//
//    // Initialize Jacobian in reverse order
//    double Jrev[6][N_JOINTS] = {0};
//
//    Matrix4d Tinv = Tinvtool;
//
//    // initialize elbow and wrist vectors
//    vector_t elbow, wrist;
//
//    // Proceed down the DH chain in reverse
//    for (int i = N_JOINTS; i > 0; i--)
//    {
//        // Get DH parameters
//        double a = dhparams[i - 1][0];
//        double d = dhparams[i - 1][1];
//        double alpha = dhparams[i - 1][2];
//        double theta = q[i - 1]; // Joint angle
//
//        // Precompute trig terms
//        double stheta = sin(theta);
//        double ctheta = cos(theta);
//        double salpha = sin(alpha);
//        double calpha = cos(alpha);
//
//        Matrix4d Temp;
//
//        // Build current link transform
//        Matrix4d Tcurrlink = {
//            .data = {
//                // // matrix according to transformation matrices
//                // {ctheta, -stheta * calpha, stheta * salpha, a * ctheta},
//                // {stheta, ctheta * calpha, -ctheta * salpha, a * stheta},
//                // {0, salpha, calpha, d},
//                // {0, 0, 0, 1}}};
//
//                // //matrix from matt's code
//                {ctheta, stheta, 0, -a},
//                {-stheta * calpha, ctheta * calpha, salpha, -d * salpha},
//                {stheta * salpha, -ctheta * salpha, calpha, -d * calpha},
//                {0, 0, 0, 1}}};
//
//        // Weird matrix that seems to kinda work
//        // {ctheta, -stheta, 0, a},
//        // {stheta * calpha, ctheta * calpha, -salpha, -salpha * d},
//        // {stheta * salpha, ctheta * salpha, calpha, calpha * d},
//        // {0, 0, 0, 1}}};
//
//        // Multiply Tinv = Tinv * Tcurrlink, store int Temp
//        matrix4d_mult(&Tinv, &Tcurrlink, &Temp);
//        Tinv = Temp;
//
//        // Save wrist and elbow values for collision
//        if (i == 6)
//        {
//            wrist = (vector_t){Tinv.data[0][3], Tinv.data[1][3], Tinv.data[2][3]};
//        }
//        else if (i == 4)
//        {
//            elbow = (vector_t){Tinv.data[0][3], Tinv.data[1][3], Tinv.data[2][3]};
//        }
//
//        // Add to Jacobian (expressed in tip frame)
//        // Cross product of position vector (Tinv(1:3,4)) and z-axis (Tinv(1:3,3))
//        // MATLAB: Jrev(1:3,i) = cross(Tinv(1:3,4), Tinv(1:3,3));
//        Jrev[0][i - 1] = Tinv.data[1][3] * Tinv.data[2][2] - Tinv.data[2][3] * Tinv.data[1][2];
//        Jrev[1][i - 1] = Tinv.data[2][3] * Tinv.data[0][2] - Tinv.data[0][3] * Tinv.data[2][2];
//        Jrev[2][i - 1] = Tinv.data[0][3] * Tinv.data[1][2] - Tinv.data[1][3] * Tinv.data[0][2];
//
//        // Angular part
//        // MATLAB: Jrev(4:6,i) = Tinv(1:3,3);
//        Jrev[3][i - 1] = Tinv.data[0][2];
//        Jrev[4][i - 1] = Tinv.data[1][2];
//        Jrev[5][i - 1] = Tinv.data[2][2];
//    }
//
//    // Add base offset
//    Matrix4d Temp1;
//    matrix4d_mult(&Tinv, &Tinvbase, &Temp1);
//    Tinv = Temp1;
//
//    // print_matrix4d("Tinv", &Tinv);
//
//    // Convert final transform to base frame
//    // T = Tinv^(-1)
//
//    invert_transform(&Tinv, T);
//
//    // get elbow and wrist wrt base
//    // = elbow * T(base->tool)
//    vec3_mat4_mult(elbow, T, &soln->elbow);
//    vec3_mat4_mult(wrist, T, &soln->wrist);
//
//    // printf("Elbow po: %0.3f %0.3f %0.3f\n", elbow.x,elbow.y,elbow.z);
//    // printf("Wrist po: %0.3f %0.3f %0.3f\n", wrist.x,wrist.y,wrist.z);
//
//    // printf("Elbow position: %0.3f %0.3f %0.3f\n", soln->elbow.x, soln->elbow.y, soln->elbow.z);
//    // printf("Wrist position: %0.3f %0.3f %0.3f\n", soln->wrist.x, soln->wrist.y, soln->wrist.z);
//
//    // print_matrix4d("T", T);
//
//    // Convert Jacobian to base frame
//    // Linear velocity terms (topLeftCorner multiplication)
//    for (int i = 0; i < 3; i++)
//    {
//        for (int j = 0; j < N_JOINTS; j++)
//        {
//            double sum = 0;
//            for (int k = 0; k < 3; k++)
//            {
//                sum += T->data[i][k] * Jrev[k][j];
//            }
//            J[i][j] = sum;
//        }
//    }
//
//    // Angular velocity terms (block multiplication)
//    for (int i = 0; i < 3; i++)
//    {
//        for (int j = 0; j < N_JOINTS; j++)
//        {
//            double sum = 0;
//            for (int k = 0; k < 3; k++)
//            {
//                sum += T->data[i][k] * Jrev[k + 3][j];
//            }
//            J[i + 3][j] = sum;
//        }
//    }
//    // print_jacobian("J", J);
//}
//
//
///**
// * @brief Forward kinematics function
// * 
// * @param T The transformation matrix
// * @param q The joint angles
//
// */
//extern void fkin_to6(double* R6[3][3], const double q[N_JOINTS-1])
//{
//    // Invert base transform
//    Matrix4d Tinvbase, Tinvtool;
//    invert_transform(&TBase, &Tinvbase);
//    invert_transform(&TTool, &Tinvtool);
//
//    Matrix4d Tinv = Tinvtool;
//
//    // initialize elbow and wrist vectors
//    vector_t elbow, wrist;
//
//    // Proceed down the DH chain in reverse
//    for (int i = N_JOINTS-1; i > 0; i--)
//    {
//        // Get DH parameters
//        double a = dhparams[i - 1][0];
//        double d = dhparams[i - 1][1];
//        double alpha = dhparams[i - 1][2];
//        double theta = q[i - 1]; // Joint angle
//
//        // Precompute trig terms
//        double stheta = sin(theta);
//        double ctheta = cos(theta);
//        double salpha = sin(alpha);
//        double calpha = cos(alpha);
//
//        Matrix4d Temp;
//
//        // Build current link transform
//        Matrix4d Tcurrlink = {
//            .data = {
//                // // matrix according to transformation matrices
//                // {ctheta, -stheta * calpha, stheta * salpha, a * ctheta},
//                // {stheta, ctheta * calpha, -ctheta * salpha, a * stheta},
//                // {0, salpha, calpha, d},
//                // {0, 0, 0, 1}}};
//
//                // //matrix from matt's code
//                {ctheta, stheta, 0, -a},
//                {-stheta * calpha, ctheta * calpha, salpha, -d * salpha},
//                {stheta * salpha, -ctheta * salpha, calpha, -d * calpha},
//                {0, 0, 0, 1}}};
//
//        // Weird matrix that seems to kinda work
//        // {ctheta, -stheta, 0, a},
//        // {stheta * calpha, ctheta * calpha, -salpha, -salpha * d},
//        // {stheta * salpha, ctheta * salpha, calpha, calpha * d},
//        // {0, 0, 0, 1}}};
//
//        // Multiply Tinv = Tinv * Tcurrlink, store int Temp
//        matrix4d_mult(&Tinv, &Tcurrlink, &Temp);
//        Tinv = Temp;
//
//    }
//
//    // Add base offset
//    Matrix4d Temp1;
//    matrix4d_mult(&Tinv, &Tinvbase, &Temp1);
//    Tinv = Temp1;
//    Matrix4d T;
//    invert_transform(&Tinv, &T);
//
//    // Convert to rotation matrix
//    for (int i = 0; i < 3; i++)
//    {
//        for (int j = 0; j < 3; j++)
//        {
//            (*R6)[i][j] = T.data[i][j];
//        }
//    }
//}
//
///**
// * @brief Multiply two 4x4 matrices and store the result in the third matrix
// * 
// * @param A The first matrix
// * @param B The second matrix
// * @param C The result matrix
// */
//static inline void matrix4d_mult(const Matrix4d *A, const Matrix4d *B, Matrix4d *C)
//{
//    // Temporary matrix to store results (in case C is same as A or B)
//    double temp[4][4] = {0};
//
//    // Compute each element of the result matrix
//    for (int i = 0; i < 4; i++)
//    {
//        for (int j = 0; j < 4; j++)
//        {
//            temp[i][j] = 0;
//            for (int k = 0; k < 4; k++)
//            {
//                temp[i][j] += A->data[i][k] * B->data[k][j];
//            }
//        }
//    }
//
//    // Copy result to output matrix
//    for (int i = 0; i < 4; i++)
//    {
//        for (int j = 0; j < 4; j++)
//        {
//            C->data[i][j] = temp[i][j];
//        }
//    }
//}
//
///**
// * @brief Debug function to print a 3x3 matrix
// * 
// * @param label The label of the matrix
// * @param mat The matrix to print
// */
//static inline void print_matrix(const char *label, const double mat[3][3])
//{
//    printf("%s:\n", label);
//    for (int i = 0; i < 3; i++)
//    {
//        printf("[%.6f, %.6f, %.6f]\n", mat[i][0], mat[i][1], mat[i][2]);
//    }
//}
//
///**
// * @brief Debug function to print a 3x1 vector
// * 
// * @param label The label of the vector
// * @param vec The vector to print
// */
//static inline void print_vector(const char *label, const double vec[3])
//{
//    printf("%s: [%.6f, %.6f, %.6f]\n", label, vec[0], vec[1], vec[2]);
//}
//
///**
// * @brief Calculate the rotation error between two 4x4 matrices
// * 
// * @param R1 The first matrix
// * @param R2 The second matrix
// * @param e The error vector
// */
//static inline void Rerr(const Matrix4d *R1, const Matrix4d *R2, double e[3])
//{
//    // Calculate Re = R2^T * R1
//    double Re[3][3] = {0};
//    for (int i = 0; i < 3; i++)
//    {
//        for (int j = 0; j < 3; j++)
//        {
//            for (int k = 0; k < 3; k++)
//            {
//                Re[i][j] += R2->data[k][i] * R1->data[k][j]; // R2^T * R1
//            }
//        }
//    }
//
//    // Debug: Print Re
//    // print_matrix("Re (R2^T * R1)", Re);
//
//    // Calculate skew-symmetric components
//    double temp[3];
//    temp[0] = Re[2][1] - Re[1][2];
//    temp[1] = Re[0][2] - Re[2][0];
//    temp[2] = Re[1][0] - Re[0][1];
//
//    // Convert into error vector (axis * sin(angle))
//    for (int i = 0; i < 3; i++)
//    {
//        e[i] = 0;
//        for (int j = 0; j < 3; j++)
//        {
//            e[i] += R2->data[i][j] * (0.5 * temp[j]);
//        }
//    }
//}
//
///**
// * @brief Calculate the translation error between two 4x4 matrices
// * 
// * @param T1 The first matrix
// * @param T2 The second matrix
// * @param delta_x The error vector
// */
//static inline void Terr(const Matrix4d *T1, const Matrix4d *T2, double delta_x[6])
//{
//    // Position error
//    for (int i = 0; i < 3; i++)
//    {
//        delta_x[i] = T1->data[i][3] - T2->data[i][3];
//    }
//
//    // Get rotation error from Rerr
//    double rerr[3];
//    Rerr(T1, T2, rerr);
//
//    // Copy rotation error to output
//    delta_x[3] = rerr[0];
//    delta_x[4] = rerr[1];
//    delta_x[5] = rerr[2];
//}
///**
// * @brief Pseudo-inverse kinematics solver
// * @param soln The kinsolution struct
// * @param vec_B_EE The target position
// * @param quat The target quaternion
// * @param q The joint angles
// * @param n_variations The number of variations
// * @param i_variation The current variation
// * @return true if the solver was successful, false otherwise
// */
//bool pseudo_ikin(struct kinsolution *soln, vector_t vec_B_EE, quaternion_t quat, double *q, int n_variations, int i_variation)
//{
//    // printf("\n=== Starting Pseudo-Inverse Kinematics Solver ===\n");
//    // printf("Target Position: [%.3f, %.3f, %.3f]\n", vec_B_EE.x, vec_B_EE.y, vec_B_EE.z);
//    // printf("Target Quaternion: w=%.3f, x=%.3f, y=%.3f, z=%.3f\n", quat.w, quat.x, quat.y, quat.z);
//
//    // Check quaternion normalization
//    // double quat_norm = sqrt(quat.w * quat.w + quat.x * quat.x + quat.y * quat.y + quat.z * quat.z);
//    // printf("Quaternion norm: %.6f (should be close to 1.0)\n", quat_norm);
//
//    Matrix4d TDes = {0}; // Initialize to zero
//
//    // Extract quaternion components
//    double w = quat.w, x = quat.x, y = quat.y, z = quat.z;
//
//    // Build rotation matrix from quaternion
//    TDes.data[0][0] = 1 - 2 * (y * y + z * z);
//    TDes.data[0][1] = 2 * (x * y - w * z);
//    TDes.data[0][2] = 2 * (x * z + w * y);
//    TDes.data[1][0] = 2 * (x * y + w * z);
//    TDes.data[1][1] = 1 - 2 * (x * x + z * z);
//    TDes.data[1][2] = 2 * (y * z - w * x);
//    TDes.data[2][0] = 2 * (x * z - w * y);
//    TDes.data[2][1] = 2 * (y * z + w * x);
//    TDes.data[2][2] = 1 - 2 * (x * x + y * y);
//
//    // Set translation and homogeneous components
//    TDes.data[0][3] = vec_B_EE.x;
//    TDes.data[1][3] = vec_B_EE.y;
//    TDes.data[2][3] = vec_B_EE.z;
//    TDes.data[3][3] = 1.0;
//
//    // printf("\nDesired Transform Matrix:\n");
//    // for (int i = 0; i < 4; i++)
//    // {
//    //     printf("[");
//    //     for (int j = 0; j < 4; j++)
//    //     {
//    //         printf(" %8.4f", TDes.data[i][j]);
//    //     }
//    //     printf(" ]\n");
//    // }
//
//    // printf("\nInitial Joint Configuration:\n[");
//    // for (int i = 0; i < 7; i++)
//    // {
//    //     printf(" %8.4f", q[i]);
//    // }
//    // printf(" ]\n");
//
//    // Call pseudo-jacobian with zero initial velocity
//    double xdot[6] = {0};
//
//    // shift joint 1 according by i_variations according to n_variations
//    q[0] = -(3*M_PI_4) + i_variation * (3*M_PI/2) / n_variations;
//    
//    // printf("\nCalling pseudo_jacobian solver...\n");
//    bool result = pseudo_jacobian(soln, &TDes, xdot, q);
//
//    vector_t position;
//    // fkin_check(soln->q, &position, NULL);
//
//    printf("\nSolver Result: %s %0.3f %0.3f %0.3f | aiming for %0.3f %0.3f %0.3f\n", result ? "SUCCESS" : "FAILED", position.x, position.y, position.z, vec_B_EE.x, vec_B_EE.y, vec_B_EE.z);
//    if (result)
//    {
//    printf("Final Joint Configuration:\n[");
//    for (int i = 0; i < 7; i++)
//    {
//        printf(" %8.4f", soln->q[i]);
//    }
//    printf(" ]\n");
//    }
//
//    return result;
//}
//
///**
// * @brief Forward kinematics check function based on DH parameters
// * 
// * @param joints The joint angles
// * @param position Output position vector
// * @param rotation Output rotation matrix (can be NULL if not needed)
// */
//void fkin_check(const double joints[N_JOINTS], vector_t *position, double rotation[3][3]) {
//    // Define DH parameters according to Franka Emika robot specs
//    // [alpha, a, d, theta]
//    double dh[7][4] = {
//        { 0,      0,        33.3,   joints[0]},
//        {-M_PI_2, 0,        0,      joints[1]},
//        { M_PI_2, 0,        31.6,   joints[2]},
//        { M_PI_2, 8.25,     0,      joints[3]},
//        {-M_PI_2, -8.25,    38.4,   joints[4]},
//        { M_PI_2, 0,        0,      joints[5]},
//        { M_PI_2, 8.8,      10.7,   joints[6]}
//    };
//    
//    // Initialize transformation matrices
//    Matrix4d T_01 = {0};
//    Matrix4d T_12 = {0};
//    Matrix4d T_23 = {0};
//    Matrix4d T_34 = {0};
//    Matrix4d T_45 = {0};
//    Matrix4d T_56 = {0};
//    Matrix4d T_67 = {0};
//    Matrix4d T_temp = {0};
//    Matrix4d T_07 = {
//        .data = {
//            {1, 0, 0, 0},
//            {0, 1, 0, 0},
//            {0, 0, 1, 0},
//            {0, 0, 0, 1}
//        }
//    };
//    
//    // Calculate individual transformation matrices
//    for (int i = 0; i < 7; i++) {
//        double alpha = dh[i][0];
//        double a = dh[i][1];
//        double d = dh[i][2];
//        double q = dh[i][3];
//        
//        double cos_q = cos(q);
//        double sin_q = sin(q);
//        double cos_alpha = cos(alpha);
//        double sin_alpha = sin(alpha);
//        
//        Matrix4d Ti = {
//            .data = {
//                {cos_q, -sin_q, 0, a},
//                {sin_q*cos_alpha, cos_q*cos_alpha, -sin_alpha, -sin_alpha*d},
//                {sin_q*sin_alpha, cos_q*sin_alpha, cos_alpha, cos_alpha*d},
//                {0, 0, 0, 1}
//            }
//        };
//        
//        // Multiply with the current transformation matrix
//        Matrix4d T_temp2 = {0};
//        matrix4d_mult(&T_07, &Ti, &T_temp2);
//        T_07 = T_temp2;
//    }
//    
//    // Extract position from T_07
//    position->x = T_07.data[0][3];
//    position->y = T_07.data[1][3];
//    position->z = T_07.data[2][3];
//    
//    // If rotation matrix is requested, extract it from T_07
//    if (rotation != NULL) {
//        for (int i = 0; i < 3; i++) {
//            for (int j = 0; j < 3; j++) {
//                rotation[i][j] = T_07.data[i][j];
//            }
//        }
//    }
//}
//
