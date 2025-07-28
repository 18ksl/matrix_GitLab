#include "analytic_ikin.h"
// #include "pseudojacobian.h"
#include <stdbool.h>
//#define DEBUG
const vector_t y_axis = {0.0, 1.0, 0.0};
const vector_t z_axis = {0.0, 0.0, 1.0};

// static inline void _init_prog_()
// {
//     init_trig_tables();
//     _init_mem_();
// }

// ============================================================================================

// KINEMATICS FUNCTIONS ========================================================================

// Function to create the basis for the configuration space
static inline matrix_t make_config_space(vector_t qz, ckin_t *ckin) 
{
    matrix_t basis;
    vector_t zp;
    zp.x = -qz.x;
    zp.y = -qz.y;
    zp.z = -qz.z;
    
    if (vec_norm(vec_cross(ckin->P7, ckin->P6)) == 0) {
        vector_t spherical = to_spherical(zp);
        spherical.z += M_PI_2;
        basis.x_prime = to_cartesian(spherical);
        basis.y_prime = vec_cross(basis.x_prime, zp);
    } else {
        basis.y_prime = vec_normalize(vec_cross(ckin->P7, ckin->P6));
        basis.x_prime = vec_cross(basis.y_prime, zp);
    }
    basis.z_prime = zp;
    return basis;
}

static inline void v0_calcs(vector_t n, vector_t offset, double *v0a, double *v0b)
{
    // Constant from the bra-ket based torus representation
    // <chi|chi>^2 + alpha1<chi|chi> + alpha2<chi|z><z|chi> + alpha3 = 0 : |chi> = [x y z]^T
    double alpha1 = -2 * ((LEW * LEW) + (LOW * LOW));
    double alpha2 = 4 * LEW * LEW;
    double alpha3 = ((LEW * LEW) - (LOW * LOW)) * ((LEW * LEW) - (LOW * LOW));

    // Slicing plane parameters --------------------------------------------------------------------------------------------
    vector_t plane_off = vec_add(vec_mult(Z_MIN, n), offset);  // Slicing plane location
    double d = vec_dot(n, plane_off);  // slicing plane displacement <n|chi> = <n|plane_off> = d
    vector_t f0 = vec_mult(d, n);  // Origin of planar intersection
    double f0z = f0.z;  // z-component of the origin of planar intersection

    vector_t circle_off = vec_sub(plane_off, f0);  // Offset from the origin of planar intersection to the circle from the sphere-plane slice
    double zos = sqrt((LOS * LOS) - (Z_MIN * Z_MIN));

    // We need to define our initial planar-slice basis | this will define the S_slash space -----------------------------
    // This is more likely than not NOT curvature aligned
    vector_t u1 = vec_normalize(circle_off);  // First basis vector in the plane
    vector_t u2 = vec_cross(u1, n);  // Second basis vector in the plane | both orthogonal to the normal vector n

    matrix_t slicing_basis;
    slicing_basis.x_prime = u1;  // First basis vector in the plane
    slicing_basis.y_prime = u2;  // Second basis vector in the plane
    slicing_basis.z_prime = n;  // Normal vector to the plane

    // Now since this is likely not curvature aligned, we need to compute the hessian matrix at F(0,0) -------------------
    // F is the implicit function of the torus in the slicing plane basis
    // Compute eigenbasis | this is the curvature aligned basis ---------------------------------------------
    matrix_t eigen_vectors = stable_sym_eig2x2((2 * ((2 * d * d) + alpha1)) + (2 * alpha2 * u1.z * u1.z), 
                                                2 * alpha2 * u1.z * u2.z, 
                                                (2 * ((2 * d * d) + alpha1)) + (2 * alpha2 * u2.z * u2.z));
    // Map the eigenvectors to the R3 in the configuration space

    vector_t e1 = vec_normalize(mat_dot(slicing_basis, eigen_vectors.x_prime));  // e1 in R3
    vector_t e2 = vec_normalize(mat_dot(slicing_basis, eigen_vectors.y_prime));  // e2 in R3
    double e1z = e1.z;  // z-component of e1
    double e2z = e2.z;  // z-component of e2

    printf("|e1> = (%f, %f, %f)\n", e1.x, e1.y, e1.z);
    printf("|e2> = (%f, %f, %f)\n", e2.x, e2.y, e2.z);

    // Now convert the circle offset into the eigenbasis
    // This is the offset of the circle in the slicing plane, projected into the eigenbasis
    circle_off.x = vec_dot(e1, offset);  // Circle offset in e1 direction
    circle_off.y = vec_dot(e2, offset);  // Circle offset in e2 direction
    circle_off.z = 0.0;  // Circle offset in z direction |n>
    printf("Circle Offset: (%f, %f, %f)\n", circle_off.x, circle_off.y, circle_off.z);

    double cfx = circle_off.x;  // Circle offset in e1 direction
    double cfy = circle_off.y;  // Circle offset in e2 direction

    // Parameters for the quadratic form -------------------------------------------------
    double q0, qc, qs;
    double A0, Ac, As, Acc, Ass, Acs;

    q0 = (cfx * cfx) + (cfy * cfy) + (R_SC * R_SC) + (d * d);
    qc = 2 * cfx * R_SC;
    qs = 2 * cfy * R_SC;

    A0 = (q0 * q0) + (alpha1 * q0) + alpha3 + (
        ((f0z * f0z) + (2 * cfx * f0z * e1z) + (2 * cfy * f0z * e2z) + (cfx * cfx * e1z * e1z) + (cfy * cfy * e2z * e2z)
        ) * alpha2);

    Ac = (2 * q0 * qc) + (alpha1 * qc) + (
         ((2 * R_SC * f0z * e1z) + (2 * cfx * zos * e1z * e1z)
         ) * alpha2);
    
    As = (2 * q0 * qs) + (alpha1 * qs) + (
        ((2 * zos * f0z * e2z) + (2 * cfy * zos * e2z * e2z)
        ) * alpha2);
    
    Acc = (qc * qc) + (alpha2 * R_SC * R_SC * e1z * e1z);
    Ass = (qs * qs) + (alpha2 * R_SC * R_SC * e2z * e2z);
    Acs = (2 * qc * qs);
    
    double roots[4];
    double C0 = A0 + Acc + Ac;
    double C1 = 2 * (As + Acs);
    double C2 = 2 * (A0 - Acc + (2 * Ass));
    double C3 = 2 * (As - Acs);
    double C4 = A0 + Acc - Ac;

    quatric_solver(C0, C1, C2, C3, C4, roots);

    roots[0] = 2 * atan(roots[0]);
    roots[1] = 2 * atan(roots[1]);
    roots[2] = 2 * atan(roots[2]);
    roots[3] = 2 * atan(roots[3]);
    printf("Roots: %f, %f, %f, %f\n", roots[0], roots[1], roots[2], roots[3]);
    
    // We only what the roots that are on the outside of the torus
    vector_t point0, point1, point2, point3;
    point0 = (vector_t){(R_SC * cos(roots[0])) + circle_off.x, (R_SC * sin(roots[0])) + circle_off.y, 0.0};
    point1 = (vector_t){(R_SC * cos(roots[1])) + circle_off.x, (R_SC * sin(roots[1])) + circle_off.y, 0.0};
    point2 = (vector_t){(R_SC * cos(roots[2])) + circle_off.x, (R_SC * sin(roots[2])) + circle_off.y, 0.0};
    point3 = (vector_t){(R_SC * cos(roots[3])) + circle_off.x, (R_SC * sin(roots[3])) + circle_off.y, 0.0};

    // NEED TO FINISH | JUST FINISHED VERIFIYING ISH
    

    // We now convert the points into R3 from the slicing plane

    // We now need to calculate the poloidal angles for the valid roots (v0a and v0b)

    // We now need to calculate the toroidal angles for the valid roots (u0a and u0b)

    return;
}

static inline void triple_intersection(double rt, double rc, vector_t n, vector_t plane_off, vector_t *p0, vector_t *p1)
{
    /*
    *  Summary:
    *  Computes the triple intersection of a torus, a slicing plane, and a sphere.
    *  The function calculates the intersection points based on the normal vector of the slicing plane,
    *  the offset of the slicing plane, and the toroidal parameters.
    *
    *  Parameters:
    * - n: The normal vector of the slicing plane.
    * - plane_off: The offset of the slicing plane.
    * - p0: Pointer to the first intersection point.
    * - p1: Pointer to the second intersection point.
    *
    *  Returns:
    * - None. The intersection points are stored in the provided pointers.
    */

    n = vec_normalize(n);  // Ensure n is normalized

    // Constant from the bra-ket based torus representation
    // <chi|chi>^2 + alpha1<chi|chi> + alpha2<chi|z><z|chi> + alpha3 = 0 : |chi> = [x y z]^T
    double alpha1 = -2 * ((LEW * LEW) + (rt * rt));
    double alpha2 = 4 * LEW * LEW;
    double alpha3 = ((LEW * LEW) - (rt * rt)) * ((LEW * LEW) - (rt * rt));

    vector_t u1, u2, e1, e2, f0;
    double d, e1z, e2z, f0z, cfx, cfy;

    double q0, qc, qs;
    double A0, Ac, As, Acc, Ass, Acs;

    // Slicing plane parameters --------------------------------------------------------------------------------------------
    d = vec_dot(n, plane_off);  // slicing plane displacement <n|chi> = <n|plane_off> = d
    f0 = vec_mult(d, n);  // Origin of planar intersection
    f0z = f0.z;  // z-component of the origin of planar intersection

    // We need to define our initial planar-slice basis | this will define the S_slash space -----------------------------
    // This is more likely than not NOT curvature aligned
    u1 = vec_normalize(vec_sub(plane_off, f0));  // First basis vector in the plane
    u2 = vec_cross(u1, n);  // Second basis vector in the plane | both orthogonal to the normal vector n

    matrix_t eigen_vectors = stable_sym_eig2x2((2 * ((2 * d * d) + alpha1)) + (2 * alpha2 * u1.z * u1.z),
                                                2 * alpha2 * u1.z * u2.z,
                                                (2 * ((2 * d * d) + alpha1)) + (2 * alpha2 * u2.z * u2.z));

    e1 = eigen_vectors.x_prime;  // First eigenvector in R2
    e2 = eigen_vectors.y_prime;  // Second eigenvector in R2

    // Map the eigenvectors to the R3 in the configuration space

    e1 = vec_add(vec_mult(e1.x, u1), vec_mult(e1.y, u2));  // e1 in R3
    e2 = vec_add(vec_mult(e2.x, u1), vec_mult(e2.y, u2));  // e2 in R3

    e1z = e1.z;  // z-component of e1
    e2z = e2.z;  // z-component of e2

    cfx = vec_dot(e1, plane_off);  // Circle offset in e1 direction
    cfy = vec_dot(e2, plane_off);  // Circle offset in e2 direction

    // Parameters for the quadratic form -------------------------------------------------

    q0 = (cfx * cfx) + (cfy * cfy) + (rc * rc) + (d * d);
    qc = 2 * cfx * rc;
    qs = 2 * cfy * rc;

    A0 = (q0 * q0) + (alpha1 * q0) + alpha3 + (
        ((f0z * f0z) + (2 * cfx * f0z * e1z) + (2 * cfy * f0z * e2z) + (cfx * cfx * e1z * e1z) + (cfy * cfy * e2z * e2z)
        ) * alpha2);

    Ac = (2 * q0 * qc) + (alpha1 * qc) + (
         ((2 * rc * f0z * e1z) + (2 * cfx * rc * e1z * e1z)
         ) * alpha2);

    As = (2 * q0 * qs) + (alpha1 * qs) + (
        ((2 * rc * f0z * e2z) + (2 * cfy * rc * e2z * e2z)
        ) * alpha2);

    Acc = (qc * qc) + (alpha2 * rc * rc * e1z * e1z);
    Ass = (qs * qs) + (alpha2 * rc * rc * e2z * e2z);
    Acs = (2 * qc * qs);

    // printf("q0: %f | qc: %f | qs: %f \n", q0, qc, qs);
    // printf("A0: %f | Ac: %f | As: %f | Acc: %f | Ass: %f | Acs: %f \n", A0, Ac, As, Acc, Ass, Acs);

    double roots[4], theta_max, root0, root1;

    // C0, C1, C2, C3, C4
    quatric_solver(A0 + Acc + Ac,
                    2 * (As + Acs),
                    2 * (A0 - Acc + (2 * Ass)),
                    2 * (As - Acs),
                    A0 + Acc - Ac, roots);

    // If this is true then we have a tangent or no possible intersection with the Z_MIN plane
    // Make v0a v_mid before passing for the uv_torus use
    if ((isnan(roots[0]) + isnan(roots[1]) + isnan(roots[2]) + isnan(roots[3])) > 2)
    {
        *p0 = (vector_t){NAN, 0.0, 0.0};
        *p1 = (vector_t){NAN, 0.0, 0.0};
        return;
    }
    // printf("%d + %d + %d + %d \n", isnan(roots[0]), isnan(roots[1]), isnan(roots[2]), isnan(roots[3]));

    vector_t point0, point1;

    theta_max = atan2(cfy, cfx);
    roots[0] = 2 * atan(roots[0]);
    roots[1] = 2 * atan(roots[1]);
    roots[2] = 2 * atan(roots[2]);
    roots[3] = 2 * atan(roots[3]);
    // printf("Root0: %f, Root1: %f, Root2: %f, Root3: %f\n", roots[0], roots[1], roots[2], roots[3]);

    // sort with compare_phase
    my_qsort_r(roots, 4, sizeof(double), compare_phase, &theta_max);
    // printf("Root0: %f, Root1: %f, Root2: %f, Root3: %f\n", roots[0], roots[1], roots[2], roots[3]);

    root0 = roots[3];
    root1 = roots[2];

    // Make outer points
    // point0 = (vector_t){(rc * cos(root0)) + cfx, (rc * sin(root0)) + cfy, 0.0};
    point0.x = (rc * cos(root0)) + cfx;
    point0.y = (rc * sin(root0)) + cfy;
    point0.z = 0.0;
    // point1 = (vector_t){(rc * cos(root1)) + cfx, (rc * sin(root1)) + cfy, 0.0};
    point1.x = (rc * cos(root1)) + cfx;
    point1.y = (rc * sin(root1)) + cfy;
    point1.z = 0.0;

    point0 = vec_add(
                    vec_mult(point0.x, e1),
                    vec_mult(point0.y, e2)
                );
    point0 = vec_add(point0, f0);

    point1 = vec_add(
                    vec_mult(point1.x, e1),
                    vec_mult(point1.y, e2)
                );
    point1 = vec_add(point1, f0);

    // printf("point0: (%f, %f, %f)\n", point0.x, point0.y, point0.z);
    // printf("point1: (%f, %f, %f)\n", point1.x, point1.y, point1.z);

    *p0 = point0;
    *p1 = point1;

    return;
}

static inline void v0_calcs_vk(matrix_t H, vector_t offset, double *v0a, double *v0b)
{
    vector_t pv0a, pv0b, vt;
    double v0_lims[4] = {NAN, NAN, NAN, NAN};
    double vk_pol;

    // THIS PART IS FOR YOU KIERAN SINCE YOU WANTED THE MID THING SO MAKE SURE TO ADD IN THE vk PARTS
    // This is an application specific section not used in the fully generalized version OJO
    vector_t vk = (vector_t){0, 0, Z_MIN};
    // if ((vec_dot(H.y_prime, z_axis) <= EPS_CKIN)) vk = vec_mult(LOS, vec_normalize(vec_sub(vk, proj_xy(H.y_prime))));
    // else vk = vec_mult(LOS, vec_normalize(vec_add(vk, proj_xy(H.z_prime))));
    vk = vec_add(vec_mult(LOS, y_axis), offset);
    vk_pol = get_poloidal_angle(vk);
    // vk = vec_add(mat_dot(H, vk), offset);
    //printf("Poloidal vk: %f\n", vk_pol);
    // ngl we should probs discuss this at some point cuz like its a lot of extra math that we might
    // be able to cut out for your implementation
    // -------------------------------------------------------------------------------------------------

    // Get the limits related to the J2 limits
    triple_intersection(LOW, R_SC, mat_dot(H, z_axis), vec_add(vec_mult(Z_MIN, H.z_prime), offset), &pv0a, &pv0b);
    v0_lims[0] = get_poloidal_angle(pv0a);
    v0_lims[1] = get_poloidal_angle(pv0b);
    //printf("v0_lims: %f, %f\n", v0_lims[0], v0_lims[1]);

    // Get the limits related to the J1 limits
    vt.x = sin(J1_LIM - SEA);
    vt.y = cos(J1_LIM - SEA);
    vt.z = 0.0;
    triple_intersection(LOW, LOS, mat_dot(H, vt), offset, &pv0a, &pv0b);
    v0_lims[2] = get_poloidal_angle(((pv0a.z < pv0b.z) ? pv0a : pv0b));

    vt.y *= -1;  // Flip the y-component for the other intersection
    triple_intersection(LOW, LOS, mat_dot(H, vt), offset, &pv0a, &pv0b);
    v0_lims[3] = get_poloidal_angle(((pv0a.z < pv0b.z) ? pv0a : pv0b));
    //printf("v0_lims: %f, %f\n", v0_lims[2], v0_lims[3]);

    qsort(v0_lims, 4, sizeof(double), compare);
    *v0a = fmax(vk_pol, v0_lims[3]);
    *v0b = fmax(vk_pol, isnan(v0_lims[0]) ? v0_lims[2] : v0_lims[0]);

    if (!(isnan(*v0a) || isnan(*v0b))) return;

    // printf("v0a: %f, v0b: %f\n", *v0a, *v0b);
    // vt.x = 0.0;
    // vt.y = cos(J3_LIM - WEA);
    // vt.z = sin(J3_LIM - WEA);
    // triple_intersection(LOW, sqrt((LOS * LOS) - (offset.z * offset.z * vt.z * vt.z)),
    //                     vt, vec_add(vec_mul(-offset.z * vt.z, vt), offset), &pv0a, &pv0b);
    // v0_lims[0] = get_poloidal_angle(((pv0a.z < pv0b.z) ? pv0a : pv0b));
    // printf("v0_lims: %f\n", v0_lims[0]);
    // if ((*v0a < v0_lims[0]) || (isnan(*v0a) && isnan(*v0b)))
    // {
    //     *v0a = v0_lims[0];
    //     *v0b = *v0a;
    // }
    *v0a = vk_pol;
    *v0b = vk_pol;

    //printf("v0a: %f, v0b: %f\n", *v0a, *v0b);
    //printf("-------------------------\n");

    return;
}

static inline void compute_torus_uv_params(matrix_t H, vector_t offset, double *restrict u_vals, double *restrict v_vals, double *v_vals0, double *v_vals1, int ELBOW_POINTS) 
{
    int REAL_EP = ELBOW_POINTS/2U;
    double x0 = offset.x;
    double z0 = offset.z;
    double k = (LEW * LEW) + (LOW * LOW) + (x0 * x0) + (z0 * z0) - (LOS * LOS);

    double A_plus = LEW + x0;
    double A_minus = LEW - x0;
    double B = -z0;
    double C_plus = (k + (2 * LEW * x0)) / (2 * LOW);
    double C_minus = (k - (2 * LEW * x0)) / (2 * LOW);
    
    double cos_plus = (-C_plus) / sqrt((A_plus * A_plus) + (B * B));
    double cos_minus = (-C_minus) / sqrt((A_minus * A_minus) + (B * B));
    double phase_plus = fatan2(B, A_plus);
    double phase_minus = fatan2(B, A_minus);
    
    // printf("cos_plus: %f\n", cos_plus);
    // printf("cos_minus: %f\n", cos_minus);
    // printf("phase_plus: %f\n", phase_plus);
    // printf("phase_minus: %f\n", phase_minus);

    // vector_t vt = vec_add(mat_dot(H, vec_mult(LOS, vec_normalize(proj_xy(vec_mult(-1, H.y_prime))))), offset);
    int shift_sgn;
    double v_mid, v0, v1, v2, v3, v4, numer, denom;
    //vector_t vt = (vector_t){0, 0, Z_MIN};
    double v0a,v0b;
    v0_calcs_vk(H, offset, &v0a,&v0b);
    // if (vec_dot(H.y_prime, z_axis) <= EPS_CKIN)
    // {
    //     vt = vec_mult(LOS, vec_normalize(vec_sub(vt, proj_xy(H.y_prime))));
    // }
    // else
    // {
    //     vt = vec_mult(LOS, vec_normalize(vec_add(vt, proj_xy(H.z_prime))));
    // }

    // vt = vec_add(mat_dot(H, vt), offset);

    //vt = vec_add(mat_dot(H, vec_mult(-LOS, vec_normalize(proj_xy(H.y_prime)))), offset);

    // v_mid = asin((z0 + (LOS * Z_MIN)) / LOW);
    //v_mid = fatan2(z0, x0 - LEW);
    //v0 = fatan2(vt.z, sqrt(vt.x * vt.x + vt.y * vt.y) - LEW);
    
    v1 = acos(clip(cos_plus, -1, 1)) + phase_plus;
    v2 = -acos(clip(cos_plus, -1, 1)) + phase_plus;
    v3 = acos(clip(cos_minus, -1, 1)) + phase_minus;
    v4 = -acos(clip(cos_minus, -1, 1)) + phase_minus;

    // For the x0 = 0 edge case
    if (x0 < 0.5)
    {
        linspace(u_vals, -J1_LIM, J1_LIM, ELBOW_POINTS, 1);
        linspace(v_vals, v2, v2, ELBOW_POINTS, 1);

        return;
    }

    double v_lims[4] = {mod_floor(v1, M_2PI), 
                        mod_floor(v2, M_2PI), 
                        mod_floor(v3, M_2PI), 
                        mod_floor(v4, M_2PI)
                    };

    //sort the v_lims array
    qsort(v_lims, 4, sizeof(double), compare);

    if ((k + (2 * LOW * LEW)) < (2 * x0 * (LOW + LEW)))
    {
        // v_mid = ((v_lims[3] - M_2PI) + v_lims[0]) / 2;
        linspace(v_vals0, v0a, v_lims[0], REAL_EP, 1);
        linspace(v_vals1, v0b, v_lims[0], REAL_EP, 0);
        for (int i = 0; i < REAL_EP; i++) 
        {
            v_vals[i] = v_vals0[REAL_EP - i - 1];
            v_vals[REAL_EP + i] = v_vals1[i];
        }
        // printf("Overlap\n");
    }
    else if (z0 > 0)
    {
        linspace(v_vals0, v0a, v_lims[1], REAL_EP, 1);
        linspace(v_vals1, v0b, v_lims[1], REAL_EP, 0);
        
        for (int i = 0; i < REAL_EP; i++) 
        {
            v_vals[i] = v_vals0[REAL_EP - i - 1];
            v_vals[REAL_EP + i] = v_vals1[i];
        }
        // printf("z0 > 0\n");
    }
    else
    {
        linspace(v_vals0,  mod_floor(v0a, M_2PI), v_lims[3], REAL_EP, 1);
        linspace(v_vals1,  mod_floor(v0b, M_2PI), v_lims[3], REAL_EP, 0);

        for (int i = 0; i < REAL_EP; i++) 
        {
            v_vals[i] = v_vals0[REAL_EP - i - 1];
            v_vals[REAL_EP + i] = v_vals1[i];
        }
        // printf("z0 < 0\n");
    }

    shift_sgn = sgn(vec_dot(H.z_prime, vec_normalize(proj_xy(H.y_prime))));
    for (int i = 0; i < ELBOW_POINTS; i++) 
    {
        numer = k + (2 * LOW * (LEW * cos(v_vals[i]) - z0 * sin(v_vals[i])));
        denom = 2 * x0 * (LEW + LOW * cos(v_vals[i]));
        
        u_vals[i] = acos(clip(numer / denom, -1, 1));

        u_vals[i] *= sgn(shift_sgn * ((int)REAL_EP - i - ((shift_sgn + 1) >> 1)));
    }
    return;
}

static inline void compute_nbt_basis(double *restrict u, vector_t offset, ckin_t *ckin, fs_nbt_t *fs_nbt, int ELBOW_POINTS)
{
    double x0 = offset.x;
    double z0 = offset.z;

    double x_val;
    double y_val;
    double z_val;

    for (int i = 0; i < ELBOW_POINTS; i++) 
    {
        x_val = ckin->P3[i].x;
        y_val = ckin->P3[i].y;
        z_val = ckin->P3[i].z;

        // Compute torus normal vector
        fs_nbt->NT[i].x = x_val - LEW * cos(u[i]);
        fs_nbt->NT[i].y = y_val - LEW * sin(u[i]);
        fs_nbt->NT[i].z = z_val;

        // Compute sphere normal vector
        fs_nbt->NS[i].x = x_val - x0;
        fs_nbt->NS[i].y = y_val;
        fs_nbt->NS[i].z = z_val - z0;

        // Compute curve tangent vector
        fs_nbt->T[i] = vec_cross(fs_nbt->NT[i], fs_nbt->NS[i]);

        // Compute binormal sphere vector
        fs_nbt->BS[i] = vec_cross(fs_nbt->NS[i], fs_nbt->T[i]);

        // Compute binormal torus vector
        fs_nbt->BT[i] = vec_cross(fs_nbt->T[i], fs_nbt->NT[i]);
    }

    return;
}

static inline void compute_ckin(vector_t offset, ckin_t *ckin, fs_nbt_t *fs_nbt, int ELBOW_POINTS)
{
    vector_t ns;
    vector_t nt;
    vector_t bs;
    vector_t bt;

    for (int i = 0; i < ELBOW_POINTS; i++) 
    {
        ns = vec_normalize(fs_nbt->NS[i]);
        bs = vec_normalize(fs_nbt->BS[i]);
        nt = vec_normalize(fs_nbt->NT[i]);
        bt = vec_normalize(fs_nbt->BT[i]);

        // Get P2
        ckin->P2[i] = vec_add(vec_mult(COS_SEA, ns), vec_mult(SIN_SEA, bs));
        ckin->P2[i] = vec_add(vec_mult(LS, ckin->P2[i]), offset);

        // Get P4
        ckin->P4[i] = vec_add(vec_mult(COS_WEA, nt), vec_mult(SIN_WEA, bt));
        ckin->P4[i] = vec_add(vec_mult(LW, ckin->P4[i]), wrist_curve_fun(fatan2(ckin->P3[i].y, ckin->P3[i].x)));

        // Get P5
        ckin->P5[i] = wrist_curve_fun(fatan2(ckin->P4[i].y, ckin->P4[i].x));

        ckin->P3[i] = vec_well(ckin->P3[i]);
        ckin->P4[i] = vec_well(ckin->P4[i]);
        ckin->P5[i] = vec_well(ckin->P5[i]);
    }
    return;
}

static inline void convert_to_global_frame(matrix_t H, ckin_t *ckin, fs_nbt_t *fs_nbt, int ELBOW_POINTS)
{
    H = mat_transpose(H);

    for (int i = 0; i < ELBOW_POINTS; i++) 
    {


    }

    return;
}

static inline void compute_ikin(matrix_t H, vector_t qx, vector_t qy, ickin_t *ickin, fs_nbt_t *fs_nbt, int ELBOW_POINTS)
{
    int REAL_EP = ELBOW_POINTS/2U;
    vector_t p2, p3, p5, x_j1, y_j1, T;
    double j1, j2, j3, j4, j5, j6, j7;

        // The gimble has two possible variations/solutions for each configuration
    // Here we define the variables for the two variations and choose either the valid one of the one that's best for our implementation
    double j1_vars[2] = {0.0, 0.0};
    double j2_vars[2] = {0.0, 0.0};
    double j3_vars[2] = {0.0, 0.0};

    double cz, sz, cy, sy, beta;
    double have_nan, nan_aux;
    int nan_var0, nan_var1;

    matrix_t H_T = mat_transpose(H);

    qx = mat_dot(H, qx);
    qy = mat_dot(H, qy);
    

    for (int i = 0; i < ELBOW_POINTS; i++)
    {
        have_nan = 1.0;
        // J7
        p5 = vec_mult(-1/LEW, ickin->ckin.P5[i]);
        j7 = in_range(-atan2(vec_dot(p5, qy), vec_dot(p5, qx)), -J7_LIM, J7_LIM);

        ickin->ikin.J7[i] = j7;
        have_nan *= j7;     // Any ofperation on a NaN will return NaN

        // J6
        j6 = in_range(acos(-ickin->ckin.P4[i].z / LW), J6_MIN, J6_MAX);
        ickin->ikin.J6[i] = j6;
        have_nan *= j6;

        // J4
        p3 = ickin->ckin.P3[i];
        j4 = in_range(-acos(vec_dot(vec_sub(ickin->ckin.P4[i], p3), vec_sub(ickin->ckin.P2[i], p3)) / (LE * LE)), J4_MIN, J4_MAX);
        ickin->ikin.J4[i] = j4;
        have_nan *= j4;
        // --------------------------------------------------------------------------------------------------------

        T = vec_normalize(fs_nbt->T[i]);

        // ikin['J5'][i] = -sgn(Tc[2]) * acos(clip(vec_dot(Tc, (wrist_curve_fun(beta))/LEW), -1, 1))
        
        // J5
        beta = fatan2(ickin->ckin.P5[i].y, ickin->ckin.P5[i].x) - M_PI_2;
        j5  = -atan2(T.z, vec_dot(T, vec_mult(1/LEW, wrist_curve_fun(beta))));
        ickin->ikin.J5[i] = j5;
        have_nan *= j5;

        ickin->ckin.P2[i] = mat_dot(H_T, ickin->ckin.P2[i]);
        ickin->ckin.P3[i] = mat_dot(H_T, ickin->ckin.P3[i]);
        ickin->ckin.P4[i] = mat_dot(H_T, ickin->ckin.P4[i]);
        ickin->ckin.P5[i] = mat_dot(H_T, ickin->ckin.P5[i]);

        ickin->ckin.P2[i] = vec_add(ickin->ckin.P2[i], ickin->ckin.P6);
        ickin->ckin.P3[i] = vec_add(ickin->ckin.P3[i], ickin->ckin.P6);
        ickin->ckin.P4[i] = vec_add(ickin->ckin.P4[i], ickin->ckin.P6);
        ickin->ckin.P5[i] = vec_add(ickin->ckin.P5[i], ickin->ckin.P6);

        ickin->ckin.P2[i] = vec_well(ickin->ckin.P2[i]);

        if ((ickin->ckin.P2[i].x + ickin->ckin.P2[i].y) == 0.0)
        {
            j1 = in_range(atan2(ickin->ckin.P3[i].y, ickin->ckin.P3[i].x), -J1_LIM, J1_LIM);
            j1 *= ((isnan(have_nan) * have_nan) + 1); //if at least one of the joints is NaN, we make j1 NaN for consistent ease of checking OjO

            ickin->ikin.J2[i] = 0.0;    

            // Since there is directionality to j1 the linear combination of J3 and J1 will always be enough to cover this case
            ickin->ikin.J3[i] = j1 / 2;
            ickin->ikin.J1[i] = j1 / 2;
        }
        else
        {
            T = vec_normalize(mat_dot(mat_transpose(H), fs_nbt->T[i]));

            p2 = ickin->ckin.P2[i];

            j1_vars[0] = in_range(atan2(p2.y, p2.x), -J1_LIM, J1_LIM);
            j2_vars[0] = in_range(atan2(vec_norm(proj_xy(p2)), p2.z), -J2_LIM, J2_LIM);

            j1_vars[1] = in_range(atan2(-p2.y, -p2.x), -J1_LIM, J1_LIM);
            j2_vars[1] = in_range(-atan2(vec_norm(proj_xy(p2)), p2.z), -J2_LIM, J2_LIM);

            cz = cos(j1_vars[0]);
            sz = sin(j1_vars[0]);
            cy = cos(j2_vars[0]);
            sy = sin(j2_vars[0]);

            // This is the unit P2 vectors negated in xy calculated using spherical coordinates | \ -> / (wow)
            x_j1.x = -(cz * cy);
            x_j1.y = -(sz * cy);
            x_j1.z = sy;
            
            y_j1.x = -sz;
            y_j1.y = cz;
            y_j1.z = 0.0;

            // J3
            // j3 = acos(clip(vec_dot(T, y_j1), -1, 1)) * sgn(vec_dot(x_j1, T));
            j3_vars[0] = in_range(atan2(vec_dot(T, x_j1), vec_dot(T, y_j1)), -J3_LIM, J3_LIM);

            cz = cos(j1_vars[1]);
            sz = sin(j1_vars[1]);
            cy = cos(j2_vars[1]);
            sy = sin(j2_vars[1]);

            // This is the unit P2 vectors negated in xy calculated using spherical coordinates | \ -> / (wow)
            x_j1.x = -(cz * cy);
            x_j1.y = -(sz * cy);
            x_j1.z = sy;
            
            y_j1.x = -sz;
            y_j1.y = cz;
            y_j1.z = 0.0;


            j3_vars[1] = in_range(atan2(vec_dot(T, x_j1), vec_dot(T, y_j1)), -J3_LIM, J3_LIM);

            nan_var0 = isnan(j1_vars[0] + j2_vars[0] + j3_vars[0]);
            nan_var1 = isnan(j1_vars[1] + j2_vars[1] + j3_vars[1]);
            if ((!nan_var0 && !nan_var1)) // If both variations are valid
            {
                // This method can be modified to select the best variation based on some criteria
                // Realistically for same J1 ordering we would do this with a second loop since we need
                // the full set of J1 to peform a selection
                j1 = j1_vars[1];
                j2 = j2_vars[1];
                j3 = j3_vars[1];
            }
            else // If both or one of the variations are invalid
            {
                
                // nan_aux = (nan_var0 && nan_var1) ? NAN : 1.0;
                nan_aux = (double)!(nan_var0 && nan_var1);
                nan_aux /= nan_aux;

                // Based on how nan_var0 is defined it yields this logic automatically -> nan_var0 = nan_var0 ? 1 : 0;
                j3 = j3_vars[nan_var0] * nan_aux;
                j2 = j2_vars[nan_var0] * nan_aux;
                j1 = j1_vars[nan_var0] * nan_aux;

            }

            // J3
            ickin->ikin.J3[i] = j3;
            have_nan *= j3;
            // printf("J3: %f\n", j3);
            
            // J2
            // printf("J2: %f \n", j2);
            // OJO: GETTING A J2 NAN WILL BE FIXED ONCE THE TRIPLE INTERSECTION IS IMPLEMENTED 
            ickin->ikin.J2[i] = j2;
            have_nan *= j2;

            // J1
            // printf("J1: %f \n", j1);
            // printf("have_nan: %f\n", have_nan);
            ickin->ikin.J1[i] = j1 * ((isnan(have_nan) * have_nan) + 1); // if at least one of the joints is NaN, we make j1 NaN for consistent ease of checking OjO

        }
    }

    return;

}
/*
    endf: end effector position
    q: quaternion
    ickin: ickin struct (contains ckin and ikin)
    fs_nbt: fs_nbt struct (contains T, NT, NS, BS, BT)
    u_vals: u_vals (contains u_vals)
    v_vals: v_vals (contains v_vals)
    v_vals0: v_vals0 (contains v_vals0)
    v_vals1: v_vals1 (contains v_vals1)
    variation: variation (contains variation)
    ELBOW_POINTS: ELBOW_POINTS (contains ELBOW_POINTS)
    return: false if the ikin for the specified variation is valid, true otherwise
*/
extern bool get_ikin(vector_t endf, quaternion_t q, ickin_t *ickin, fs_nbt_t *fs_nbt, double *u_vals, double *v_vals, double *v_vals0, double *v_vals1, int variation, int ELBOW_POINTS)
{
    ickin->ckin.P7 = endf;
    
    matrix_t Q = get_rotation_matrix(q);

    vector_t qz = Q.z_prime;
    vector_t qy = Q.y_prime;
    vector_t qx = Q.x_prime;

    ickin->ckin.P7.z -= LSH;
    ickin->ckin.P6 = vec_sub(ickin->ckin.P7, vec_mult(LF, qz));

    matrix_t H = make_config_space(qz, &ickin->ckin);

    vector_t P1_prime = mat_dot(H, vec_mult(-1, ickin->ckin.P6));

    compute_torus_uv_params(H, P1_prime, u_vals, v_vals, v_vals0, v_vals1, ELBOW_POINTS);

    for (int i = 0; i < ELBOW_POINTS; i++)
    {
        ickin->ckin.P3[i] = torus(u_vals[i], v_vals[i]);
    }

    compute_nbt_basis(u_vals, P1_prime, &ickin->ckin, fs_nbt, ELBOW_POINTS);
    
    compute_ckin(P1_prime, &ickin->ckin, fs_nbt, ELBOW_POINTS);

    compute_ikin(H, qx, qy, ickin, fs_nbt, ELBOW_POINTS);

    for (int i = 0; i < ELBOW_POINTS; i++)
    {
        ickin->ckin.P2[i].z += LSH;
        ickin->ckin.P3[i].z += LSH;
        ickin->ckin.P4[i].z += LSH;
        ickin->ckin.P5[i].z += LSH;
    }

    ickin->ckin.P1.z += LSH;
    ickin->ckin.P6.z += LSH;
    ickin->ckin.P7.z += LSH;

    // M_2PI_shift_angles(&ickin.ikin, ELBOW_POINTS);
        for (int j = 0; j < (int)ELBOW_POINTS/2; j++) {
            double temp = ickin->ikin.J1[j];
            ickin->ikin.J1[j] = ickin->ikin.J1[j+4];
            ickin->ikin.J1[j+4] = temp; 

            temp = ickin->ikin.J2[j];
            ickin->ikin.J2[j] = ickin->ikin.J2[j+4];
            ickin->ikin.J2[j+4] = temp; 

            temp = ickin->ikin.J3[j];
            ickin->ikin.J3[j] = ickin->ikin.J3[j+4];
            ickin->ikin.J3[j+4] = temp; 

            temp = ickin->ikin.J4[j];
            ickin->ikin.J4[j] = ickin->ikin.J4[j+4];
            ickin->ikin.J4[j+4] = temp; 

            temp = ickin->ikin.J5[j];
            ickin->ikin.J5[j] = ickin->ikin.J5[j+4];
            ickin->ikin.J5[j+4] = temp; 

            temp = ickin->ikin.J6[j];
            ickin->ikin.J6[j] = ickin->ikin.J6[j+4];
            ickin->ikin.J6[j+4] = temp; 

            temp = ickin->ikin.J7[j];
            ickin->ikin.J7[j] = ickin->ikin.J7[j+4];
            ickin->ikin.J7[j+4] = temp; 
        }
#ifdef DEBUG
        if(proc_id == 0) printf("get_ikin:%d|%0.2f %0.2f %0.2f | %0.2f %0.2f %0.2f %0.2f | %0.1f %0.1f %0.1f %0.1f %0.1f %0.1f %0.1f | %d\n",
        variation,
        endf.x, endf.y, endf.z, 
        q.x, q.y, q.z, q.w,
        ickin->ikin.J1[variation], 
        ickin->ikin.J2[variation], 
        ickin->ikin.J3[variation], 
        ickin->ikin.J4[variation], 
        ickin->ikin.J5[variation], 
        ickin->ikin.J6[variation], 
        ickin->ikin.J7[variation], 
        variation);
        if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P2[variation].x, ickin->ckin.P2[variation].y, ickin->ckin.P2[variation].z);
        if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P3[variation].x, ickin->ckin.P3[variation].y, ickin->ckin.P3[variation].z);
        if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P4[variation].x, ickin->ckin.P4[variation].y, ickin->ckin.P4[variation].z);
        if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P5[variation].x, ickin->ckin.P5[variation].y, ickin->ckin.P5[variation].z);
	if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P6.x, ickin->ckin.P6.y, ickin->ckin.P6.z);
        if(proc_id == 0) printf("ckin: %f %f %f\n", ickin->ckin.P7.x, ickin->ckin.P7.y, ickin->ckin.P7.z);


#endif
        return isnan(ickin->ikin.J1[variation]);
}
