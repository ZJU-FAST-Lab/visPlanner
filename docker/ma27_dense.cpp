// Licence-free stand-in for the four HSL MA27 routines that OOQP's Ma27Solver calls
// (ma27id_, ma27ad_, ma27bd_, ma27cd_). HSL MA27 needs a registration/licence, so this
// replication solves the same symmetric (indefinite) KKT systems with a dense LU
// factorization with partial pivoting. It keeps the calling convention of the Fortran
// routines: the factor is stored in the caller's real workspace A (length LA) and the
// pivot sequence in the caller's integer workspace IW, so OOQP's QpGenSparseMa27 class
// works unchanged. Intended for the small QPs of bezier_predict (dense O(n^3) cost).
#include <cmath>
#include <vector>

extern "C" {

void ma27id_(int icntl[], double cntl[])
{
    for (int i = 0; i < 30; ++i) icntl[i] = 0;
    cntl[0] = 0.1;    // threshold pivoting (unused)
    cntl[1] = 1.0;
    cntl[2] = 0.0;    // treat-as-zero tolerance
    cntl[3] = 0.0;
    cntl[4] = 0.0;
}

// Analyse: only report the workspace sizes the dense factorization needs.
void ma27ad_(int *n, int *nz, int /*irn*/[], int /*icn*/[], int /*iw*/[], int * /*liw*/,
             int /*ikeep*/[], int /*iw1*/[], int *nsteps, int *iflag, int /*icntl*/[],
             double /*cntl*/[], int info[], double *ops)
{
    for (int i = 0; i < 20; ++i) info[i] = 0;
    *iflag = 0;
    *nsteps = 1;
    const int dense = (*n) * (*n);
    info[4] = (dense > *nz ? dense : *nz) + 1;   // real workspace (A)
    info[5] = *n + 1;                             // integer workspace (IW)
    *ops = static_cast<double>(dense) * (*n);
}

// Factorize: A[0..nz) holds the entries (irn[k], icn[k]) of one triangle (1-based).
void ma27bd_(int *n, int *nz, int irn[], int icn[], double a[], int *la, int iw[], int *liw,
             int /*ikeep*/[], int * /*nsteps*/, int *maxfrt, int /*iw1*/[], int /*icntl*/[],
             double cntl[], int info[])
{
    const int nn = *n;
    for (int i = 0; i < 20; ++i) info[i] = 0;
    if (*la < nn * nn) { info[0] = -4; info[1] = nn * nn + 1; return; }
    if (*liw < nn) { info[0] = -3; info[1] = nn + 1; return; }
    std::vector<double> m(static_cast<size_t>(nn) * nn, 0.0);
    int out_of_range = 0;
    for (int k = 0; k < *nz; ++k) {
        const int i = irn[k] - 1, j = icn[k] - 1;
        if (i < 0 || j < 0 || i >= nn || j >= nn) { ++out_of_range; continue; }
        m[static_cast<size_t>(i) * nn + j] += a[k];
        if (i != j) m[static_cast<size_t>(j) * nn + i] += a[k];
    }
    int rank = nn;
    for (int c = 0; c < nn; ++c) {
        int p = c;
        double best = std::fabs(m[static_cast<size_t>(c) * nn + c]);
        for (int r = c + 1; r < nn; ++r) {
            const double v = std::fabs(m[static_cast<size_t>(r) * nn + c]);
            if (v > best) { best = v; p = r; }
        }
        iw[c] = p;
        if (p != c)
            for (int j = 0; j < nn; ++j)
                std::swap(m[static_cast<size_t>(c) * nn + j], m[static_cast<size_t>(p) * nn + j]);
        const double piv = m[static_cast<size_t>(c) * nn + c];
        if (best <= cntl[2] || piv == 0.0) { --rank; continue; }
        for (int r = c + 1; r < nn; ++r) {
            double &l = m[static_cast<size_t>(r) * nn + c];
            l /= piv;
            if (l == 0.0) continue;
            for (int j = c + 1; j < nn; ++j)
                m[static_cast<size_t>(r) * nn + j] -= l * m[static_cast<size_t>(c) * nn + j];
        }
    }
    for (size_t k = 0; k < m.size(); ++k) a[k] = m[k];
    *maxfrt = nn;
    if (rank < nn) { info[0] = 3; info[1] = rank; }
    else if (out_of_range) { info[0] = 1; info[1] = out_of_range; }
}

// Solve with the factor from ma27bd_; RHS is overwritten by the solution.
void ma27cd_(int *n, double a[], int * /*la*/, int iw[], int * /*liw*/, double /*w*/[],
             int * /*maxfrt*/, double rhs[], int /*iw2*/[], int * /*nsteps*/,
             int /*icntl*/[], int info[])
{
    const int nn = *n;
    info[0] = 0;
    for (int c = 0; c < nn; ++c)
        if (iw[c] != c) std::swap(rhs[c], rhs[iw[c]]);
    for (int r = 1; r < nn; ++r)
        for (int c = 0; c < r; ++c)
            rhs[r] -= a[static_cast<size_t>(r) * nn + c] * rhs[c];
    for (int r = nn - 1; r >= 0; --r) {
        for (int c = r + 1; c < nn; ++c)
            rhs[r] -= a[static_cast<size_t>(r) * nn + c] * rhs[c];
        const double d = a[static_cast<size_t>(r) * nn + r];
        rhs[r] = (d != 0.0) ? rhs[r] / d : 0.0;
    }
}

}  // extern "C"
